"""Failsafes, pilot priority, stability and return home."""
import asyncio, math, time
from . import config as cfg
from .errors import CommandError
from .lidar import path_blocked


def off_line(p, a, b):
    """Distance from point p to the straight line piece a-b."""
    ab = [y - x for x, y in zip(a, b)]
    length = sum(v * v for v in ab)
    t = max(0.0, min(1.0, sum((q - x) * v for q, x, v in zip(p, a, ab)) / length)) if length else 0.0
    return math.dist(p, [x + t * v for x, v in zip(a, ab)])


class SafetyMixin:
    def require_software_control(self):
        d = self.drone
        if self.state == "PILOT" or (d.mode in cfg.PILOT_MODES and d.mode != self.prev_mode):
            raise CommandError("RC pilot has control")
        if self.state == "MOTORS_ON":
            raise CommandError("On the ground: use Motors Off")

    async def check_stability(self):
        """PX4 does the stabilising. This only stops the search if the drone leans too far."""
        if self.drone.tilt <= cfg.MAX_TILT_DEG or self.state not in ("TAKEOFF", "SEARCH"):
            return False
        await self.drone.hold()
        self.state, self.sent_wp = "PAUSED", None
        self.event(f"Unstable: tilt {self.drone.tilt:.0f} deg, holding position", "warn")
        return True

    def clear_links(self):
        self.net_lost_at, self.link_stage, self.outbox = None, None, 0
        self.last_seen = time.monotonic()
        if self.drone.kind == "MOCK":
            self.drone.gps_ok = True

    def alert(self):
        if self.state == "PATH_RTH":
            return "TRIPLE LOSS: no network, no GPS, low battery. Retracing its path home."
        if not getattr(self.drone, "gps_ok", True):
            return "GPS LOST"
        return {"buffer": "NETWORK LOST: searching on, alerts held", "climb": "NETWORK LOST: climbing for signal",
                "rth": "NETWORK LOST: returning home"}.get(self.link_stage)

    async def watch_link(self):
        """Net loss in three stages: hold alerts, climb, return home. True if the drone was re-commanded."""
        d, age = self.drone, time.monotonic() - (self.net_lost_at or self.last_seen)
        if age < cfg.LINK_BUFFER_S:
            if self.link_stage and self.net_lost_at is None:
                self.link_restored()
            return False
        if self.link_stage is None:
            self.link_stage = "buffer"
            self.event("Network lost: search continues, alerts are being held", "warn")
        if age > cfg.LINK_TIMEOUT_S and self.state not in ("RTH", "LANDING"):
            self.link_stage = "rth"
            self.event("Dashboard link lost: returning home", "warn")
            await self._come_home("RTH")
            return True
        if age > cfg.LINK_CLIMB_S and self.link_stage == "buffer" and self.state in ("TAKEOFF", "SEARCH"):
            self.cruise = max(self.cruise, min(cfg.MAX_ALT_M, self.cruise + cfg.LINK_CLIMB_M))
            await d.goto(d.n, d.e, self.cruise)
            self.state, self.sent_wp, self.link_stage = "TAKEOFF", None, "climb"
            self.event(f"Still no network: climbing to {self.cruise:.0f} m", "warn")
            return True
        return False

    def link_restored(self):
        held, self.link_stage, self.outbox = self.outbox, None, 0
        self.event(f"Network restored: {held} held alert(s) sent")

    def remember_path(self):
        """Breadcrumbs (north, east, height) every metre, for the return without GPS."""
        here = (self.drone.n, self.drone.e, self.drone.alt)
        if not self.trail or math.dist(here, self.trail[-1]) > 1.0:
            self.trail.append(here)

    def straight_back(self, here):
        """Oldest breadcrumb reachable in one straight line that still passes over every crumb on the way."""
        k = len(self.trail) - 1
        while k > 0 and all(off_line(p, here, self.trail[k - 1]) < 0.3 for p in self.trail[k:]):
            k -= 1
        return k

    async def path_return(self):
        """No GPS: fly the breadcrumbs in reverse, loops and height changes included, then land."""
        d = self.drone
        here = (d.n, d.e, d.alt)
        if self.leg is not None and math.dist(here, self.trail[self.leg]) < 0.5:
            del self.trail[self.leg + 1:]          # those crumbs are flown
            self.leg = None
        home = self.leg is None and len(self.trail) == 1 and math.dist(here, self.trail[0]) < 0.5
        if d.batt <= cfg.CRITICAL_BATT or home:
            self.event("Triple loss: back at launch, landing" if home else "Triple loss: battery critical, landing now", "warn")
            await d.land()
            self.state = "LANDING"
            return
        if self.leg is None:
            self.leg = self.straight_back(here)
        await d.goto(*self.trail[self.leg])

    def return_level(self):
        """Battery % at which to head home: the fixed limit, or more if home is far for the measured drain."""
        d, (since, start) = self.drone, self.batt_mark
        seconds = time.monotonic() - since
        if seconds < 20 or d.batt >= start:
            return cfg.RTH_BATT
        trip = math.hypot(d.n, d.e) / cfg.RETURN_SPEED + d.alt            # descent at about 1 m/s
        return max(cfg.RTH_BATT, cfg.LAND_BATT + 1.5 * (start - d.batt) / seconds * trip)

    async def _come_home(self, state):
        if self.winch and not self.winch.done():
            self.winch.cancel()
        try:
            await asyncio.wait_for(self.payload.retract(), cfg.WINCH_TIMEOUT_S + self.payload.drop / cfg.WINCH_RATE)
        except asyncio.TimeoutError:
            self.event("Winch stuck: going ahead with pod hanging", "error")
        except Exception as ex:  # a winch fault must never block RTH
            self.event(f"Pod retract failed: {ex}", "error")
        if state == "RTH":
            height = self.safe_alt()
            await self.drone.goto(self.drone.n, self.drone.e, height)
            self.state, self.phase, self.cruise = "RTH", "climb", height
        else:
            await self.drone.land()
            self.state = state

    def safe_alt(self):
        """Above everything mapped, plus room for a pod that failed to reel in."""
        top = max(self.map.values(), default=0.0)
        return min(cfg.MAX_ALT_M, max(self.cruise, self.drone.alt, top + 3 + self.payload.drop))

    async def return_home(self, rel):
        """Climb, fly home while watching ahead, then let the autopilot land."""
        d = self.drone
        if self.phase == "climb" and d.alt >= self.cruise - 0.8:
            await d.goto(0.0, 0.0, self.cruise)
            self.phase = "cross"
        elif self.phase == "cross":
            if math.hypot(d.n, d.e) < 1.0:
                await d.rth()
                self.phase = "descend"
            elif path_blocked(rel, -d.n, -d.e, below=2 + self.payload.drop):
                if self.cruise + 3 <= cfg.MAX_ALT_M:
                    await d.goto(d.n, d.e, self.cruise + 3)
                    self.cruise, self.phase = self.cruise + 3, "climb"
                    self.event(f"Obstacle on the way home: climbing to {self.cruise:.0f} m", "warn")
                elif "blocked" not in self.warned:
                    self.warned.add("blocked")
                    await d.hold()
                    self.phase = "blocked"
                    self.event("Way home blocked at maximum height: holding, take over with RC", "error")

    async def _tick(self):
        d = self.drone
        if not self.flying:
            if self.state != "IDLE":
                self.state = "IDLE"
                if self.link_stage and self.net_lost_at is not None:
                    self.net_lost_at = None
                    self.link_restored()
                self.clear_links()
                for x in self.pending + ([self.target] if self.target and "n" in self.target else []):
                    self.not_checked(x)
                self.pending, self.target = [], None
                self.event(f"Landed and disarmed. Thermal covered about {len(self.searched)} m2, "
                           f"{len(self.unchecked)} sighting(s) not checked")
            return
        if self.state == "PILOT":
            return
        changed, self.prev_mode = d.mode != self.prev_mode, d.mode
        if d.mode in cfg.PILOT_MODES and changed:  # RC pilot takes priority
            if self.winch:
                self.winch.cancel()
            self.state = "PILOT"
            self.event("RC pilot has control; software commands stopped", "warn")
            return
        if self.state == "MOTORS_ON":
            if time.monotonic() - self.armed_at > cfg.MOTOR_IDLE_S or d.batt <= cfg.RTH_BATT \
                    or time.monotonic() - self.last_seen > cfg.LINK_TIMEOUT_S:
                await d.disarm()
                self.state = "IDLE"
                self.event("Motors switched off on the ground")
            return
        if self.state != "PATH_RTH":
            self.remember_path()
        if self.state == "PATH_RTH":
            await self.path_return()
            return
        if not d.gps_ok and self.state != "LANDING":
            self.event("GPS lost: landing here. Pilot: take over if people are below", "error")
            await self._come_home("LANDING")
        elif d.batt <= cfg.LAND_BATT and self.state != "LANDING":
            self.event(f"Battery {d.batt:.0f}%: landing now", "error")
            await self._come_home("LANDING")
        elif d.batt <= self.return_level() and self.state not in ("RTH", "LANDING"):
            self.event(f"Battery {d.batt:.0f}%: returning home", "warn")
            await self._come_home("RTH")
        elif await self.watch_link():
            return
        elif await self.check_stability():
            return
        elif await self.sense():
            return
        elif self.state == "TAKEOFF" and d.alt >= self.cruise - 1:
            self.state, self.sent_wp = "SEARCH", None
        elif self.state == "SEARCH":
            if self.wp >= len(self.route):
                self.event("Search route complete")
                await self._come_home("RTH")
                return
            n, e = self.route[self.wp]
            if math.hypot(d.n - n, d.e - e) < cfg.WP_REACHED_M:
                self.wp += 1
                self.event(f"Waypoint {self.wp}/{len(self.route)} reached")
            elif self.sent_wp != self.wp:
                await d.goto(n, e, self.cruise)
                self.sent_wp = self.wp
