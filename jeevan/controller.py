"""Mission state and the commands the dashboard can send."""
import asyncio, contextlib, math, time
from . import config as cfg
from .errors import CommandError
from .fusion import fuse, triage
from .safety import SafetyMixin
from .search import SearchMixin


class Controller(SafetyMixin, SearchMixin):
    def __init__(self, drone, payload, records=None):
        self.records, self.unchecked, self.searched = records, [], set()
        self.batt_mark = (time.monotonic(), 0.0)
        self.flight, self.started = 0, ""
        self.drone, self.payload = drone, payload
        self.state, self.route, self.wp = "IDLE", [], 0
        self.detections, self.events, self.seq = [], [], 0
        self.last_seen = time.monotonic()
        self.lock, self.sent_wp, self.winch = asyncio.Lock(), None, None
        self.prev_mode, self.armed_at = None, 0.0
        self.cruise, self.map, self.seen, self.task = cfg.ALT_M, {}, [], None
        self.frame, self.target = None, None
        self.scanning, self.warned = False, set()
        self.pending, self.rgb_seen, self.phase, self.ignored = [], [], None, []
        payload.drone = drone
        self.trail, self.people_now = [], []
        self.clear_links()

    def event(self, text, level="info"):
        self.seq += 1
        self.events = (self.events + [{"seq": self.seq, "text": text, "level": level}])[-50:]
        print(f"[{level}] {text}", flush=True)
        self.save("mission_log.txt", f"{time.strftime('%Y-%m-%d %H:%M:%S')} [{level}] {text}")

    def save(self, name, line, header=None):
        """Append one line to the records folder. A disk problem must never stop the flight."""
        if not self.records:
            return
        try:
            self.records.mkdir(exist_ok=True)
            f = self.records / name
            new = not f.exists()
            with f.open("a", encoding="utf-8") as out:
                out.write((header + "\n" if new and header else "") + line + "\n")
        except OSError as ex:
            print(f"[error] Could not save record: {ex}", flush=True)
            self.records = None

    @property
    def flying(self):
        return self.drone.armed

    async def command(self, name, args, auto=False):
        # a scan takes many seconds and moves nothing, so it must not block LAND or failsafes
        async with contextlib.nullcontext() if name == "scan" else self.lock:
            fn = getattr(self, f"cmd_{name}", None)
            if not fn:
                raise CommandError(f"Unknown command: {name}")
            if not self.drone.connected:
                raise CommandError("Flight controller not connected")
            msg = await fn(args)
            # an accepted operator command ends the automatic inspection; a refused one must not strand it
            if self.task and not auto and name not in ("speed", "net_loss", "restore"):
                self.task.cancel()
                self.task = None
            self.event(f"{name}: {msg}")
            return msg

    async def cmd_start(self, args):
        d = self.drone
        if d.kind == "MOCK":
            d.fresh_battery()
        if self.flying and self.state != "MOTORS_ON":
            raise CommandError("Already flying")
        if not d.healthy or getattr(d, "home", True) is None:      # real drone: home point must have arrived
            raise CommandError("Preflight failed: GPS/home position not ready")
        if d.batt < cfg.MIN_TAKEOFF_BATT:
            raise CommandError(f"Preflight failed: battery {d.batt:.0f}%")
        route = self.waypoints(args)
        self.route, self.wp, self.sent_wp = route, 0, None
        self.flight, self.started = self.flight + 1, time.strftime("%Y-%m-%d %H:%M:%S")
        self.detections, self.prev_mode = [], d.mode
        self.cruise, self.map, self.seen, self.target = cfg.ALT_M, {}, [], None
        self.warned, self.pending, self.rgb_seen, self.ignored = set(), [], [], []
        self.trail = [(d.n, d.e, 0.0)]
        self.unchecked, self.searched, self.batt_mark = [], set(), (time.monotonic(), d.batt)
        warning = await d.radio_warning()
        if warning:
            self.event(warning, "error")
        self.clear_links()
        self.payload.new_site(route)
        await d.takeoff(cfg.ALT_M)
        self.state = "TAKEOFF"
        return f"taking off to {cfg.ALT_M:.0f} m, {len(route)} waypoints"

    # ---- practice-only buttons (Speed, Net Loss, Triple-Loss, Restore) ----
    def _practice(self, flying=True):
        if self.drone.kind != "MOCK":
            raise CommandError("Practice drone only")
        if flying and not self.flying:
            raise CommandError("Not flying")

    async def cmd_speed(self, args):
        self._practice(flying=False)
        d = self.drone
        d.speed = cfg.SIM_SPEED * 2 if d.speed == cfg.SIM_SPEED else cfg.SIM_SPEED
        return f"practice drone speed {d.speed:.0f} m/s"

    async def cmd_net_loss(self, args):
        """Toggle a pretend network failure."""
        self._practice(flying=self.net_lost_at is None)
        if self.net_lost_at is not None:
            self.net_lost_at, self.last_seen = None, time.monotonic()
            self.link_restored()
            return "test: network back"
        self.net_lost_at = time.monotonic()
        return "test: network lost (press Net Loss again to reconnect)"

    async def cmd_triple_loss(self, args):
        self._practice()
        self.require_software_control()
        if self.winch and not self.winch.done():
            self.winch.cancel()
        await asyncio.wait_for(self.payload.retract(), cfg.WINCH_TIMEOUT_S + self.payload.drop)
        d = self.drone
        d.gps_ok, d.batt = False, min(d.batt, cfg.LAND_BATT)
        self.net_lost_at, self.link_stage = time.monotonic(), "rth"
        await d.hold()                                 # stop here before turning back
        self.remember_path()
        self.state, self.leg = "PATH_RTH", None
        return "test: network, GPS and battery lost, retracing path home"

    async def cmd_restore(self, args):
        self._practice(flying=False)
        d = self.drone
        d.batt = 96.0
        if self.state == "PATH_RTH" and self.leg is not None:      # forget the crumbs already flown back over
            end, here = self.trail[self.leg], (d.n, d.e, d.alt)
            while len(self.trail) > self.leg + 1 and math.dist(self.trail[-1], end) > math.dist(here, end):
                self.trail.pop()
        if self.net_lost_at is not None:
            self.net_lost_at = None
            self.link_restored()
        self.clear_links()
        if self.flying and self.state in ("RTH", "LANDING", "PATH_RTH"):
            await d.goto(d.n, d.e, self.cruise)
            self.state, self.sent_wp, self.phase = "TAKEOFF", None, None
            return "restored: all links and battery, search continues"
        return "restored: all links and battery"

    async def cmd_reset(self, args):
        """Forget the last flight. Used by Reset, Clear Session and the scenario buttons."""
        if self.flying:
            raise CommandError("Land the drone first")
        d = self.drone
        if d.kind == "MOCK":
            d.fresh_battery()
            d.n = d.e = 0.0
        self.state, self.route, self.wp, self.target = "IDLE", [], 0, None
        self.detections, self.events, self.map = [], [], {}
        self.seen, self.pending, self.rgb_seen, self.ignored, self.warned = [], [], [], [], set()
        self.payload.reset()
        self.flight += 1
        self.unchecked, self.searched = [], set()
        self.trail, self.people_now = [], []
        self.clear_links()
        return "cleared"

    async def cmd_motors_on(self, args):
        d = self.drone
        if self.flying:
            raise CommandError("Motors are already on")
        if not d.healthy or d.batt < cfg.MIN_TAKEOFF_BATT:
            raise CommandError("Preflight failed: check GPS and battery")
        self.prev_mode = d.mode
        await d.arm()
        self.state, self.armed_at = "MOTORS_ON", time.monotonic()
        return f"motors idling, off again in {cfg.MOTOR_IDLE_S:.0f} s unless you take off"

    async def cmd_motors_off(self, args):
        if self.state != "MOTORS_ON":
            raise CommandError("Only allowed on the ground after Motors On")
        await self.drone.disarm()
        self.state = "IDLE"
        return "motors off"

    async def cmd_pause(self, args):
        if self.state not in ("TAKEOFF", "SEARCH"):
            raise CommandError("Nothing to pause")
        await self.drone.hold()
        self.state, self.sent_wp = "PAUSED", None
        return "holding position"

    async def cmd_resume(self, args):
        if self.state != "PAUSED":
            raise CommandError("Not paused")
        if self.payload.drop > 0:
            await self.cmd_retract_pod(args)
            return "reeling in the pod; press Resume again when it shows STOWED"
        t, self.target = self.target, None
        if t and "n" in t:
            if t.get("retried"):
                self.not_checked(t)
            else:
                t["retried"] = True
                self.pending.insert(0, t)
        if self.drone.alt < self.cruise - 1:
            await self.drone.goto(self.drone.n, self.drone.e, self.cruise)
            self.state = "TAKEOFF"
        else:
            self.state = "SEARCH"
        return "search resumed"

    def not_checked(self, t, why="inspection was not finished"):
        self.unchecked.append({"n": round(t["n"], 1), "e": round(t["e"], 1), "why": why})
        self.save_finding({"id": f"C-{len(self.unchecked):02d}", "priority": "NOT_CHECKED", **self.unchecked[-1]})
        self.event(f"NOT CHECKED: N{t['n']:.0f} E{t['e']:.0f}, {why}. Unconfirmed: send a crew to look",
                   "error" if why.startswith("URGENT") else "warn")

    async def cmd_rth(self, args):
        if not self.flying:
            raise CommandError("Not flying")
        self.require_software_control()
        if not self.drone.gps_ok:
            raise CommandError("No GPS: use LAND")
        await self._come_home("RTH")
        return "returning to launch"

    async def cmd_land(self, args):
        if not self.flying:
            raise CommandError("Not flying")
        self.require_software_control()
        await self._come_home("LANDING")
        return "landing here"

    async def cmd_deploy_pod(self, args):
        if self.state != "PAUSED":
            raise CommandError("Pause over the target first")
        if self.winch and not self.winch.done():
            raise CommandError("Winch is busy")
        if self.fire_near():
            raise CommandError(f"Fire within {cfg.FIRE_KEEP_OUT_M:.0f} m below: pod stays up")
        d = self.drone
        surface = self.map.get((round(d.n), round(d.e)), 0.0)  # roof or rubble below, if mapped
        metres = min(cfg.WINCH_MAX_M, max(0.0, d.alt - surface - 1.5))
        await self._run_winch(self.payload.deploy(metres))
        return f"lowering pod {metres:.1f} m"

    async def cmd_retract_pod(self, args):
        if self.winch and not self.winch.done():
            self.winch.cancel()
        await self._run_winch(self.payload.retract())
        return "retracting pod"

    async def _run_winch(self, coro):
        self.winch = asyncio.create_task(coro)
        await asyncio.sleep(0.05)          # surface immediate driver errors
        if self.winch.done() and self.winch.exception():
            raise self.winch.exception()

    async def cmd_scan(self, args):
        if self.state != "PAUSED" or self.payload.drop < 1:
            raise CommandError("Pause and deploy the pod first")
        if self.winch and not self.winch.done():
            raise CommandError("Wait for the pod to finish moving")
        if self.scanning:
            raise CommandError("Scan already running")
        d, temp = self.drone, self.target
        if temp and temp.get("radar_only"):        # second look: a later camera glance must not overrule it
            temp = None
        elif not temp or temp["temp"] is None:     # seen by camera first: add the overhead thermal reading
            hot = self.heat_below()
            if hot:
                temp = {"temp": hot[2], "heat": hot[4]}
        n, e, start, self.scanning = d.n, d.e, (d.n, d.e, d.alt), True
        one_reading, pod, flight = False, self.payload.drop, self.flight
        earlier = [x for x in self.detections if math.hypot(n - x["n"], e - x["e"]) < 2.0]
        try:
            heard = await self.listen()
            rpm = heard[0][0] if heard else None
            alone = (temp is None or temp["temp"] is None) and not any(
                math.hypot(n - a, e - b) < 1.5 for a, b in self.rgb_seen)
            if len(heard) > 1 or heard and alone:      # radar is the only proof: it must say the same twice
                if not self.battery_spare():
                    one_reading = True
                else:
                    again = await self.listen()
                    heard = [h for h in heard if any(abs(h[0] - a[0]) <= 3 for a in again)]
        finally:
            self.scanning = False
        if flight != self.flight:
            raise CommandError("A new flight or Reset happened during the scan: result thrown away")
        if abs(self.payload.drop - pod) > 0.1:
            raise CommandError("Pod moved during the scan: result thrown away, scan again")
        if math.dist(start, (d.n, d.e, d.alt)) > cfg.SCAN_MAX_MOVE_M or d.tilt > cfg.SCAN_MAX_TILT_DEG:
            raise CommandError("Drone moved during the scan: result thrown away, scan again")
        if self.target and "at" in self.target:      # listened from beside the person because of fire
            n, e = self.target["at"]
        seen_rgb = any(math.hypot(n - a, e - b) < 1.5 for a, b in self.rgb_seen)
        fresh = [h for h in heard if not any(x["rpm"] and abs(h[0] - x["rpm"]) <= 2 for x in earlier)]
        if heard and not fresh and any(math.hypot(n - x["n"], e - x["e"]) < cfg.SAME_PERSON_M for x in earlier):
            self.target = None
            return "breathing here is already counted"
        if heard and not fresh and temp is not None and temp["temp"] is not None:
            fresh = heard[:1]                       # a body at a new spot: another person at the same rate
        rpm, quality = fresh[0] if fresh else (None, 0.0)
        if rpm is None and temp is None and not seen_rgb:
            if self.target and "n" in self.target:
                self.not_checked(self.target, "radar heard no steady breathing (does not prove it is empty)")
            self.target = None
            return "no breathing detected here (this does not rule out a person)"
        t = temp or {"temp": None, "heat": 0.0}
        th, rgb, rad = fuse(t["heat"], seen_rgb, rpm, quality)
        priority, verdict = triage(th, rgb, rad)
        if self.link_stage:
            self.outbox += 1
        self.detections.append({
            "priority": priority, "verdict": verdict,
            "id": f"T-{len(self.detections) + 1:02d}", "n": round(n, 1), "e": round(e, 1),
            "temp_c": round(t["temp"], 1) if t["temp"] is not None else 0, "rpm": rpm or 0,
            "thermal": th, "rgb": rgb, "radar": rad, "confidence_pct": th + rgb + rad,
            "simulated": self.payload.simulated})
        self.target = None
        x = self.detections[-1]
        if one_reading:
            x["verdict"] += " (one radar reading only, battery low)"
        if len(fresh) > 1:
            x["verdict"] += f"; 1 of {len(fresh)} breathing here"
        # heard from the next spot earlier: flag it, never merge (it could be a second person at the same rate)
        same = next((o for o in earlier if o["rpm"] and any(abs(h[0] - o["rpm"]) <= 2 for h in heard)
                     and (not rpm or abs(rpm - o["rpm"]) <= 2)), None)
        if same:
            x["verdict"] += f"; may be the same person as {same['id']}"
        self.save_finding(x)
        for number, (other, q) in enumerate(fresh[1:], 2):
            self.add_neighbour(n, e, other, q, f"; {number} of {len(fresh)} breathing here")
        if len(fresh) > 1:
            return f"{len(fresh)} people breathing here: {', '.join(f'{r}/min' for r, _ in fresh)}. Needs human check"
        if rpm:
            return f"{priority}: breathing {rpm}/min, {verdict}. Needs human check"
        return f"{priority}: {verdict}. Send someone to check"

    async def listen(self):
        """One radar recording: every breathing rate heard, as [(rpm, quality)], strongest first."""
        self.payload.heard = []
        rpm, quality = await self.payload.scan()
        found = self.payload.heard or ([(rpm, quality)] if rpm else [])
        return sorted(found, key=lambda h: h[1], reverse=True)

    def add_neighbour(self, n, e, rpm, quality, note):
        """Another person heard from the same spot. A queued sighting within reach is taken to be this
        person, so the pod is not lowered a second time for it."""
        near = [t for t in self.pending if math.hypot(t["n"] - n, t["e"] - e) < 1.5]
        t = min(near, key=lambda t: math.hypot(t["n"] - n, t["e"] - e)) if near else None
        temp, heat, seen_rgb = None, 0.0, False
        if t:
            self.pending.remove(t)
            n, e, temp, heat, seen_rgb = t["n"], t["e"], t["temp"], t["heat"], t["temp"] is None
        th, rgb, rad = fuse(heat, seen_rgb, rpm, quality)
        priority, verdict = triage(th, rgb, rad)
        x = {"priority": priority, "verdict": verdict + note, "id": f"T-{len(self.detections) + 1:02d}",
             "n": round(n, 1), "e": round(e, 1), "temp_c": round(temp, 1) if temp is not None else 0,
             "rpm": rpm, "thermal": th, "rgb": rgb, "radar": rad, "confidence_pct": th + rgb + rad,
             "simulated": self.payload.simulated}
        self.detections.append(x)
        self.save_finding(x)

    def waypoints(self, args):
        try:
            route = [(float(p["n"]), float(p["e"])) for p in args["waypoints"]]
        except (KeyError, TypeError, ValueError):
            raise CommandError("Bad waypoint list")
        if not route or len(route) > 50:
            raise CommandError("Need 1 to 50 waypoints")
        if any(not math.hypot(n, e) <= cfg.MAX_RADIUS_M for n, e in route):
            raise CommandError(f"Waypoint outside {cfg.MAX_RADIUS_M:.0f} m geofence")
        return route

    async def cmd_preview(self, args):
        """Practice only: a new random site, shown before take-off."""
        if self.flying:
            raise CommandError("Land the drone first")
        if not self.payload.simulated:
            raise CommandError("Practice payload only")
        self.payload.preview(self.waypoints(args))
        return "new practice site"

    def save_finding(self, x):
        home = getattr(self.drone, "home", None) or ("", "")
        self.save("findings.csv", ",".join(str(v) for v in (
            time.strftime("%Y-%m-%d %H:%M:%S"), x["id"], x["priority"], x["n"], x["e"], home[0], home[1],
            x.get("temp_c") or "", x.get("rpm", ""), x.get("confidence_pct", ""), self.payload.simulated, self.started)),
            header="time,id,priority,north_m,east_m,home_lat,home_lon,temp_c,breaths_per_min,confidence_pct,simulated,flight")

    def battery_spare(self):
        """Enough battery for a second radar reading."""
        return self.drone.batt >= self.return_level() + 10

    async def cmd_stop_pod(self, args):
        if not self.winch or self.winch.done():
            raise CommandError("Winch is not moving")
        self.winch.cancel()
        return f"winch stopped at {self.payload.drop:.1f} m"

    async def run(self):
        while True:
            await asyncio.sleep(0.2)
            try:
                async with self.lock:
                    await self._tick()
            except Exception as ex:
                self.event(f"Control error: {ex}", "error")

    def snapshot(self):
        d = self.drone
        return {
            "backend": d.kind, "connected": d.connected, "healthy": d.healthy,
            "state": self.state, "armed": d.armed, "mode": d.mode,
            "n": d.n, "e": d.e, "alt": d.alt, "yaw": getattr(d, "yaw", 0.0), "battery": d.batt, "tilt": d.tilt,
            "pod_drop_m": self.payload.drop, "payload_simulated": self.payload.simulated,
            "site": self.payload.world if self.payload.simulated else None,
            "alert": self.alert(), "people": self.people_now if d.armed else [],
            "origin": getattr(d, "home", None), "searched_m2": len(self.searched), "waypoint": self.wp, "waypoints": len(self.route),
            "detections": self.detections, "unchecked": sorted(self.unchecked, key=lambda u: not u["why"].startswith("URGENT")), "events": self.events,
            "thermal": [[round(v) for v in row] for row in self.frame] if d.armed and self.frame else None,
            "rgb": self.payload.rgb(), "radar": [[round(v, 1) for v in t] for t in self.payload.wave],
            "breathing": [h[0] for h in self.payload.heard],
            "map": [[n, e, round(h, 1)] for (n, e), h in list(self.map.items())[-1500:]],
        }
