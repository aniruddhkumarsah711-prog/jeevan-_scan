"""Reading the sensors, avoiding obstacles and inspecting targets."""
import asyncio, math, statistics
from . import config as cfg
from .errors import CommandError
from .thermal import ambient_temp, find_hotspots, ground_offset, locate
from .lidar import path_blocked, to_world, update_map


class SearchMixin:
    async def sense(self):
        """Read the sensors, update the map, avoid obstacles, react to heat."""
        d = self.drone
        self.frame = self.payload.thermal()
        cloud = self.payload.cloud()
        rel = to_world(cloud or [], getattr(d, "yaw", 0.0))
        update_map(self.map, rel, d.n, d.e, d.alt)
        for part, missing, text in (("thermal", not self.frame, "No thermal image: area is NOT being searched"),
                                    ("lidar", cloud is None, "No LiDAR: obstacle avoidance is OFF")):
            if missing and part not in self.warned and self.state == "SEARCH":
                self.warned.add(part)
                self.event(text, "error")
        if self.state == "RTH":
            await self.return_home(rel)
            return True
        if self.state in ("SEARCH", "PAUSED"):
            self.look_for_people()
        if self.state != "SEARCH" or (self.wp >= len(self.route) and not self.pending):
            return False
        if cloud == []:
            if not self.payload.simulated:     # fitted but silent: do not fly blind
                await self.drone.hold()
                self.state, self.sent_wp = "PAUSED", None
                self.event("LiDAR data stopped: holding position", "error")
                return True
        elif cloud and self.wp < len(self.route):
            n, e = self.route[self.wp]
            if path_blocked(rel, n - d.n, e - d.e):
                if self.cruise + 3 <= cfg.MAX_ALT_M:
                    self.cruise += 3
                    await d.goto(d.n, d.e, self.cruise)
                    self.state, self.sent_wp = "TAKEOFF", None
                    self.event(f"Obstacle ahead: climbing to {self.cruise:.0f} m", "warn")
                else:
                    await d.hold()
                    self.state, self.sent_wp = "PAUSED", None
                    self.event("Path blocked at maximum height: holding", "error")
                return True
        if self.pending:
            return await self.go_to_target(rel)
        return False

    def add_target(self, n, e, temp, heat):
        if math.hypot(n, e) > cfg.MAX_RADIUS_M or any(math.hypot(n - a, e - b) < cfg.SAME_PERSON_M for a, b in self.seen):
            return
        self.seen.append((n, e))
        self.pending.append({"n": n, "e": e, "temp": temp, "heat": heat})

    def look_for_people(self):
        """Queue every thermal and RGB sighting so neighbours are not lost."""
        d, yaw = self.drone, getattr(self.drone, "yaw", 0.0)
        if d.alt < cfg.ALT_M - 2:
            return
        self.people_now = self.payload.people()
        cams = [ground_offset(u, v, d.alt, yaw, cfg.RGB_HFOV, 0.75) for u, v in self.people_now]
        cams = [(d.n + dn, d.e + de) for dn, de in cams]
        self.rgb_seen += cams
        if self.frame:
            half_e = d.alt * math.tan(math.radians(cfg.THERMAL_HFOV / 2))
            half_n = half_e * len(self.frame) / len(self.frame[0])
            self.searched.update((n, e) for n in range(math.ceil(d.n - half_n), math.floor(d.n + half_n) + 1)
                                 for e in range(math.ceil(d.e - half_e), math.floor(d.e + half_e) + 1))
            amb = ambient_temp(self.frame)
            if 31 <= amb <= 37 and "ambient" not in self.warned:
                self.warned.add("ambient")
                self.event(f"Surroundings are {amb:.0f} C, close to body heat: thermal may miss people", "error")
            px = 2 * d.alt * math.tan(math.radians(cfg.THERMAL_HFOV / 2)) / len(self.frame[0])
            for hot in find_hotspots(self.frame, px):
                n, e = locate(hot, self.frame, d.n, d.e, d.alt, yaw)
                label = hot[3]
                if label in ("body", "unsure"):
                    self.add_target(n, e, hot[2], hot[4])
                elif not any(math.hypot(n - a, e - b) < 3 for a, b, _ in self.ignored):
                    self.ignored.append((n, e, label))
                    self.event(f"{'Fire' if label == 'fire' else 'Heat that is not body shaped'} "
                               f"({hot[2]:.0f} C) at N{n:.0f} E{e:.0f}"
                               + (": thermal cannot see people right beside it, send a crew" if label == "fire" else ""), "warn")
        for n, e in cams:              # seen by camera only, e.g. a cold person
            self.add_target(n, e, None, 0.0)

    def heat_below(self):
        """A body shape in the thermal picture right under the drone, or None."""
        d, yaw = self.drone, getattr(self.drone, "yaw", 0.0)
        frame = self.payload.thermal()
        if frame:
            px = 2 * d.alt * math.tan(math.radians(cfg.THERMAL_HFOV / 2)) / len(frame[0])
            for hot in find_hotspots(frame, px):
                n, e = locate(hot, frame, d.n, d.e, d.alt, yaw)
                if hot[3] in ("body", "unsure") and math.hypot(n - d.n, e - d.e) < cfg.SAME_PERSON_M:
                    return hot
        return None

    def fire_near(self):
        """(north, east) of anything over 60 C within cfg.FIRE_KEEP_OUT_M of the drone, or None.
        Uses the picture now and the fires already seen: the picture only reaches a few metres."""
        d, frame = self.drone, self.payload.thermal()
        limit = cfg.FIRE_KEEP_OUT_M
        spots = []
        if frame:
            h, w = len(frame), len(frame[0])
            width = 2 * d.alt * math.tan(math.radians(cfg.THERMAL_HFOV / 2))
            for y in range(h):
                for x in range(w):
                    if frame[y][x] > 60:
                        dn, de = ground_offset(x / w, y / h, d.alt, getattr(d, "yaw", 0.0), cfg.THERMAL_HFOV, h / w)
                        if math.hypot(dn, de) <= limit:
                            spots.append((d.n + dn, d.e + de))
        spots += [(n, e) for n, e, label in self.ignored                 # remembered centre: allow 1 m for its size
                  if label == "fire" and math.hypot(n - d.n, e - d.e) <= limit + 1.0]
        if not spots:
            return None
        return min(spots, key=lambda p: math.hypot(p[0] - d.n, p[1] - d.e))

    async def step_away(self, n, e, fire):
        """Move 1.2 m from the sighting, away from the fire: still in radar reach. True if that is clear."""
        dn, de = n - fire[0], e - fire[1]
        length = math.hypot(dn, de)
        if length < 0.5:
            return False
        goal = (n + 1.2 * dn / length, e + 1.2 * de / length)
        await self.drone.goto(*goal, self.cruise)
        while math.hypot(self.drone.n - goal[0], self.drone.e - goal[1]) >= 0.2:
            await asyncio.sleep(0.2)
            if self.state != "PAUSED":
                raise CommandError("interrupted")
        return not self.fire_near()

    def warm_below(self):
        """Uneven body-range warmth under the drone (a flat slab is even), and no fire within 3 m."""
        frame = self.payload.thermal()
        if not frame:
            return False
        h, w = len(frame), len(frame[0])
        px = 2 * self.drone.alt * math.tan(math.radians(cfg.THERMAL_HFOV / 2)) / w

        def near(metres):
            return [(x, y) for y in range(h) for x in range(w) if math.hypot(x - w / 2, y - h / 2) * px <= metres]

        def smooth(x, y):
            cells = [frame[b][a] for b in range(max(0, y - 1), min(h, y + 2)) for a in range(max(0, x - 1), min(w, x + 2))]
            return sum(cells) / len(cells)

        amb = ambient_temp(frame)

        warm = [frame[y][x] for x, y in near(1.0)
                if cfg.BODY_TEMP[0] <= frame[y][x] <= cfg.BODY_TEMP[1] and abs(smooth(x, y) - amb) >= cfg.MIN_CONTRAST]
        return len(warm) >= 8 and statistics.pstdev(warm) >= 0.6

    def person_below(self):
        """A body shape or a camera sighting right under the drone."""
        d, yaw = self.drone, getattr(self.drone, "yaw", 0.0)
        return bool(self.heat_below()) or any(
            math.hypot(*ground_offset(u, v, d.alt, yaw, cfg.RGB_HFOV, 0.75)) < cfg.SAME_PERSON_M
            for u, v in self.payload.people())

    async def go_to_target(self, rel):
        d, t = self.drone, self.pending.pop(0)
        n, e = t["n"], t["e"]
        if path_blocked(rel, n - d.n, e - d.e, look=math.hypot(n - d.n, e - d.e)):
            if self.cruise + 3 <= cfg.MAX_ALT_M:
                self.cruise += 3
                self.pending.insert(0, t)
                await d.goto(d.n, d.e, self.cruise)
                self.state, self.sent_wp = "TAKEOFF", None
                self.event(f"Obstacle before target: climbing to {self.cruise:.0f} m", "warn")
            else:
                self.not_checked(t)
            return True
        self.target, self.state, self.sent_wp = t, "PAUSED", None
        heat = f"Heat {t['temp']:.1f} C" if t["temp"] is not None else "Camera sighting"
        self.event(f"{heat} at N{n:.0f} E{e:.0f}: moving over it")
        await d.goto(n, e, self.cruise)
        if self.payload.simulated:
            self.task = asyncio.create_task(self.investigate(n, e))
        else:
            self.task = asyncio.create_task(self.advise(t))
        return True

    async def advise(self, t):
        """Real drone: once over the sighting, say what the sensors see. The operator decides."""
        while math.hypot(self.drone.n - t["n"], self.drone.e - t["e"]) >= 0.4:
            await asyncio.sleep(0.2)
            if self.state != "PAUSED" or self.target is not t:
                return
        if self.person_below():
            text = "Body seen below: check the area is safe, then Deploy Pod and Scan"
        elif self.warm_below():
            self.target = {**t, "radar_only": True}
            text = "Warm but no body shape: if safe, Deploy Pod and Scan to listen for breathing"
        else:
            text = "No body seen below: look by eye. Scan if in doubt, or press Resume"
        self.event(text, "warn")

    async def recheck(self, x, n, e):
        """Radar was the only proof: listen again from 0.8 m away before trusting it."""
        async def wait(done):
            while not done():
                await asyncio.sleep(0.2)
                if self.state != "PAUSED":
                    raise CommandError("interrupted")
        await self.command("retract_pod", {}, auto=True)
        await wait(lambda: self.winch.done())
        await self.drone.goto(n + 0.8, e, self.cruise)
        await wait(lambda: math.hypot(self.drone.n - n - 0.8, self.drone.e - e) < 0.2)
        if self.fire_near():                  # the second spot is too close to a fire
            return
        await self.command("deploy_pod", {}, auto=True)
        await wait(lambda: self.winch.done())
        if any(abs(h[0] - x["rpm"]) <= 3 for h in await self.listen()):
            x["verdict"] += "; heard again from a second spot"
        else:
            x["priority"], x["verdict"] = "P3", x["verdict"] + "; NOT heard from a second spot"
        self.save_finding(x)
        self.event(f"{x['id']}: {x['priority']}, {x['verdict']}", "warn")

    async def investigate(self, n, e):
        """Simulation only: lower pod, scan, reel in, continue. Stops if anything else takes over."""
        async def wait(done):
            while not done():
                await asyncio.sleep(0.2)
                if self.state != "PAUSED":
                    raise CommandError("interrupted")
        try:
            await wait(lambda: math.hypot(self.drone.n - n, self.drone.e - e) < 0.4)
            t, unclear = self.target, not self.person_below()
            if unclear:                            # could be a person against hot debris
                if not self.warm_below():
                    self.not_checked(t, "no body seen overhead, pod kept up (nothing warm below, or fire near)")
                    self.target = None
                    await self.command("resume", {}, auto=True)
                    return
                self.target = {**t, "radar_only": True}   # only the radar can decide now
                self.event(f"Warm but no body shape at N{n:.0f} E{e:.0f}: lowering the radar to listen", "warn")
            fire = self.fire_near()
            if fire:
                if not await self.step_away(n, e, fire):
                    self.not_checked(t, "URGENT: body shape seen next to fire, pod kept up" if not unclear
                                     else "fire close by, pod kept up")
                    self.target = None
                    await self.command("resume", {}, auto=True)
                    return
                self.target = {**self.target, "at": (n, e)}     # the record stays at the person, not the pod
                self.event("Fire close: listening from the side away from it", "warn")
            found = len(self.detections)
            await self.command("deploy_pod", {}, auto=True)
            await wait(lambda: self.winch.done())
            for attempt in (1, 2):
                try:
                    await self.command("scan", {}, auto=True)
                    break
                except CommandError as ex:
                    if "moved during" not in str(ex):
                        raise
                    self.event(f"{ex}", "warn")
                    if attempt == 2 and self.target:
                        self.not_checked(t, "drone kept moving during the scan")
                        self.target = None
            new = self.detections[found:]
            if len(new) == 1 and not fire and new[0]["rpm"] and not (new[0]["thermal"] or new[0]["rgb"]) and self.battery_spare():
                await self.recheck(new[0], n, e)
            await self.command("retract_pod", {}, auto=True)
            await wait(lambda: self.winch.done())
            await self.command("resume", {}, auto=True)
        except CommandError as ex:
            self.event(f"Automatic inspection stopped: {ex}", "warn")
