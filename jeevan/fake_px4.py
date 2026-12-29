"""A stand-in for PX4 + MAVSDK, so drone_px4.py can be run and checked with nothing installed.

It answers the same calls the way the program expects PX4 to. It is NOT PX4: no flight physics,
no real radio or sensors. Passing here does not replace the PX4 simulator or a flight test."""
import asyncio, math, time
from types import SimpleNamespace as NS

LAT, LON, ABS = 12.9716, 77.5946, 900.0      # where the pretend drone starts
SPEED, CLIMB = 8.0, 4.0                      # m/s


class System:
    def __init__(self):
        self.n = self.e = self.alt = self.yaw = 0.0
        self.batt, self.armed, self.mode = 96.0, False, "HOLD"
        self.gps, self.goal, self.takeoff_alt, self.armed_at = True, None, 10.0, 0.0
        self.fault = None                    # "rc", "gps" or "battery": happens 8 s into the air
        self.airborne_since = None
        self.core = NS(connection_state=lambda: self._stream(lambda: NS(is_connected=True)))
        self.telemetry = NS(
            home=lambda: self._stream(lambda: NS(latitude_deg=LAT, longitude_deg=LON, absolute_altitude_m=ABS)),
            position=lambda: self._stream(self._position),
            battery=lambda: self._stream(lambda: NS(remaining_percent=self.batt)),
            armed=lambda: self._stream(lambda: self.armed),
            flight_mode=lambda: self._stream(lambda: NS(name=self.mode)),
            health=lambda: self._stream(lambda: NS(is_global_position_ok=self.gps, is_home_position_ok=True,
                                                   is_armable=True)),
            attitude_euler=lambda: self._stream(lambda: NS(roll_deg=0.0, pitch_deg=0.0, yaw_deg=self.yaw)))
        self.action = NS(arm=self.arm, disarm=self.disarm, takeoff=self.takeoff, hold=self.hold, land=self.land,
                         set_takeoff_altitude=self.set_takeoff_altitude, goto_location=self.goto_location,
                         return_to_launch=self.return_to_launch)
        self.param = NS(get_param_int=self.get_param_int)

    async def connect(self, system_address=None):
        asyncio.create_task(self._fly())

    async def _stream(self, value):
        while True:
            yield value()
            await asyncio.sleep(0.05)

    def _position(self):
        return NS(latitude_deg=LAT + self.n / 111320.0,
                  longitude_deg=LON + self.e / (111320.0 * math.cos(math.radians(LAT))),
                  relative_altitude_m=self.alt)

    def _need(self, ok, why):
        if not ok:
            raise RuntimeError(f"COMMAND_DENIED: {why}")

    async def arm(self):
        self._need(self.gps and self.batt > 5, "not ready to arm")
        self.armed, self.mode, self.goal, self.armed_at = True, "HOLD", None, time.monotonic()

    async def disarm(self):
        self._need(self.alt < 0.3, "in the air")
        self.armed, self.goal = False, None

    async def set_takeoff_altitude(self, alt):
        self.takeoff_alt = alt

    async def takeoff(self):
        self._need(self.armed, "not armed")
        self.mode, self.goal = "TAKEOFF", (self.n, self.e, self.takeoff_alt)

    async def goto_location(self, lat, lon, abs_alt, yaw):
        self._need(self.armed, "not armed")
        n = (lat - LAT) * 111320.0
        e = (lon - LON) * 111320.0 * math.cos(math.radians(LAT))
        if math.hypot(n - self.n, e - self.e) > 0.5:
            self.yaw = yaw                   # PX4 turns the nose the way it was told
        self.mode, self.goal = "HOLD", (n, e, abs_alt - ABS)

    async def hold(self):
        self.mode, self.goal = "HOLD", (self.n, self.e, self.alt)

    async def land(self):
        self.mode, self.goal = "LAND", (self.n, self.e, 0.0)

    async def return_to_launch(self):
        self.mode, self.goal = "RETURN_TO_LAUNCH", (0.0, 0.0, max(self.alt, 12.0))

    async def get_param_int(self, name):
        return 2                             # NAV_DLL_ACT: return home on radio loss

    async def _fly(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            dt, last = min(now - last, 0.2), now
            if not self.armed:
                self.airborne_since = None
                continue
            self.batt = max(0.0, self.batt - 0.08 * dt)
            if self.alt > 2 and self.airborne_since is None:
                self.airborne_since = now
            if self.fault and self.airborne_since and now - self.airborne_since > 8:
                if self.fault == "rc":
                    self.mode, self.goal = "POSCTL", (self.n, self.e, self.alt)
                elif self.fault == "gps":
                    self.gps = False
                else:
                    self.batt = 14.0
                self.fault = None
            if not self.goal:
                continue
            gn, ge, ga = self.goal
            flat = math.hypot(gn - self.n, ge - self.e)
            if flat > 0.01:
                k = min(1.0, SPEED * dt / flat)
                self.n += (gn - self.n) * k
                self.e += (ge - self.e) * k
            self.alt += max(-CLIMB * dt, min(CLIMB * dt, ga - self.alt))
            here = flat < 0.2
            if self.mode == "RETURN_TO_LAUNCH" and here and ga > 0:
                self.goal = (0.0, 0.0, 0.0)
            elif self.mode in ("LAND", "RETURN_TO_LAUNCH") and here and self.alt < 0.05:
                self.armed, self.mode, self.alt = False, "HOLD", 0.0
