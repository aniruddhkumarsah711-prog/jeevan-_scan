"""Flight: PX4 flight controller through MAVSDK."""
import asyncio, math


class MavsdkDrone:
    """PX4 via MAVSDK-Python. Test in SITL before any real flight."""
    kind = "MAVSDK"

    def __init__(self, address):
        if address == "fake":                 # built-in stand-in, nothing to install
            from .fake_px4 import System
        else:
            from mavsdk import System
        self.address, self.sys = address, System()
        self.n = self.e = self.alt = 0.0
        self.batt, self.armed, self.mode = 0.0, False, "UNKNOWN"
        self.healthy = self.connected = False
        self.tilt = self.yaw = 0.0
        self.gps_ok = True
        self.home = None  # (lat, lon, absolute altitude)

    async def connect(self):
        await self.sys.connect(system_address=self.address)
        for coro in (self._conn(), self._pos(), self._batt(), self._armed(),
                     self._mode(), self._health(), self._home(), self._attitude()):
            asyncio.create_task(coro)

    async def _conn(self):
        async for s in self.sys.core.connection_state():
            self.connected = s.is_connected

    async def _home(self):
        async for h in self.sys.telemetry.home():
            self.home = (h.latitude_deg, h.longitude_deg, h.absolute_altitude_m)

    async def _pos(self):
        async for p in self.sys.telemetry.position():
            if not self.home or math.isnan(p.latitude_deg + p.longitude_deg + p.relative_altitude_m):
                continue
            lat0, lon0, _ = self.home
            self.n = (p.latitude_deg - lat0) * 111320.0
            self.e = (p.longitude_deg - lon0) * 111320.0 * math.cos(math.radians(lat0))
            self.alt = p.relative_altitude_m

    async def _batt(self):
        async for b in self.sys.telemetry.battery():
            if not math.isnan(b.remaining_percent):
                self.batt = b.remaining_percent  # 0..100

    async def _armed(self):
        async for a in self.sys.telemetry.armed():
            self.armed = a

    async def _mode(self):
        async for m in self.sys.telemetry.flight_mode():
            self.mode = m.name

    async def _health(self):
        async for h in self.sys.telemetry.health():
            self.gps_ok = h.is_global_position_ok
            self.healthy = h.is_global_position_ok and h.is_home_position_ok and h.is_armable

    async def _attitude(self):
        async for a in self.sys.telemetry.attitude_euler():
            if not math.isnan(a.roll_deg + a.pitch_deg + a.yaw_deg):
                self.tilt, self.yaw = max(abs(a.roll_deg), abs(a.pitch_deg)), a.yaw_deg

    async def radio_warning(self):
        """The staged net-loss steps need the radio; if it drops only PX4's own failsafe can act."""
        try:
            action = await asyncio.wait_for(self.sys.param.get_param_int("NAV_DLL_ACT"), 3)
        except Exception:
            return "Could not read NAV_DLL_ACT: check the radio-loss failsafe in QGroundControl"
        return "PX4 radio-loss failsafe is OFF (NAV_DLL_ACT=0): set it to Return in QGroundControl" if action == 0 else None

    async def arm(self):
        await self.sys.action.arm()
        # "armed" arrives by telemetry a moment later; returning early would look like "already landed"
        for _ in range(50):
            if self.armed:
                return
            await asyncio.sleep(0.1)
        raise RuntimeError("PX4 accepted arming but never reported armed")

    async def disarm(self):
        await self.sys.action.disarm()  # ground only; never use kill()

    async def takeoff(self, alt):
        await self.sys.action.set_takeoff_altitude(alt)
        await self.arm()
        await self.sys.action.takeoff()

    async def goto(self, n, e, alt):
        lat0, lon0, abs0 = self.home
        lat = lat0 + n / 111320.0
        lon = lon0 + e / (111320.0 * math.cos(math.radians(lat0)))
        yaw = math.degrees(math.atan2(e - self.e, n - self.n))
        await self.sys.action.goto_location(lat, lon, abs0 + alt, yaw)

    async def hold(self):
        await self.sys.action.hold()

    async def rth(self):
        await self.sys.action.return_to_launch()

    async def land(self):
        await self.sys.action.land()
