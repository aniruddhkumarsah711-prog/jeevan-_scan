"""Flight: software-only drone for practice."""
import asyncio, math, time
from . import config as cfg


class MockDrone:
    """Software-only drone for testing the whole chain without hardware."""
    kind = "MOCK"

    def __init__(self):
        self.n = self.e = self.alt = 0.0
        self.batt, self.armed, self.mode = 96.0, False, "HOLD"
        self.target, self.healthy, self.connected = None, True, True
        self.tilt = 0.0
        self.speed, self.gps_ok = cfg.SIM_SPEED, True

    async def connect(self):
        asyncio.create_task(self._physics())

    def fresh_battery(self):
        """The mock gets a charged battery for each new flight."""
        if not self.armed and self.batt < 60:
            self.batt = 96.0

    async def _physics(self):
        last = time.monotonic()
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            dt, last = min(now - last, 0.2), now
            if not self.armed:
                continue
            self.batt = max(0.0, self.batt - 0.08 * dt)
            if self.target:
                tn, te, ta = self.target
                d = math.dist((self.n, self.e, self.alt), self.target)
                if d > 0.01:
                    k = min(1.0, self.speed * dt / d)
                    self.n += (tn - self.n) * k
                    self.e += (te - self.e) * k
                    self.alt += (ta - self.alt) * k
            if self.mode in ("LAND", "RETURN_TO_LAUNCH") and self.alt < 0.05 \
                    and math.hypot(self.n - self.target[0], self.e - self.target[1]) < 0.2:
                self.armed, self.mode, self.alt = False, "HOLD", 0.0

    async def radio_warning(self):
        return None

    async def arm(self):
        self.armed, self.mode, self.target = True, "HOLD", None

    async def disarm(self):
        self.armed = False

    async def takeoff(self, alt):
        self.armed, self.mode, self.target = True, "TAKEOFF", (self.n, self.e, alt)

    async def goto(self, n, e, alt):
        self.mode, self.target = "HOLD", (n, e, alt)

    async def hold(self):
        self.mode, self.target = "HOLD", (self.n, self.e, self.alt)

    async def rth(self):
        self.mode = "RETURN_TO_LAUNCH"
        self.target = (0.0, 0.0, max(self.alt, cfg.ALT_M))
        asyncio.create_task(self._descend_at_home())

    async def _descend_at_home(self):
        while self.mode == "RETURN_TO_LAUNCH" and self.armed:
            if math.hypot(self.n, self.e) < 0.2:
                self.target = (0.0, 0.0, 0.0)
                return
            await asyncio.sleep(0.1)

    async def land(self):
        self.mode, self.target = "LAND", (self.n, self.e, 0.0)
