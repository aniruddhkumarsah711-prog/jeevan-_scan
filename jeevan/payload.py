"""Joins the sensor files into one simulated set and one real set."""
import asyncio, math, random, collections, threading, time
from .errors import CommandError
from .winch import real_winch, sim_winch
from .radar import breathing_rates, real_radar, sim_radar
from .thermal import read_thermal, sim_thermal
from .rgb import read_rgb, sim_rgb_people, detect_standing
from .lidar import sim_lidar, start_lidar
from .world import make_world


def open_camera(pay, src, reader, attr):
    """Read a camera in the background; keeps (time, data) in pay.<attr>."""
    import cv2
    cap = cv2.VideoCapture(int(src) if str(src).isdigit() else src)  # or a GStreamer pipeline
    if attr == "frame":
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"Y16 "))
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)

    def loop():
        while True:
            data = reader(cap)
            if data is not None:
                setattr(pay, attr, (time.monotonic(), data))
            time.sleep(0.1)
    threading.Thread(target=loop, daemon=True).start()


def open_rgb(pay, src, model, fallback=None):
    net = None
    if model:
        import cv2
        net = cv2.dnn.readNetFromONNX(model)
    open_camera(pay, src, lambda cap: read_rgb(cap, net, fallback), "jpg")


def latest_jpg(pay):
    return pay.jpg[1][0] if time.monotonic() - pay.jpg[0] < 2 else None


def seen_from(drone, world):
    """The site in the drone's own frame (it at 0,0, nose up), which is what a body-fixed sensor sees."""
    c, s = math.cos(math.radians(getattr(drone, "yaw", 0.0))), math.sin(math.radians(getattr(drone, "yaw", 0.0)))

    def turn(n, e):
        return (n - drone.n) * c + (e - drone.e) * s, -(n - drone.n) * s + (e - drone.e) * c

    objects = []
    for o in world["objects"]:
        n, e = turn(o["n"], o["e"])
        objects.append({**o, "n": n, "e": e, "heading": o.get("heading", 0.0) - getattr(drone, "yaw", 0.0)})
    return {"objects": objects, "boxes": [(*turn(n, e), half, high) for n, e, half, high in world["boxes"]]}


class MockPayload:
    """All parts simulated from a random world."""
    simulated = True

    def __init__(self, seed=None, webcam=None, model=None):
        self.drop, self.drone, self.seed, self.wave = 0.0, None, seed, []
        self.heard, self.planned = [], None
        self.jpg = (0, None)
        if webcam is not None:
            open_rgb(self, webcam, model, detect_standing)
        self.world = {"objects": [], "boxes": []}

    def preview(self, route):
        """A fresh random site. With --seed the same series of sites comes out every run."""
        self.world, self.planned = make_world(route, self.seed), list(route)
        if self.seed is not None:
            self.seed = random.Random(self.seed).randrange(10 ** 9)

    def new_site(self, route):
        if self.planned != list(route):          # keep the site already shown for this route
            self.preview(route)
        self.planned = None

    def reset(self):
        self.world, self.wave, self.drop = {"objects": [], "boxes": []}, [], 0.0
        self.heard, self.planned = [], None

    async def deploy(self, metres):
        await sim_winch(self, metres)

    async def retract(self):
        await sim_winch(self, 0.0)

    async def scan(self):
        traces, fs = sim_radar(self.world, self.drone.n, self.drone.e)
        for part in range(1, 16):   # shortcut: 20 s of signal delivered in 3 s to keep the demo quick
            await asyncio.sleep(0.2)
            self.wave = [t[:len(t) * part // 15] for t in traces]
        self.heard = [(rpm, min(1.0, ratio / 15)) for t in traces for rpm, ratio in breathing_rates(t, fs)]
        return max(self.heard, key=lambda h: h[1]) if self.heard else (None, 0.0)

    def thermal(self):
        d = self.drone
        return sim_thermal(seen_from(d, self.world), 0.0, 0.0, d.alt)

    def rgb(self):
        return latest_jpg(self)

    def people(self):
        d = self.drone
        return sim_rgb_people(seen_from(d, self.world), 0.0, 0.0, d.alt)

    def cloud(self):
        d = self.drone
        return sim_lidar(seen_from(d, self.world), 0.0, 0.0, d.alt)


class HardwarePayload:
    """Real parts. Anything not configured refuses, so nothing is ever made up."""
    simulated, drop, wave, heard = False, 0.0, [], []

    def __init__(self, winch=False, radar=None, thermal=None, rgb=None, lidar_port=None, model=None):
        self.drone, self.has_winch, self.port = None, winch, None
        self.frame, self.jpg, self.points = (0, None), (0, None), None
        if radar:
            import serial  # pyserial
            self.port = serial.Serial(radar, 115200, timeout=0.2)
        if thermal is not None:
            open_camera(self, thermal, read_thermal, "frame")
        if rgb is not None:
            open_rgb(self, rgb, model)
        if lidar_port:
            self.points = collections.deque(maxlen=20000)
            start_lidar(lidar_port, self.points)

    def new_site(self, route):
        pass

    def reset(self):
        self.wave = []

    async def deploy(self, metres):
        if not self.has_winch:
            raise CommandError("Winch not configured (--winch)")
        await real_winch(self, metres)

    async def retract(self):
        if self.drop:
            await real_winch(self, 0.0)

    async def scan(self):
        if not self.port:
            raise CommandError("Radar not configured (--radar)")
        return await asyncio.to_thread(real_radar, self.port)

    def thermal(self):
        return self.frame[1] if time.monotonic() - self.frame[0] < 1 else None

    def rgb(self):
        return latest_jpg(self)

    def people(self):
        fresh = time.monotonic() - self.jpg[0] < 2
        return [(x + w / 2, y + h / 2) for x, y, w, h in self.jpg[1][1]] if fresh else []

    def cloud(self):
        """None means the LiDAR is not fitted; [] means fitted but silent."""
        if self.points is None:
            return None
        cut = time.monotonic() - 0.3
        return [p for t, p in list(self.points) if t > cut]
