"""Run from the main folder:  python tests/test_all.py   (takes about 5 minutes)
Driver tests need numpy and opencv; without them they are skipped."""
import asyncio, math, random, struct, sys, time, types
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import importlib
import jeevan.config as cfg
s = types.SimpleNamespace()
for name in "errors drone_mock drone_px4 winch radar thermal rgb lidar fusion world payload safety controller".split():
    s.__dict__.update({k: v for k, v in vars(importlib.import_module("jeevan." + name)).items() if not k.startswith("__")})

def check_processing():
    rng = random.Random(1)
    person = lambda n, e, t=34, rpm=17: {"kind": "person", "n": n, "e": e, "temp": t, "rpm": rpm}
    w = {"objects": [person(1.0, -1.5)], "boxes": [(6, 0, 2, 14)]}
    img = s.sim_thermal(w, 0, 0, 12, rng)
    (hot,) = s.find_hotspots(img)
    n, e = s.locate(hot, img, 0, 0, 12, 0)
    assert math.hypot(n - 1, e + 1.5) < 0.4 and hot[3] == "body"; print("PASS thermal finds, locates, labels body")
    img = s.sim_thermal({"objects": [{"kind": "debris", "n": 0, "e": 0, "temp": 34, "rpm": 0}]}, 0, 0, 12, rng)
    assert s.find_hotspots(img)[0][3] != "body"; print("PASS warm flat slab is not 'body'")
    hot_ground = [[42 + rng.gauss(0, .3) for _ in range(80)] for _ in range(64)]
    for y in range(20, 38):
        for x in range(30, 36): hot_ground[y][x] = 34 + (y % 3)
    assert s.find_hotspots(hot_ground)[0][3] == "body"; print("PASS body cooler than hot ground is found")
    two = s.find_hotspots(s.sim_thermal({"objects": [person(0, -0.8), person(0, 0.8)]}, 0, 0, 12, rng))
    assert len(two) == 2; print("PASS two people 1.6 m apart are two targets")
    wave, fs = s.sim_radar(w, 1, -1.5, rng)
    assert abs(s.breathing_rate(wave[0], fs)[0] - 17) <= 1
    false = sum(s.breathing_rate(s.sim_radar(w, 30, 30, rng)[0][0], 10)[0] is not None for _ in range(100))
    print(f"radar false alarms {false}/100"); assert false <= 3; print("PASS radar rate")
    rel = s.to_world(s.sim_lidar(w, 0, 0, 12), 0)
    assert s.path_blocked(rel, 10, 0) and not s.path_blocked(rel, -10, 0); print("PASS lidar sees obstacle ahead only")
    assert s.fuse(1, True, 15, 1) == (35, 25, 40) and s.fuse(1, False, None, 1) == (35, 0, 0); print("PASS fusion weights")

def check_drivers():
    head = bytearray(36); struct.pack_into("<H", head, 5, 2); head[10] = 1
    pk = bytes(head) + struct.pack("<iiiBB", 1500, -200, -3000, 9, 0) + bytes(14)
    assert s.parse_livox(pk) == [(1.5, -0.2, -3.0)] and s.parse_livox(b"x") == []; print("PASS Mid-360 parser")
    assert s.x4_frame(b"\x22") == bytes.fromhex("7d225f7e") and s.x4_frame(b"\x20\x01") == bytes.fromhex("7d20015c7e")
    sleep = b"\x50" + struct.pack("<I", 0x2375A16C) + bytes(4) + b"\x00" + bytes(3) + struct.pack("<f", 15.0)
    class Port:
        def __init__(self, frames): self.buf, self.n = b"", frames
        def write(self, b):
            self.buf += s.x4_frame(b"\x10")
            if b == s.x4_frame(b"\x20\x01"): self.buf += s.x4_frame(sleep) * self.n
        def read(self, k): c, self.buf = self.buf[:1], self.buf[1:]; return c
    assert s.real_radar(Port(6), 1)[0] == 15
    try: s.real_radar(Port(0), 0.3); raise AssertionError
    except s.CommandError: print("PASS X4M200 driver (fake port)")
    try:
        import numpy as np, cv2
    except ImportError:
        print('SKIP camera tests (numpy/opencv not installed)')
        return
    class Cap:
        def read(self): return True, np.full((512, 640), 30715, dtype=np.uint16)
    img = s.read_thermal(Cap()); assert (len(img), len(img[0])) == (64, 80) and abs(img[0][0] - 34) < .01
    print("PASS thermal camera conversion (fake camera)")
    out = np.zeros((1, 84, 8400), dtype=np.float32)
    out[0, :5, 0] = (320, 320, 64, 128, 0.9); out[0, :5, 1] = (322, 320, 64, 128, 0.8)
    class Net:
        def setInput(self, x): assert x.shape == (1, 3, 640, 640)
        def forward(self): return out
    (box,) = s.detect_people(np.zeros((480, 640, 3), np.uint8), Net()); assert abs(box[0] - 0.45) < .01
    print("PASS RGB person decoding (fake model)")

async def mission(seed):
    d = s.MockDrone(); await d.connect()
    p = s.MockPayload(seed); c = s.Controller(d, p); run = asyncio.create_task(c.run())
    route = [{"n": n, "e": e} for n, e in ((9, 7), (20, 10), (21, 18), (14, 26), (6, 22), (5, 13))]
    await c.command("start", {"waypoints": route})
    t0 = time.monotonic()
    while d.armed and time.monotonic() - t0 < 300:
        c.last_seen = time.monotonic(); await asyncio.sleep(0.5)
    people = [o for o in p.world["objects"] if o["kind"] == "person"]
    hits = [o for o in people if any(x["rpm"] and math.hypot(x["n"]-o["n"], x["e"]-o["e"]) < 2 for x in c.detections)]
    print(f"MISSION seed {seed}: {len(people)} people, {len(hits)} found breathing, {len(c.detections)} logged, map cells {len(c.map)}, "
          f"max alt {c.cruise:.0f}, pod {p.drop:.1f}, landed {not d.armed}, {time.monotonic()-t0:.0f}s")
    run.cancel()

async def missions():
    await asyncio.gather(*(mission(i) for i in range(1, 11)))

check_processing(); check_drivers(); asyncio.run(missions())

async def slow_scan():
    class Slow(s.MockPayload):
        async def scan(self): await asyncio.sleep(20); return None, 0
    d = s.MockDrone(); await d.connect(); c = s.Controller(d, Slow(1)); run = asyncio.create_task(c.run())
    await c.command("start", {"waypoints": [{"n": 30, "e": 0}]}); await asyncio.sleep(2)
    c.state, c.payload.drop = "PAUSED", 2.0
    scan = asyncio.create_task(c.command("scan", {})); await asyncio.sleep(.3)
    await asyncio.wait_for(c.command("land", {}), 5); print("PASS LAND works during a scan"); scan.cancel(); run.cancel()
asyncio.run(slow_scan())

async def winch_stop_and_way_home():
    d = s.MockDrone(); await d.connect(); p = s.MockPayload(1); c = s.Controller(d, p); run = asyncio.create_task(c.run())
    await c.command("start", {"waypoints": [{"n": 40, "e": 0}]}); p.world = {"objects": [], "boxes": []}
    async def beat():
        while True:
            c.last_seen = time.monotonic(); await asyncio.sleep(0.5)
    hb = asyncio.create_task(beat())
    await asyncio.sleep(3); await c.command("pause", {}); await c.command("deploy_pod", {}); await asyncio.sleep(2)
    await c.command("stop_pod", {}); at = p.drop; await asyncio.sleep(1); assert 0 < p.drop == at; print("PASS winch stops")
    await c.command("retract_pod", {}); await asyncio.sleep(3); assert p.drop == 0; print("PASS winch retracts")
    await c.command("resume", {}); await asyncio.sleep(5)
    wall = d.n / 2; p.world["boxes"] = [(wall, 0, 2, 17)]   # a building appears on the way back
    await c.command("rth", {}); top = 0; t0 = time.monotonic()
    while d.armed and time.monotonic() - t0 < 60:
        c.last_seen = time.monotonic(); await asyncio.sleep(0.1)
        if abs(d.n - wall) < 2: top = min(top or 99, d.alt)
    assert top > 17 and not d.armed and math.hypot(d.n, d.e) < 1.5; print(f"PASS returns over a 17 m building at {top:.0f} m")
    run.cancel()
asyncio.run(winch_stop_and_way_home())

def check_px4_file():
    """Runs every PX4 command against a fake MAVSDK, to catch coding mistakes (not a PX4 test)."""
    calls = []
    class Stream:
        def __init__(self, value): self.value = value
        async def __call__(self):
            yield self.value
    class Part:
        def __init__(self, **streams): self.__dict__.update(streams)
        def __getattr__(self, name):
            async def call(*a): calls.append(name)
            return call
    ns = types.SimpleNamespace
    class System:
        def __init__(self):
            self.action, self.winch = Part(), Part()
            self.core = Part(connection_state=Stream(ns(is_connected=True)))
            self.telemetry = Part(
                home=Stream(ns(latitude_deg=11.0, longitude_deg=75.0, absolute_altitude_m=10)),
                position=Stream(ns(latitude_deg=11.0, longitude_deg=75.0, relative_altitude_m=0)),
                battery=Stream(ns(remaining_percent=80.0)), armed=Stream(False),
                flight_mode=Stream(ns(name="HOLD")),
                health=Stream(ns(is_global_position_ok=True, is_home_position_ok=True, is_armable=True)),
                attitude_euler=Stream(ns(roll_deg=1, pitch_deg=2, yaw_deg=90)))
        async def connect(self, system_address): pass
    sys.modules["mavsdk"] = ns(System=System)
    async def go():
        d = s.MavsdkDrone("x"); await d.connect(); await asyncio.sleep(0.1)
        assert d.connected and d.healthy and d.batt == 80 and d.yaw == 90

        async def arm():
            calls.append("arm")
            d.armed = True              # what the armed telemetry would report
        d.sys.action.arm = arm
        await d.arm(); await d.disarm(); await d.takeoff(12); await d.goto(5, 5, 12); await d.hold(); await d.rth(); await d.land()
        p = s.HardwarePayload(winch=True); p.drone = d
        await p.deploy(0.3); assert abs(p.drop - 0.3) < 0.01; await p.retract(); assert p.drop == 0
        for need in ("arm", "takeoff", "goto_location", "return_to_launch", "land", "relative_length_control"):
            assert need in calls, need
    asyncio.run(go()); print("PASS PX4 and winch code runs (fake library)")
check_px4_file()
saved = cfg.WINCH_TIMEOUT_S, cfg.MOTOR_IDLE_S
cfg.WINCH_TIMEOUT_S, cfg.MOTOR_IDLE_S = 1, 2

class StuckWinch(s.MockPayload):
    async def retract(self):
        await asyncio.sleep(3600)

async def new(payload=None):
    d = s.MockDrone(); await d.connect()
    c = s.Controller(d, payload or s.MockPayload())
    return d, c, asyncio.create_task(c.run())

async def fly(c):
    c.payload.new_site = lambda route: None      # empty site, so no inspection interrupts these checks
    await c.command("start", {"waypoints": [{"n": 30, "e": 30}]}); await asyncio.sleep(3.5)

async def refused(c, cmd):
    try: await c.command(cmd, {})
    except s.CommandError: return True
    return False

async def safety():
    d, c, t = await new(StuckWinch()); await fly(c)
    d.batt = 14; await asyncio.sleep(2.5)
    assert c.state in ("LANDING", "IDLE") and d.alt < 12; print("PASS stuck winch still lands"); t.cancel()
    d, c, t = await new(); await fly(c)
    d.mode = "POSCTL"
    assert await refused(c, "rth") and await refused(c, "land"); await asyncio.sleep(.5)
    assert await refused(c, "rth") and d.mode == "POSCTL"; print("PASS pilot keeps control"); t.cancel()
    d, c, t = await new()
    await c.command("motors_on", {}); assert d.armed and d.alt == 0 and await refused(c, "rth")
    await c.command("motors_off", {}); assert not d.armed
    await c.command("motors_on", {}); await asyncio.sleep(2.6); assert not d.armed
    await c.command("motors_on", {}); await fly(c); assert c.state == "SEARCH"
    assert await refused(c, "motors_off") and d.armed; print("PASS motors on/off, never off in air")
    d.tilt = 50; await asyncio.sleep(.5); assert c.state == "PAUSED"; print("PASS tilt stops search"); t.cancel()
    d, c, t = await new(); d.mode = "POSCTL"; await fly(c)
    assert c.state == "SEARCH"; print("PASS takeoff works if RC was left in manual mode"); t.cancel()

asyncio.run(safety())
cfg.WINCH_TIMEOUT_S, cfg.MOTOR_IDLE_S = saved

class Flaky(s.MockDrone):
    """Rejects the next call of one command, like a real autopilot can."""
    fail = None
    async def goto(self, *a):
        if self.fail == "goto": self.fail = None; raise RuntimeError("rejected goto")
        await super().goto(*a)
    async def rth(self):
        if self.fail == "rth": self.fail = None; raise RuntimeError("rejected rth")
        await super().rth()

async def one(name, fail):
    d = Flaky(); await d.connect(); c = s.Controller(d, s.MockPayload(1)); t = asyncio.create_task(c.run())
    await c.command("start", {"waypoints": [{"n": 15, "e": 0}]}); c.payload.world = {"objects": [], "boxes": []}
    async def beat():
        while True: c.last_seen = time.monotonic(); await asyncio.sleep(0.5)
    b = asyncio.create_task(beat()); await asyncio.sleep(4)
    d.fail = fail
    try: await c.command("rth", {})
    except Exception: pass
    for _ in range(80):
        if not d.armed: break
        await asyncio.sleep(0.5)
    print(name, "PASS" if not d.armed else f"FAIL stuck in {c.state}/{c.phase} at {d.alt:.0f} m")
    t.cancel(); b.cancel()

async def retry(): await asyncio.gather(one("rejected land-at-home command:", "rth"), one("rejected climb command:", "goto"))
asyncio.run(retry())

async def pod():
    d, c, t = await new(); d.alt = 12.0
    put = lambda kind, temp, rpm: c.payload.world.update(objects=[{"kind": kind, "n": 0.0, "e": 0.0, "temp": temp, "rpm": rpm}])
    put("debris", 36.0, 0); assert not c.person_below()
    c.payload.world["objects"] = []; assert not c.person_below()
    put("person", 33.0, 15); assert c.person_below(); print("PASS pod only goes down over a person"); t.cancel()

asyncio.run(pod())

async def buttons():
    d, c, t = await new(); await fly(c)
    await c.command("speed", {}); assert d.speed == 2 * s.cfg.SIM_SPEED
    await c.command("net_loss", {}); assert c.net_lost_at
    await c.command("net_loss", {}); assert c.net_lost_at is None
    assert await refused(c, "reset")
    c.payload.drop, c.state = 5.0, "PAUSED"
    await c.command("resume", {}); await asyncio.sleep(2.5); assert c.payload.drop == 0
    await c.command("resume", {}); assert c.state != "PAUSED"
    print("PASS practice buttons and resume with pod down"); t.cancel()
    d, c, t = await new(); c.detections = [{}]; await c.command("reset", {}); assert not c.detections and c.state == "IDLE"
    print("PASS reset clears the flight"); t.cancel()

asyncio.run(buttons())

async def losses():
    cfg = s.cfg
    d, c, t = await new(); await fly(c)
    await c.command("net_loss", {}); c.net_lost_at -= cfg.LINK_BUFFER_S; await asyncio.sleep(.5)
    assert c.link_stage == "buffer" and c.state == "SEARCH"
    high = c.cruise; c.net_lost_at -= cfg.LINK_CLIMB_S - cfg.LINK_BUFFER_S; await asyncio.sleep(.5)
    assert c.link_stage == "climb" and c.cruise > high
    c.net_lost_at -= cfg.LINK_TIMEOUT_S; await asyncio.sleep(.5); assert c.state == "RTH"
    await c.command("restore", {}); assert c.state == "TAKEOFF" and c.link_stage is None and c.alert() is None
    print("PASS net loss: hold, climb, return, restore")
    await asyncio.sleep(2); await c.command("triple_loss", {}); assert c.state == "PATH_RTH" and not d.gps_ok
    assert await refused(c, "rth")
    for _ in range(100):
        await asyncio.sleep(.2); c.last_seen = time.monotonic()
        if c.state == "IDLE": break
    assert not d.armed and math.hypot(d.n, d.e) < 2 and d.gps_ok, (d.n, d.e, d.alt, d.mode, d.target, c.state, [x["text"] for x in c.events[-6:]])
    print("PASS triple loss retraces the path and lands at launch"); t.cancel()
    d, c, t = await new(); await fly(c); d.gps_ok = False; await asyncio.sleep(.5); assert c.state == "LANDING"
    print("PASS real GPS loss lands"); t.cancel()
    assert s.triage(35, 25, 40)[0] == "P1" and s.triage(0, 0, 40)[0] == "P2" and s.triage(20, 0, 0)[0] == "P3"
    print("PASS rescue priority")

asyncio.run(losses())

async def fused():
    d, c, t = await new(); d.alt = 12.0
    c.payload.world["objects"] = [{"kind": "person", "n": 0.0, "e": 0.0, "temp": 33.0, "rpm": 15}]
    d.armed, c.state, c.payload.drop = True, "PAUSED", 10.0
    c.target, c.rgb_seen = {"temp": None, "heat": 0.0}, [(0.0, 0.0)]
    await c.command("scan", {}); x = c.detections[0]
    assert x["thermal"] and x["rgb"] and x["radar"] and x["temp_c"] > 30 and x["priority"] == "P1"
    print("PASS fusion adds thermal to a camera-first sighting"); t.cancel()

asyncio.run(fused())

async def breadcrumbs():
    d, c, t = await new(); c.payload.new_site = lambda route: None
    await c.command("start", {"waypoints": [{"n": 15, "e": 0}, {"n": 15, "e": 15}, {"n": 0, "e": 15}, {"n": 3, "e": 3}, {"n": 25, "e": 25}]})
    for _ in range(300):                      # fly the loop, then head out again
        await asyncio.sleep(.05); c.last_seen = time.monotonic()
        if c.wp == 4 and d.n > 8: break
    await c.command("triple_loss", {}); path = list(c.trail); flown = []
    for _ in range(600):
        await asyncio.sleep(.05); c.last_seen = time.monotonic(); flown.append((d.n, d.e, d.alt))
        if c.state == "IDLE": break
    off = max(min(s.off_line(p, a, b) for a, b in zip(path, path[1:])) for p in flown)
    missed = max(min(s.off_line(q, a, b) for a, b in zip(flown, flown[1:])) for q in path)
    assert c.state == "IDLE" and off < 0.6 and missed < 0.8, (c.state, off, missed)
    print(f"PASS return follows every breadcrumb (furthest off path {off:.2f} m, furthest missed crumb {missed:.2f} m)"); t.cancel()

asyncio.run(breadcrumbs())

async def judge_fixes():
    d, c, t = await new(); d.alt = 12.0
    d.armed, c.state, c.payload.drop, c.target = True, "PAUSED", 10.0, {"temp": 33.0, "heat": 0.8}
    real = c.payload.scan
    async def shaken():
        d.n += 1.0
        return 15, 1.0
    c.payload.scan = shaken
    assert await refused(c, "scan") and not c.detections
    print("PASS scan taken while moving is thrown away"); t.cancel()

    class Param:
        value = 0
        async def get_param_int(self, name): return self.value
    px4 = object.__new__(s.MavsdkDrone); px4.sys = types.SimpleNamespace(param=Param())
    assert "OFF" in await px4.radio_warning()
    Param.value = 2; assert await px4.radio_warning() is None
    print("PASS warns when PX4 radio-loss failsafe is off")

asyncio.run(judge_fixes())

async def review_fixes():
    import tempfile, pathlib
    d, c, t = await new(); c.records = pathlib.Path(tempfile.mkdtemp()) / "records"
    d.armed, d.alt, c.state, c.payload.drop = True, 12.0, "PAUSED", 10.0
    c.target, c.rgb_seen = {"n": 0.0, "e": 0.0, "temp": None, "heat": 0.0}, [(0.0, 0.0)]
    c.payload.world = {"objects": [], "boxes": []}
    await c.command("scan", {}); assert c.detections[0]["priority"] == "P3"
    assert "P3" in (c.records / "findings.csv").read_text()
    print("PASS camera-only sighting is kept and saved to disk")
    c.payload.drop, c.target = 0.0, {"n": 3.0, "e": 3.0, "temp": None, "heat": 0.0}
    await c.command("resume", {}); assert len(c.pending) == 1
    c.state, c.target = "PAUSED", c.pending.pop()
    await c.command("resume", {}); assert c.unchecked and not c.pending
    assert "NOT CHECKED" in (c.records / "mission_log.txt").read_text()
    print("PASS interrupted sighting is retried once, then reported"); t.cancel()
    d, c, t = await new(); d.n, d.alt, d.batt = 100.0, 12.0, 39.0
    c.batt_mark = (time.monotonic() - 100, 89.0); assert c.return_level() > s.cfg.RTH_BATT
    d.n, d.alt, d.batt = 1.0, 2.0, 80.0; assert c.return_level() == s.cfg.RTH_BATT
    print("PASS far from home returns with more battery"); t.cancel()

asyncio.run(review_fixes())


async def second_look():
    """Warm spot with no body shape: radar decides, and must agree twice."""
    for label, reads, extra, want, down in (("steady breathing", [(15, 1.0), (16, 1.0), (15, 1.0)], "uneven", 1, True),
                                           ("breathing not repeated", [(15, 1.0), (None, 0)], "uneven", 0, True),
                                           ("fire beside it", [], "fire", 0, False),
                                           ("flat warm slab", [], "flat", 0, False)):
        d, c, t = await new()
        p = c.payload
        await c.command("start", {"waypoints": [{"n": 9, "e": 7}]}, auto=True)
        c.task and c.task.cancel()
        p.world = {"objects": [{"kind": "debris", "n": 0, "e": 0, "temp": 34, "rpm": 0}], "boxes": []}
        if extra != "flat":
            p.world["objects"].append({"kind": "debris", "n": 0, "e": 0.8, "temp": 29, "rpm": 0})
        if extra == "fire":
            p.world["objects"].append({"kind": "fire", "n": 0, "e": 2, "temp": 150, "rpm": 0})
        queue, lowered = list(reads), []

        async def scan():
            return queue.pop(0)
        p.scan = scan

        async def deploy(m):
            lowered.append(m)
            p.drop = m
        p.deploy = deploy

        async def retract():
            p.drop = 0.0
        p.retract = retract
        d.n, d.e, d.alt, d.tilt, c.state = 0.0, 0.0, 12.0, 0.0, "PAUSED"
        c.target = {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
        c.person_below = lambda: False
        await asyncio.wait_for(c.investigate(0.0, 0.0), 10)
        assert (len(c.detections), len(c.unchecked), bool(lowered)) == (want, 1 - want, down), label
        print(f"PASS second look, {label}")
        t.cancel()


asyncio.run(second_look())


async def devil_fixes():
    """Warm day, crew list, real-drone advice, second spot."""
    for ground, rough in ((32, 0.6), (32, 1.0), (34, 2.0)):
        d, c, t = await new(); d.alt = 12.0
        c.payload.thermal = lambda: [[random.gauss(ground, rough) for _ in range(80)] for _ in range(64)]
        assert sum(c.warm_below() for _ in range(30)) == 0, (ground, rough)
        t.cancel()
    print("PASS warm empty ground does not lower the pod")
    for label, third, priority in (("heard again", (16, 1.0), "P2"), ("not heard again", (None, 0), "P3")):
        d, c, t = await new(); p = c.payload
        queue = [(15, 1.0), (15, 1.0), third]

        async def scan():
            return queue.pop(0)

        async def deploy(m):
            p.drop = m

        async def retract():
            p.drop = 0.0
        p.scan, p.deploy, p.retract, p.thermal = scan, deploy, retract, lambda: None
        await c.command("start", {"waypoints": [{"n": 9, "e": 7}]}, auto=True)
        p.world = {"objects": [], "boxes": []}
        d.n, d.e, d.alt, d.tilt, c.state = 0.0, 0.0, 12.0, 0.0, "PAUSED"
        c.target = {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
        c.person_below, c.warm_below = lambda: False, lambda: True
        await asyncio.wait_for(c.investigate(0.0, 0.0), 30)
        assert c.detections[0]["priority"] == priority and "UNCONFIRMED" in c.detections[0]["verdict"], c.detections
        print(f"PASS radar only, second spot, {label}"); t.cancel()
    d, c, t = await new(); d.alt = 12.0
    c.state, c.target = "PAUSED", {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
    c.person_below, c.warm_below = lambda: False, lambda: True
    await asyncio.wait_for(c.advise(c.target), 5)
    assert c.target["radar_only"] and "Deploy Pod" in c.events[-1]["text"]
    c.payload.drop = 5.0

    async def silent():
        return None, 0
    c.payload.scan = silent
    await c.command("scan", {})
    assert c.snapshot()["unchecked"][0]["why"].startswith("radar heard no") and len(c.unchecked) == 1
    print("PASS real-drone advice, and a silent scan joins the crew list"); t.cancel()


asyncio.run(devil_fixes())


async def two_people():
    """Two people close together: one pod drop, both listed; a new site on every preview."""
    for label, second, rpm2 in (("different distances", 1.1, 14), ("same distance, different rates", 0.1, 22)):
        d, c, t = await new(s.MockPayload(3)); p = c.payload
        await c.command("start", {"waypoints": [{"n": 9, "e": 7}]}, auto=True)
        p.world = {"objects": [{"kind": "person", "n": 0, "e": 0, "temp": 34, "rpm": 14},
                               {"kind": "person", "n": 0, "e": second, "temp": 33, "rpm": rpm2 if second < 1 else 14}],
                   "boxes": []}
        d.n, d.e, d.alt, d.tilt, c.state, p.drop = 0.0, 0.0, 12.0, 0.0, "PAUSED", 10.5
        c.target = {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
        c.pending = [{"n": 0.0, "e": second, "temp": 33, "heat": 1.0}]
        c.seen = [(0.0, 0.0), (0.0, second)]
        reply = await c.command("scan", {}, auto=True)
        assert len(c.detections) == 2 and not c.pending and "2 people" in reply, (reply, c.detections)
        assert len(c.snapshot()["breathing"]) == 2
        c.target = {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
        c.last_seen = time.monotonic()           # no page is polling here, keep the link alive
        assert "already counted" in await c.command("scan", {}, auto=True) and len(c.detections) == 2
        print(f"PASS two people, {label}: one scan, both listed once"); t.cancel()
    p = s.MockPayload(5)
    p.preview([(9, 7), (20, 10)]); first = p.world
    p.new_site([(9, 7), (20, 10)]); assert p.world is first
    p.reset(); p.preview([(9, 7), (20, 10)]); assert p.world != first
    print("PASS reset gives a new site, and take-off keeps the one shown")


asyncio.run(two_people())


async def round_checks():
    """Pod moved, new flight, fire beside: none of these may count or lower."""
    def pod_up(c):
        c.payload.drop = 0.0
    for label, act in (("pod moved during the scan", pod_up), ("new flight during the scan", lambda c: setattr(c, "flight", c.flight + 1))):
        d, c, t = await new(); t.cancel()
        d.armed, d.alt, c.state, c.payload.drop = True, 12.0, "PAUSED", 10.5

        async def scan():
            act(c)
            return 15, 1.0
        c.payload.scan = scan
        assert await refused(c, "scan") and not c.detections
        print(f"PASS {label}: result thrown away")
    d, c, t = await new(); t.cancel(); d.armed, d.alt, c.state = True, 12.0, "PAUSED"
    c.payload.world = {"objects": [{"kind": "fire", "n": 0, "e": 1.5, "temp": 150, "rpm": 0}], "boxes": []}
    assert await refused(c, "deploy_pod")
    c.not_checked({"n": 1, "e": 1}); c.not_checked({"n": 2, "e": 2}, "URGENT: body shape seen next to fire")
    assert c.snapshot()["unchecked"][0]["why"].startswith("URGENT")
    print("PASS pod stays up beside fire, urgent places listed first")


asyncio.run(round_checks())


async def fire_checks():
    """A fire out of the picture is still remembered; a person near fire is heard from the far side."""
    fire = {"kind": "fire", "n": 0, "e": 3.2, "temp": 150, "rpm": 0}
    d, c, t = await new(); t.cancel(); d.armed, d.alt, c.state = True, 12.0, "PAUSED"
    c.payload.world = {"objects": [{"kind": "person", "n": 0, "e": 0, "temp": 34, "rpm": 15}, fire], "boxes": []}
    c.ignored = [(0.0, 3.2, "fire")]
    assert c.fire_near() and await refused(c, "deploy_pod")
    c.target = {"n": 0.0, "e": 0.0, "temp": 34, "heat": 1.0}
    await asyncio.wait_for(c.investigate(0.0, 0.0), 30)
    assert len(c.detections) == 1 and not c.unchecked, (c.detections, c.unchecked)
    assert (c.detections[0]["n"], c.detections[0]["e"]) == (0.0, 0.0) and d.e < -0.9, (d.e, c.detections)
    print("PASS person near fire is heard from the far side, pod never close to it")


asyncio.run(fire_checks())


async def fake_px4_flights():
    """The real PX4 driver against the built-in stand-in: a full mission and three failures."""
    route = [{"n": 9, "e": 7}, {"n": 20, "e": 10}, {"n": 14, "e": 24}]
    for fault in (None, "rc", "gps", "battery"):
        d = s.MavsdkDrone("fake")
        d.sys.fault = fault
        await d.connect()
        c = s.Controller(d, s.MockPayload(4))
        run = asyncio.create_task(c.run())
        await asyncio.sleep(0.5)
        route_n_e = [(p["n"], p["e"]) for p in route]
        c.payload.preview(route_n_e)              # then replace the random site with a fixed one
        c.payload.world = {"objects": [{"kind": "person", "n": n, "e": e, "temp": 34, "rpm": 16}
                                       for n, e in ((9.5, 7.5), (17.0, 17.0))], "boxes": []}
        await c.command("start", {"waypoints": route})
        await asyncio.sleep(0.6)
        assert d.armed and c.state != "IDLE", c.state     # late "armed" telemetry must not read as landed
        for _ in range(900):
            c.last_seen = time.monotonic()
            await asyncio.sleep(0.2)
            if not d.armed and c.state == "IDLE" or fault == "rc" and c.state == "PILOT":
                break
        text = " | ".join(e["text"] for e in c.events)
        assert "Control error" not in text, text
        if fault == "rc":
            assert c.state == "PILOT" and await refused(c, "rth"), (c.state, text)
        else:
            assert not d.armed and c.state == "IDLE", (fault, c.state, d.alt, text)
        if fault == "gps":
            assert "GPS lost: landing here" in text, text
        if fault == "battery":
            assert "Battery 14%: landing now" in text, text
        if fault is None:
            people = [o for o in c.payload.world["objects"] if o["kind"] == "person"]
            assert len(c.detections) == 2 and all(min(math.hypot(x["n"] - o["n"], x["e"] - o["e"]) for o in people) < 1.6
                                                  for x in c.detections), (c.detections, people, text)
            assert math.hypot(d.n, d.e) < 1
        print(f"PASS PX4 stand-in, {fault or 'full mission'}")
        run.cancel()


asyncio.run(fake_px4_flights())


def random_sites():
    """Sites must differ: number of people, grouping, fires, rubble, buildings, body direction."""
    route = [(9, 7), (20, 10), (21, 18), (14, 26), (6, 22), (5, 13)]
    seen = {"people": set(), "fire": set(), "debris": set(), "boxes": set(), "close": set()}
    for seed in range(200):
        w = s.make_world(route, seed)
        people = [o for o in w["objects"] if o["kind"] == "person"]
        gaps = [math.hypot(a["n"] - b["n"], a["e"] - b["e"]) for i, a in enumerate(people) for b in people[i + 1:]]
        assert 1 <= len(people) <= 7 and all(g >= 0.9 - 1e-9 for g in gaps), (seed, gaps)
        seen["people"].add(len(people))
        seen["close"].add(sum(g < 1.6 for g in gaps))
        for kind in ("fire", "debris"):
            seen[kind].add(sum(o["kind"] == kind for o in w["objects"]))
        seen["boxes"].add(len(w["boxes"]))
    assert seen["people"] == set(range(1, 8)) and {0, 1, 2} <= seen["fire"] and 0 in seen["close"] and len(seen["close"]) > 2
    assert len(seen["debris"]) == 4 and len(seen["boxes"]) == 4
    s.make_world([(1, 1)], 3)                          # a tiny route must not hang
    for turn in (0, 45, 90, 200):
        lying = {"kind": "person", "n": 1.0, "e": -1.5, "temp": 34, "rpm": 15, "heading": turn}
        img = s.sim_thermal({"objects": [lying], "boxes": []}, 0, 0, 12, random.Random(turn))
        (hot,) = s.find_hotspots(img)
        n, e = s.locate(hot, img, 0, 0, 12, 0)
        assert math.hypot(n - 1, e + 1.5) < 0.4 and hot[3] == "body", (turn, hot, n, e)
    print("PASS random sites vary, and a body is found whichever way it lies")


random_sites()
