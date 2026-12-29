"""Web server and start-up."""
import argparse, asyncio, importlib.util, json, os, secrets, ssl, threading, time, webbrowser
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse
from . import config as cfg
from .errors import CommandError
from .drone_mock import MockDrone
from .drone_px4 import MavsdkDrone
from .payload import HardwarePayload, MockPayload
from .controller import Controller

HERE = Path(__file__).resolve().parent.parent / "web"


def find_dashboard():
    if (HERE / "dashboard.html").exists():
        return HERE / "dashboard.html"
    pages = list(HERE.glob("*.html"))
    if len(pages) != 1:
        raise SystemExit(f"Put your dashboard in {HERE} and name it dashboard.html")
    return pages[0]


def make_handler(ctl, loop, token):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def authorised(self):
            return secrets.compare_digest(self.headers.get("X-Token", "").encode(), token.encode())

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/":
                html = find_dashboard().read_text(encoding="utf-8")
                head, sep, tail = html.rpartition("</body>")
                page = head + '<script src="/link.js"></script>\n' + sep + tail
                self.reply(200, page.encode(), "text/html; charset=utf-8")
            elif path == "/link.js":
                self.reply(200, (HERE / "link.js").read_bytes(), "text/javascript")
            elif path == "/api/state":
                if not self.authorised():
                    return self.reply(401, {"ok": False, "message": "Bad token"})
                async def read():
                    ctl.last_seen = time.monotonic()
                    return ctl.snapshot()
                self.reply(200, asyncio.run_coroutine_threadsafe(read(), loop).result(5))
            else:
                self.reply(404, {"ok": False, "message": "Not found"})

        def do_POST(self):
            if self.path != "/api/command":
                return self.reply(404, {"ok": False, "message": "Not found"})
            if not self.authorised():
                return self.reply(401, {"ok": False, "message": "Bad token"})
            try:
                size = int(self.headers.get("Content-Length", 0))
                if not 0 < size <= 20000:
                    raise CommandError("Bad request size")
                req = json.loads(self.rfile.read(size))
                fut = asyncio.run_coroutine_threadsafe(
                    ctl.command(str(req["cmd"]), req.get("args") or {}), loop)
                self.reply(200, {"ok": True, "message": fut.result(45)})
            except Exception as ex:
                self.reply(400, {"ok": False, "message": str(ex) or type(ex).__name__})

    return Handler


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", default="mock", help="mock, fake (built-in PX4 stand-in), or a PX4 address")
    ap.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to allow other devices")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--token", default=None)
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--realistic", action="store_true", help="practice drone at 5 m/s and real winch speed")
    ap.add_argument("--cert", help="TLS certificate file: serve https instead of http")
    ap.add_argument("--key", help="private key for --cert")
    ap.add_argument("--sim-sensors", action="store_true",
                    help="PX4 SIMULATOR ONLY: practice people and sensors with a PX4 drone")
    ap.add_argument("--fault", choices=["rc", "gps", "battery"],
                    help="with --drone fake: cause this failure 8 s after take-off")
    ap.add_argument("--winch", action="store_true", help="MAVLink winch fitted")
    ap.add_argument("--radar", help="X4M200 serial port, e.g. /dev/ttyACM1")
    ap.add_argument("--thermal", help="thermal camera index or pipeline")
    ap.add_argument("--rgb", help="visible camera index or pipeline")
    ap.add_argument("--lidar", type=int, help="UDP port for Mid-360 points, usually 56301")
    ap.add_argument("--model", help="YOLO ONNX file for person recognition on the RGB camera")
    ap.add_argument("--seed", type=int, help="repeat the same simulated site")
    a = ap.parse_args()
    if not (HERE / "link.js").exists():
        raise SystemExit(f"link.js is missing from {HERE} (check it was not saved as 'link (1).js')")
    print("Dashboard file:", find_dashboard().name)
    token = a.token or secrets.token_urlsafe(12)
    mock = a.drone == "mock"
    if a.realistic:
        cfg.SIM_SPEED, cfg.SIM_WINCH_RATE = 5.0, cfg.WINCH_RATE
    drone = MockDrone() if mock else MavsdkDrone(a.drone)
    if a.fault:
        drone.sys.fault = a.fault
    await drone.connect()
    if a.model and not Path(a.model).is_file():
        raise SystemExit(f"Model file not found: {a.model}")
    if (a.rgb is not None or a.model) and not importlib.util.find_spec("cv2"):
        raise SystemExit("The camera needs OpenCV: pip install opencv-python numpy")
    fake = a.drone == "fake"
    a.sim_sensors = a.sim_sensors or fake             # the stand-in never has real parts
    if a.fault and not fake:
        raise SystemExit("--fault works only with --drone fake")
    if a.sim_sensors and (a.winch or a.radar or a.thermal or a.lidar):
        raise SystemExit("--sim-sensors cannot be mixed with real parts")
    if a.sim_sensors and not mock:
        print("WARNING: every person and sensor reading is INVENTED. Use only with the PX4 simulator.")
    ctl = Controller(drone, MockPayload(a.seed, a.rgb, a.model) if mock or a.sim_sensors else
                     HardwarePayload(a.winch, a.radar, a.thermal, a.rgb, a.lidar, a.model),
                     records=HERE.parent / "records")
    ThreadingHTTPServer.allow_reuse_address = os.name != "nt"
    try:
        server = ThreadingHTTPServer((a.host, a.port), make_handler(ctl, asyncio.get_running_loop(), token))
    except OSError:
        raise SystemExit(f"Port {a.port} is busy: close the old server window, or add --port 8001")
    scheme = "http"
    if a.cert:
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(a.cert, a.key)
        server.socket = tls.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
        scheme = "https"
    elif a.host not in ("127.0.0.1", "localhost"):
        print("WARNING: other devices can read this connection. Use --cert and --key.")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Open: {scheme}://127.0.0.1:{a.port}/?token={token}", flush=True)
    if not a.no_browser:    # opens the right link, so nobody has to copy it or double-click the HTML
        webbrowser.open(f"{scheme}://127.0.0.1:{a.port}/?token={token}")
    await ctl.run()
