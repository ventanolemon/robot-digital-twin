"""Pi-local control panel. Without --device this is an inert archive preview."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import signal
import threading
import time

from .host.control import Controller, load_profile, open_port
from .host.profile import MODES
from .vision import Camera

ROOT = Path(__file__).resolve().parent
EXAMPLE = ROOT / "host" / "robot.example.json"


class Archive:
    def snapshot(self):
        return dict(mode="", phase="archive", state="№50", ready=[], active=False, events=[],
                    error="", reasons=dict.fromkeys(MODES, "Просмотр архива. Подключения к Uno нет."),
                    mv=[162, 1764, 2418], target_mv=[165, None, 2415], us=[None]*3,
                    mm=0, left=0, right=0, age_ms=None, spread8=None)


def handler(ctrl, cam, profile, port):
    token = secrets.token_hex(24)
    html = (ROOT / "panel.html").read_text(encoding="utf8").replace("__TOKEN__", token).encode()
    origins = {f"http://127.0.0.1:{port}", f"http://localhost:{port}"}
    preview = isinstance(ctrl, Archive)

    class Local(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, value, status=200, mime="application/json"):
            if not isinstance(value, bytes):
                value = json.dumps(value, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(value)))
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            try:
                self.wfile.write(value)
            except (ConnectionError, TimeoutError):
                pass

        def do_GET(self):
            if "http://" + self.headers.get("Host", "") not in origins:
                return self.send({}, 403)
            route = self.path.split("?")[0]
            if route == "/":
                return self.send(html, mime="text/html; charset=utf-8")
            if route == "/status":
                data = ctrl.snapshot()
                return self.send(dict(data, preview=preview, profile=profile, cam_error=cam.error,
                                      frame=cam.jpeg is not None and (cam.source != "near" or data.get("camera") is not None)))
            if route == "/camera":
                img = cam.jpeg
                if img:
                    return self.send(img, mime="image/jpeg")
            self.send({}, 404)

        def do_POST(self):
            if (preview or self.headers.get("Origin") not in origins or
                    "http://" + self.headers.get("Host", "") not in origins or
                    self.headers.get("X-Demo-Token") != token):
                return self.send(dict(error="Недоступно. Обновите страницу."), 403)
            if self.path == "/stop":
                ctrl.stop()
            elif (self.path.startswith("/once/") and self.path[6:] in MODES
                  and self.headers.get("X-Confirmed") == "yes"):
                try:
                    ctrl.run(self.path[6:], confirm=True)
                except (ValueError, RuntimeError) as exc:
                    return self.send(dict(error=str(exc)), 409)
            else:
                return self.send(dict(error="Нет подтверждения или неизвестный режим"), 400)
            self.send(dict(accepted=True))

    return Local


def record(ctrl, file, end):
    last = None
    while not end.wait(.1):
        row = ctrl.snapshot()
        if row.get("scan_ms") == last and not row.get("error"):
            continue
        last = row.get("scan_ms")
        row.pop("reasons", None)
        row.pop("events", None)
        file.write(json.dumps(row, ensure_ascii=False) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default=8818, type=int)
    p.add_argument("--device", help="USB Uno, например /dev/ttyACM0")
    p.add_argument("--power-off", action="store_true", help="При открытии USB рука на опоре, питание приводов снято")
    p.add_argument("--camera", default="near", help="near, off или номер обзорной USB-камеры")
    p.add_argument("--profile", type=Path, default=EXAMPLE)
    args = p.parse_args()
    if args.device and not args.power_off:
        p.error("USB сбрасывает Uno. Обеспечьте опору, отключите приводы и укажите --power-off")
    if args.camera not in ("off", "near") and not args.camera.isdecimal():
        p.error("Неверный источник видео")
    profile = load_profile(args.profile)
    cam = Camera(args.camera if args.device else "off")
    ctrl = Archive()
    end = threading.Event()
    log = thread = None
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    try:
        if args.device:
            path = Path(time.strftime("demo18-%Y%m%d-%H%M%S.jsonl"))
            log = path.open("x", encoding="utf8", buffering=1)
            log.write(json.dumps(dict(profile=profile, camera=args.camera), ensure_ascii=False) + "\n")
            print("Журнал", path)
            ctrl = Controller(open_port(args.device), profile, cam)
            ctrl.start()
            cam.start()
            thread = threading.Thread(target=record, args=(ctrl, log, end), daemon=True)
            thread.start()
        print(f"http://127.0.0.1:{args.port}/", "СТЕНД" if args.device else "АРХИВ №50", flush=True)
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler(ctrl, cam, profile, args.port)) as server:
            server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        end.set()
        try:
            if not isinstance(ctrl, Archive):
                ctrl.close()
        finally:
            if thread:
                thread.join(1)
                if not thread.is_alive():
                    log.write(json.dumps(ctrl.snapshot(), ensure_ascii=False) + "\n")
            if log:
                log.close()
            cam.close()


if __name__ == "__main__":
    main()
