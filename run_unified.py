"""Один локальный стенд. Выбранный профиль владеет отдельным интерпретатором."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from multiprocessing import get_context
from pathlib import Path
import threading
from urllib.parse import urlsplit
import webbrowser

ROOT = Path(__file__).resolve().parent
PROFILES = ('robot', 'lab')


def start_worker(mode, channel, port):
    # У обоих профилей одна модель. При смене профиля освобождаем контексты MuJoCo и Pi.
    import run_viewer as viewer
    from twin.diagnostic_views import DualView
    sim = viewer.Sim(flex=True) if mode == 'lab' else viewer.Sim()
    single = ThreadPoolExecutor(max_workers=1)
    view = DualView()

    class Console(viewer.Handler):
        def handle(self):
            try:
                super().handle()
            except ConnectionError:
                # Смена профиля закрывает запросы старого окна, в том числе поток кадров.
                pass

        def do_GET(self):
            if urlsplit(self.path).path == '/diagnostics':
                try:
                    data = single.submit(view.capture, sim).result(timeout=12)
                    self._send(200, data, 'application/json')
                except Exception as exc:
                    self._send(503, json.dumps({'error':str(exc)}).encode(), 'application/json')
            else:
                super().do_GET()

    Console.sim = sim
    index = (ROOT / 'viewer/index.html').read_bytes()
    hidden = b'#b-13,#b-classic,#b-sonar13' if mode == 'lab' else b'#b-lab,#b-film,#b-sonars'
    style = (b'<style>#server-title,#b-stop,' + hidden + b'{display:none!important}'
             b'#b-sonars,#b-sonar13{grid-column:1/-1}</style>')
    Console.index = index.replace(b'</head>', style + b'</head>')
    Console.three = (ROOT / 'viewer/vendor/three.module.js').read_bytes()
    # Расстановки хранятся в localStorage. Возвращаемся на тот же порт при смене вкладок.
    class ProfileServer(ThreadingHTTPServer):
        allow_reuse_address = False

    try:
        server = ProfileServer(('127.0.0.1', port), Console)
    except OSError:
        server = ProfileServer(('127.0.0.1', 0), Console)
    with server:
        sim.server = server
        thread = threading.Thread(target=sim.loop, daemon=True)
        thread.start()
        threading.Thread(target=server.serve_forever, daemon=True).start()
        channel.send(server.server_port)
        try:
            channel.recv()
        except EOFError:
            pass
        finally:
            sim.running = False
            server.shutdown()
            thread.join(4)
            single.submit(view.close).result()
            single.shutdown()


class Session:
    def __init__(self, base_port=0):
        self.ports = {mode: base_port + i if 0 < base_port <= 65535 - i else 0
                      for i, mode in enumerate(PROFILES, 1)}
        self.lock = threading.RLock()
        self.process = self.mode = self.port = None

    def stop(self):
        with self.lock:
            if self.process is None:
                return
            self.pipe.close()
            self.process.join(6)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(3)
            self.process = self.mode = self.port = None

    def activate(self, mode):
        if mode not in PROFILES:
            raise ValueError('Неизвестный профиль')
        with self.lock:
            if self.mode == mode and self.process.is_alive():
                return self.port
            ctx = get_context('spawn')
            pipe, peer = ctx.Pipe()
            child = ctx.Process(target=start_worker, args=(mode, peer, self.ports[mode]))
            child.start()
            peer.close()
            try:
                if not pipe.poll(60):
                    raise TimeoutError('Превышено время запуска MuJoCo')
                port = pipe.recv()
            except Exception:
                pipe.close()
                child.join(2)
                if child.is_alive():
                    child.terminate()
                    child.join(3)
                raise RuntimeError('Не удалось запустить профиль. См. журнал сервера.')
            self.stop()
            self.ports[mode] = port
            self.mode, self.port, self.pipe, self.process = mode, port, pipe, child
            return port


class Hub(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, body, mime='application/json', code=200):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/':
            self.reply((ROOT/'viewer/unified.html').read_bytes(), 'text/html; charset=utf-8')
        elif path == '/session':
            session = self.server.session
            with session.lock:
                state = dict(profile=session.mode, port=session.port)
            self.reply(json.dumps(state).encode())
        elif path in ('/diagnostics', '/snapshot', '/model'):
            from http.client import HTTPConnection
            session = self.server.session
            with session.lock:
                port, profile = session.port, session.mode
            if not port:
                return self.reply(b'{}', code=503)
            conn = HTTPConnection('127.0.0.1', port, timeout=16)
            try:
                conn.request('GET', path)
                resp = conn.getresponse()
                data = resp.read()
                if path == '/snapshot':
                    data = json.dumps(dict(json.loads(data), profile=profile), ensure_ascii=False).encode()
                self.reply(data, code=resp.status)
            except OSError:
                self.reply(b'{}', code=503)
            finally:
                conn.close()
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get('X-4WD') != 'local' or self.path not in ('/robot', '/lab', '/stop'):
            return self.send_error(403)
        if self.path == '/stop':
            self.reply(b'{"ok":true}')
            self.server.shutdown()
            return
        try:
            port = self.server.session.activate(self.path[1:])
            self.reply(json.dumps(dict(port=port)).encode())
        except RuntimeError as exc:
            self.reply(json.dumps(dict(error=str(exc))).encode(), code=503)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8769)
    parser.add_argument('--open', action='store_true')
    parser.add_argument('--profile', choices=PROFILES, default='robot')
    args = parser.parse_args()
    with ThreadingHTTPServer(('127.0.0.1', args.port), Hub) as server:
        server.session = Session(server.server_port)
        try:
            server.session.activate(args.profile)
            url = f'http://127.0.0.1:{server.server_port}/'
            print(url, flush=True)
            if args.open:
                webbrowser.open(url)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.session.stop()


if __name__ == '__main__':
    main()
