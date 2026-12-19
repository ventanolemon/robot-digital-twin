#!/usr/bin/env python3
"""Совместимость с клиентами порта 8080. Проксирует свежий кадр из robot_main --stream."""
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.error import URLError
from urllib.request import urlopen


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        paths = {'/': '/frame.jpg', '/frame.jpg': '/frame.jpg', '/status': '/vision.json'}
        path = paths.get(self.path.split('?')[0])
        if path is None:
            self.send_error(404)
            return
        url = os.environ.get('ROBOT_STREAM_URL', 'http://127.0.0.1:8000').rstrip('/') + path
        try:
            with urlopen(url, timeout=2) as res:
                kind, body = res.headers.get_content_type(), res.read()
        except (URLError, OSError):
            self.send_error(503, 'Start robot_main with --stream')
            return
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)


if __name__ == '__main__':
    ThreadingHTTPServer(('', 8080), Handler).serve_forever()
