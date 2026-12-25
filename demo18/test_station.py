"""Offline panel, camera, profile and firmware checks. No hardware."""
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory
from threading import Thread
import unittest
from unittest.mock import patch
import cv2 as cv
import numpy as np

from . import install, panel, teach, vision
from .host.profile import load_profile, missing, MODES


def ring(x=358, y=118):
    img = np.full((600, 800, 3), 205, dtype=np.uint8)
    cv.ellipse(img, (x, y), (250, 171), 0, 0, 360, (12, 5, 180), -1)
    cv.ellipse(img, (x, y), (110, 61), 0, 0, 360, (205, 205, 205), -1)
    return img


class StationTests(unittest.TestCase):
    def test_right_arc_and_empty_view(self):
        hit = vision.measure(ring(), 1)
        self.assertTrue(hit["near"] and hit["aligned"])
        self.assertTrue(500 <= hit["x"] <= 550)
        self.assertFalse(vision.measure(ring(y=310), 1)["near"])
        self.assertFalse(vision.measure(ring(x=437), 1)["aligned"])
        self.assertFalse(vision.measure(np.zeros_like(ring()), 1)["lift_clear"])
        self.assertTrue(vision.measure(np.full_like(ring(), 236), 1)["lift_clear"])

    def test_no_disc_or_wrong_camera(self):
        img = ring()
        cv.circle(img, (358, 118), 115, (12, 0, 190), -1)
        self.assertFalse(vision.measure(img, 1)["near"])
        with self.assertRaises(ValueError):
            vision.measure(img[:180], 1)
        cam = vision.Camera("0")
        cam._show(ring(), None)
        self.assertIsNone(cam())
        self.assertTrue(cam.jpeg)

    def test_profile_record(self):
        def rows(samples):
            return [json.dumps(dict(phase="monitor", state="IDLE", age_ms=20, scan_ms=t,
                                    us=[None]*3, mv=[165, b, 2412])) for t, b in samples]
        good = [(100*i, 990+i) for i in range(5)]
        self.assertEqual((165, 992, 2412), teach.reference(rows(good)))
        for bad in ([good[1]]*5, good+[(500, 1018)], good+[(500, 0)], good+[(880, 991)]):
            with self.assertRaises(ValueError):
                teach.reference(rows(bad))

    def test_wheels_profile_is_limited(self):
        wheel = load_profile(panel.ROOT / "host/wheels.json")
        self.assertEqual([m for m in MODES if not missing(wheel, m)], ["drive"])

    def test_hex_and_damage(self):
        data = install.IMAGE.read_text(encoding="ascii")
        self.assertIn(b"DEMO18 1", install.parse(data))
        with self.assertRaises(RuntimeError):
            install.parse(data[:9] + "AB" + data[11:])

    def test_backup_mismatch_cancels_write(self):
        seen = []
        def fake(cmd, **options):
            from subprocess import CompletedProcess
            if cmd[0] == "avrdude":
                op = cmd[-1]
                seen.append(op)
                folder = options["cwd"]
                if op.startswith("flash:r:"):
                    (folder / op.split(":")[2]).write_bytes(bytes([1, len(seen)]) * 16384)
            return CompletedProcess(cmd, 1 if cmd[0] == "fuser" else 0)
        with TemporaryDirectory() as temp, patch.object(install.subprocess, "run", fake), \
                patch.object(install.subprocess, "check_output", return_value="throttled=0x0"), \
                patch.object(Path, "is_char_device", return_value=True), patch.object(install.time, "sleep"):
            port = Path(temp, "ttyACM0")
            port.touch()
            with self.assertRaisesRegex(RuntimeError, "копии"):
                install.install(port, Path(temp, "backup"), True)
            self.assertEqual(seen, ["flash:r:read1.bin:r", "flash:r:read2.bin:r"])

    def test_archived_view_cannot_start(self):
        cam = vision.Camera("off")
        with ThreadingHTTPServer(("127.0.0.1", 0), None) as server:
            port = server.server_port
            server.RequestHandlerClass = panel.handler(panel.Archive(), cam, load_profile(panel.EXAMPLE), port)
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                def request(path, post=None):
                    conn = HTTPConnection("127.0.0.1", port, timeout=2)
                    conn.request("GET" if post is None else "POST", path, headers=post or {})
                    result = conn.getresponse()
                    data = result.read()
                    conn.close()
                    return result.status, data
                token = re.search(b'X-Demo-Token":"([a-f0-9]+)"', request("/")[1])[1].decode()
                status = json.loads(request("/status")[1])
                self.assertTrue(status["preview"])
                self.assertFalse(status["ready"])
                self.assertEqual(request("/once/full", {"Origin": f"http://127.0.0.1:{port}",
                     "X-Demo-Token": token, "X-Confirmed": "yes"})[0], 403)
            finally:
                server.shutdown()
                thread.join()


if __name__ == "__main__":
    unittest.main()
