"""Stationary 800 x 600 near camera. No serial access or motion commands."""
import threading
import time

POINT = (512, 99)
ZONE = (64, 55)


def measure(bgr, t):
    """Right arc at the height of the hole. RED and jaw footprints from carry18."""
    import cv2 as cv
    import numpy as np
    if bgr.shape != (600, 800, 3):
        raise ValueError("Нужен кадр 800 × 600 BGR")
    hsv = cv.cvtColor(bgr, cv.COLOR_BGR2HSV)
    mask = cv.inRange(hsv, (0, 140, 75), (8, 255, 255))
    mask |= cv.inRange(hsv, (175, 140, 75), (179, 255, 255))
    k = np.ones((3, 3), np.uint8)
    mask = cv.morphologyEx(cv.morphologyEx(mask, cv.MORPH_OPEN, k), cv.MORPH_CLOSE, k)
    contours, tree = cv.findContours(mask, cv.RETR_CCOMP, cv.CHAIN_APPROX_SIMPLE)
    red = cv.countNonZero(mask)
    out = dict(t=t, x=None, y=None, r=None, aligned=False, near=False,
               lift_clear=(red < 1800 if 30 < np.mean(hsv[:, :, 2]).item() < 251 else None),
               reason="Нет красного обода")
    if red < 4800:
        return out
    out["reason"] = "Не видно одного отверстия"
    # Closing the rim at the image boundary is OK, losing the hole is not.
    holes = [c for c, row in zip(contours, tree[0]) if row[3] >= 0 and
             cv.contourArea(c) >= 5200 and cv.contourArea(contours[row[3]]) > 32000]
    if len(holes) != 1:
        return out
    x, y, w, h = cv.boundingRect(holes[0])
    v = y + h // 2
    if w < 93 or h < 48 or v < 29 or v >= 570:
        return out

    def section(row):
        pos = x + w // 2
        if mask[row, pos]:
            return None
        edges = np.flatnonzero(np.diff((mask[row, pos:] > 0).astype(np.int8))) + pos + 1
        if len(edges) < 2:
            return None
        a, b = map(int, edges[:2])
        return (a + b) // 2, (b - a) // 2

    out["reason"] = "Не видна правая дуга"
    def band(row):
        values = [a for a in (section(i) for i in range(row-3, row+4)) if a]
        if len(values) >= 4:
            return tuple(int(np.median(col)) for col in zip(*values))

    arc = [band(row) for row in (v - 20, v, v + 20)]
    if any(a is None for a in arc):
        return out
    u, radius = arc[1]
    out.update(x=u, y=v, r=radius)
    out["reason"] = "Дуга вне T"
    if (abs(u - POINT[0]) > ZONE[0] or abs(v - POINT[1]) > ZONE[1]
            or abs(arc[-1][0] - arc[0][0]) > 23
            or any(not 37 <= a[1] <= 106 for a in arc)):
        return out
    for cx, cy in ((357, 118), (676, 116), (357, 144), (676, 142)):
        if cv.countNonZero(mask[cy-20:cy+20, cx-28:cx+28]) > 112:
            out["reason"] = "Обод под губкой"
            return out
    out.update(near=True, aligned=True, reason="Дуга в T")
    return out


class Camera:
    """Only Pi near camera can authorize T. USB webcam is an optional view."""
    def __init__(self, source):
        self.source = source
        self.error = "Камера выключена" if source == "off" else "Ожидаю кадр"
        self.stopping = threading.Event()
        self.sample = self.jpeg = self.thread = None

    def __call__(self):
        return self.sample

    def start(self):
        if self.source != "off":
            self.thread = threading.Thread(target=self._capture, daemon=True)
            self.thread.start()

    def close(self):
        self.stopping.set()
        if self.thread:
            self.thread.join(1)

    def _capture(self):
        try:
            import cv2 as cv
            if self.source == "near":
                from picamera2 import Picamera2
                with Picamera2() as cam:
                    cam.configure(cam.create_video_configuration(
                        main={"size": (800, 600), "format": "RGB888"},
                        controls={"FrameRate": 25}, queue=False))
                    cam.start()
                    while not self.stopping.is_set():
                        req = cam.capture_request()
                        try:
                            # SensorTimestamp is CLOCK_BOOTTIME, including system suspend.
                            age = time.clock_gettime(time.CLOCK_BOOTTIME) - req.get_metadata()["SensorTimestamp"] / 1e9
                            if not 0 <= age < .25:
                                self.error, self.sample = "Кадр устарел", None
                                continue
                            t = time.monotonic() - age
                            img = cv.rotate(req.make_array("main"), cv.ROTATE_180)
                        finally:
                            req.release()
                        self._show(img, t)
            else:
                cap = cv.VideoCapture(int(self.source))
                try:
                    while not self.stopping.is_set():
                        ok, img = cap.read()
                        if not ok:
                            raise ValueError("USB-камера недоступна")
                        self._show(cv.resize(img, (800, 600)), None)
                finally:
                    cap.release()
        except Exception as exc:
            self.sample = self.jpeg = None
            self.error = "Камера недоступна. " + str(exc)

    def _show(self, img, t):
        import cv2 as cv
        if t is not None:
            obs = measure(img, t)
            self.sample = obs
            self.error = ""
            c = (95, 243, 138) if obs["aligned"] else (255, 213, 40)
            x, y = POINT
            w, h = ZONE
            cv.rectangle(img, (x-w,y-h), (x+w,y+h), c, 3)
            cv.drawMarker(img, (x,y), c, cv.MARKER_CROSS, 22, 2)
            if obs["x"] is not None:
                cv.circle(img, (obs["x"], obs["y"]), 10, c, -1)
        else:
            self.error = "Веб-камера. Только обзор"
        ok, data = cv.imencode(".jpg", img, [cv.IMWRITE_JPEG_QUALITY, 78])
        if ok:
            self.jpeg = data.tobytes()
