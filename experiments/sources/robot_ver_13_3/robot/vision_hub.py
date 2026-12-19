#!/usr/bin/env python3
"""
vision_hub.py — камеры робота для авто-режима (в реальном времени, без записи видео).

Камеры:
  front   — Raspberry Pi Camera v2 на корпусе (CSI), смотрит вперёд и вниз:
            поиск кубика, подъезд и наведение руки;
  gripper — ESP32-S3 + OV5640, видео MJPEG по Wi-Fi (пример CameraWebServer):
            по желанию, проверка, что кубик в захвате. Без неё всё работает.

Распознавание — тот же алгоритм и те же диапазоны HSV, что в программе команды
захвата изображения (color_contours_pi_record.py, файл не меняется, берём из него
COLOR_RANGES и build_mask). Отличия: ищется один цвет, кадр уменьшается до 320×240,
зеркалирования нет (для робота «лево» в кадре должно быть «лево» на полу), и
пятно должно быть похоже на кубик: почти квадратное и плотно заполненное.

Для robot_main.py: start(), perception(), fps, jpg, cond (трансляция --stream).

Проверка без камер:  python3 vision_hub.py --selftest
Проверка на роботе:  python3 vision_hub.py --color синий [--esp http://192.168.4.1:81/stream]
"""
import math
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np

try:
    from color_contours_pi_record import COLOR_RANGES, build_mask
except ModuleNotFoundError as e:                # не Pi (ноутбук): picamera2 нет, диапазоны HSV всё равно нужны
    if e.name != 'picamera2':
        raise
    import sys
    import types
    sys.modules['picamera2'] = types.SimpleNamespace(Picamera2=None)
    from color_contours_pi_record import COLOR_RANGES, build_mask

FRONT, GRIPPER = 'front', 'gripper'   # GRIPPER — камера ESP32-S3 (в версии 3 она тоже на корпусе)
MARKER_MIN_AREA = 300        # цветная метка на захвате (версия 3): маленькая, форма любая

ESP_URL = ''                 # поток ESP32-S3, например 'http://192.168.4.1:81/stream'; '' — без неё
CAP_SIZE = (640, 480)        # кадр с Camera v2, как в программе команды захвата
PROC_SIZE = (320, 240)       # кадр для распознавания: в 4 раза меньше работы на Pi 3 B+
CAP_FPS = 20
MIN_AREA = 1500              # минимальная площадь прямоугольника, px² в кадре 640×480
CUBE_ASPECT = 1.8            # кубик: длинная сторона прямоугольника не больше 1.8 короткой
CUBE_FILL = 0.6              # и контур заполняет не меньше 60 % прямоугольника
DET_TIMEOUT = 0.5            # детекция старше 0.5 с считается потерянной

RU_COLORS = {'красный': 'RED', 'зелёный': 'GREEN', 'зеленый': 'GREEN', 'синий': 'BLUE',
             'жёлтый': 'YELLOW', 'желтый': 'YELLOW', 'розовый': 'PINK', 'оранжевый': 'ORANGE',
             'фиолетовый': 'PURPLE', 'голубой': 'CYAN'}


def color_key(name):
    key = RU_COLORS.get(name.lower(), name.upper())
    if key not in COLOR_RANGES:
        raise ValueError(f'Неизвестный цвет «{name}». Есть: {", ".join(RU_COLORS)}')
    return key


# ============================ ДЕТЕКЦИЯ ============================
@dataclass(frozen=True)
class Detection:
    """Кубик в кадре. Координаты — в пикселях кадра w×h камеры."""
    camera: str
    color: str
    x: int
    y: int
    area: float
    w: int
    h: int
    t: float

    @property
    def nx(self):              # −1 левый край … 0 центр … +1 правый край
        return (self.x - self.w / 2) / (self.w / 2)

    @property
    def ny(self):              # −1 верх … +1 низ кадра (ниже = ближе к роботу)
        return (self.y - self.h / 2) / (self.h / 2)

    @property
    def radius(self):
        return math.sqrt(self.area / math.pi)


class ColorDetector:
    def __init__(self, color, min_area=MIN_AREA, proc_size=PROC_SIZE, cube=True):
        self.color = color_key(color)
        self.ranges = COLOR_RANGES[self.color]
        self.min_area, self.proc_size, self.cube = min_area, proc_size, cube
        self.kernel = np.ones((3, 3), dtype=np.uint8)   # 5×5 из исходной программы при уменьшении вдвое

    def detect(self, frame_bgr, camera, t=None):
        """Все кубики нужного цвета, крупные первыми."""
        h, w = frame_bgr.shape[:2]
        pw, ph = self.proc_size
        sx, sy = w / pw, h / ph
        small = cv2.resize(frame_bgr, (pw, ph), interpolation=cv2.INTER_AREA) if (w, h) != (pw, ph) else frame_bgr
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        mask = build_mask(hsv, self.ranges)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        t = time.monotonic() if t is None else t
        found = []
        for c in contours:
            (_, _), (bw, bh), _ = cv2.minAreaRect(c)
            box = float(bw * bh)
            area = box * sx * sy
            if area < self.min_area:
                continue
            if self.cube and (max(bw, bh) > CUBE_ASPECT * max(1.0, min(bw, bh))
                              or cv2.contourArea(c) < CUBE_FILL * box):
                continue                                 # полоска, кабель, рваное пятно — не кубик
            m = cv2.moments(c)
            if m['m00'] == 0:
                continue
            found.append(Detection(camera, self.color, int(m['m10'] / m['m00'] * sx),
                                   int(m['m01'] / m['m00'] * sy), round(area, 1), w, h, t))
        found.sort(key=lambda d: d.area, reverse=True)
        return found


def draw(frame, det, label='', spot=None):
    """Рамка и центр кубика (как в программе команды захвата) и точка захвата."""
    out = frame.copy()
    h, w = out.shape[:2]
    if spot:                                  # куда должен встать кубик, чтобы рука его взяла
        sx, sy = int((spot[0] + 1) * w / 2), int((spot[1] + 1) * h / 2)
        cv2.drawMarker(out, (sx, sy), (255, 255, 255), cv2.MARKER_CROSS, 24, 2)
    if det:
        r = int(det.radius)
        cv2.rectangle(out, (det.x - r, det.y - r), (det.x + r, det.y + r), (0, 255, 0), 2)
        cv2.circle(out, (det.x, det.y), 5, (0, 255, 0), -1)
        cv2.putText(out, f'{det.color} ({det.x},{det.y})', (det.x + 7, max(18, det.y - 7)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
    cv2.putText(out, label, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    return out


# ============================ ИСТОЧНИКИ КАДРОВ ============================
class PiCamera:
    """Raspberry Pi Camera v2 через Picamera2, как в программе команды захвата."""

    def __init__(self, size=CAP_SIZE, fps=CAP_FPS):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_video_configuration(
            main={'size': size, 'format': 'RGB888'}, controls={'FrameRate': fps}, buffer_count=4))
        self.cam.start()
        time.sleep(0.5)                       # экспозиция и баланс белого

    def read(self):
        return self.cam.capture_array('main')    # BGR для OpenCV


class MjpegCamera:
    """ESP32-S3 + OV5640: поток MJPEG (CameraWebServer) или USB-камера /dev/videoN.
    Держит только последний кадр, чтобы не копилась задержка."""

    def __init__(self, url):
        self.url, self.frame, self.t = url, None, 0.0
        self.lock = threading.Lock()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            cap = cv2.VideoCapture(self.url)
            while cap.isOpened():
                ok, frame = cap.read()
                if not ok:
                    break
                with self.lock:
                    self.frame, self.t = frame, time.monotonic()
            cap.release()
            time.sleep(1.0)                   # ESP недоступна — пробуем снова через 1 с

    def read(self, max_age=0.5):
        """(кадр, время) или (None, 0), если ESP молчит дольше max_age."""
        with self.lock:
            return (self.frame, self.t) if time.monotonic() - self.t < max_age else (None, 0.0)


# ============================ ЦЕНТР ЗРЕНИЯ ============================
class VisionHub:
    def __init__(self, color, front, esp=None, stream=False, min_area=MIN_AREA, marker_color=None):
        self.detector = ColorDetector(color, min_area)
        self.marker = ColorDetector(marker_color, MARKER_MIN_AREA, cube=False) if marker_color else None
        self.last_marker = {FRONT: None, GRIPPER: None}
        self.front, self.esp, self.stream = front, esp, stream
        self.last = {FRONT: None, GRIPPER: None}
        self.fps = self.esp_fps = 0.0
        self.spot = None                      # точка захвата для рисования (nx, ny)
        self.jpg = None
        self.cond = threading.Condition()
        self.lock = threading.Lock()

    @staticmethod
    def open(color, stream=False, esp_url=ESP_URL, marker_color=None):
        esp = MjpegCamera(esp_url) if esp_url else None
        return VisionHub(color, PiCamera(), esp, stream, marker_color=marker_color)

    def get_marker(self, camera, max_age=DET_TIMEOUT):
        """Метка на захвате (версия 3) или None."""
        with self.lock:
            d = self.last_marker[camera]
        return d if d and time.monotonic() - d.t < max_age else None

    def get(self, camera, max_age=DET_TIMEOUT):
        with self.lock:
            d = self.last[camera]
        return d if d and time.monotonic() - d.t < max_age else None

    def perception(self):
        from auto_api import Perception
        return Perception(self.get(FRONT), self.get(GRIPPER),
                          self.esp is not None and self.esp.read(2.0)[0] is not None)

    def start(self):
        threading.Thread(target=self._front_loop, daemon=True).start()
        if self.esp:
            threading.Thread(target=self._esp_loop, daemon=True).start()

    def _store(self, camera, dets, t, frame=None):
        with self.lock:
            if dets:
                self.last[camera] = dets[0]
            elif self.last[camera] and t - self.last[camera].t > DET_TIMEOUT:
                self.last[camera] = None
        if self.marker is not None and frame is not None:
            marks = self.marker.detect(frame, camera, t)
            with self.lock:
                if marks:
                    self.last_marker[camera] = marks[0]

    def _front_loop(self):
        n, t0 = 0, time.monotonic()
        while True:
            frame = self.front.read()
            t = time.monotonic()
            dets = self.detector.detect(frame, FRONT, t)
            self._store(FRONT, dets, t, frame)
            if self.stream:
                ok, jpg = cv2.imencode('.jpg', draw(frame, dets[0] if dets else None, FRONT, self.spot),
                                       [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with self.cond:
                        self.jpg = jpg.tobytes()
                        self.cond.notify_all()
            n += 1
            if t - t0 > 2:
                self.fps, n, t0 = n / (t - t0), 0, t

    def _esp_loop(self):
        n, t0, last_t = 0, time.monotonic(), 0.0
        while True:
            frame, ft = self.esp.read()
            if frame is None or ft == last_t:
                time.sleep(0.02)
                continue
            last_t = ft
            self._store(GRIPPER, self.detector.detect(frame, GRIPPER, ft), ft, frame)
            n += 1
            if ft - t0 > 2:
                self.esp_fps, n, t0 = n / (ft - t0), 0, ft


# ============================ ПРОВЕРКА ============================
def _selftest():
    """Синтетический кадр: синий кубик справа внизу, синяя полоска, красный кубик. Без камер."""
    frame = np.full((480, 640, 3), 90, np.uint8)
    cv2.rectangle(frame, (440, 320), (520, 400), (200, 60, 20), -1)    # синий кубик
    cv2.rectangle(frame, (40, 60), (400, 80), (200, 60, 20), -1)       # синяя полоска — не кубик
    cv2.rectangle(frame, (90, 170), (150, 230), (20, 20, 220), -1)     # красный кубик
    blue = ColorDetector('синий').detect(frame, FRONT)
    red = ColorDetector('красный').detect(frame, FRONT)
    assert len(blue) == 1 and abs(blue[0].x - 480) < 4 and abs(blue[0].y - 360) < 4, blue
    assert blue[0].nx > 0 and blue[0].ny > 0
    assert len(red) == 1 and red[0].nx < 0, red
    assert len(ColorDetector('синий', cube=False).detect(frame, FRONT)) == 2
    t = time.perf_counter()
    for _ in range(50):
        ColorDetector('синий').detect(frame, FRONT)
    print(f'OK: синий кубик ({blue[0].x},{blue[0].y}), полоска отброшена, красный ({red[0].x},{red[0].y}); '
          f'{(time.perf_counter() - t) / 50 * 1000:.1f} мс на кадр на этом компьютере')


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Проверка камер робота: печатает, где кубик')
    ap.add_argument('--color', default='синий')
    ap.add_argument('--esp', default=ESP_URL, help='адрес потока ESP32-S3 ("" — без неё)')
    ap.add_argument('--selftest', action='store_true', help='проверка без камер')
    a = ap.parse_args()
    if a.selftest:
        return _selftest()
    hub = VisionHub.open(a.color, esp_url=a.esp)
    hub.start()
    fmt = lambda d: f'({d.x},{d.y}) nx={d.nx:+.2f} ny={d.ny:+.2f} S={d.area:.0f}' if d else '—'
    while True:
        p = hub.perception()
        print(f'Camera v2 {hub.fps:4.1f} к/с: {fmt(p.front)} | ESP {hub.esp_fps:4.1f} к/с: {fmt(p.gripper)}', flush=True)
        time.sleep(0.5)


if __name__ == '__main__':
    main()
