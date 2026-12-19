#!/usr/bin/env python3
"""
near_camera_ver_13.py — камера ближнего обзора (Pi Camera v2, CSI): съёмка и перевод «пиксель → пол».

Комплекс 13_1: вместо прежнего модуля двух камер. Здесь осталось только то, чем пользуется робот:
  • Pi Camera снимает непрерывно (Picamera2, 640×480, BGR) в кольцевой буфер (кадр + время съёмки);
  • калибровка пола (calib/data/floor.json): высота и наклон камеры → точка пола под пикселем;
  • пороги цвета по умолчанию и маска цвета (для калибровки цветов и встроенного детектора).

API
  cam = NearCamera(calib_dir=CALIB_DIR); cam.start()
  cam.fps, cam.status(), cam.warnings
  cam.latest_frame() → (t, кадр) | None;  cam.frame_at(t) → (t_кадра, кадр) | None
  cam.get_pair(max_age=0.3) → FramePair(t, left=кадр Pi Camera) | None   (имя — из договора robot_common)
  cam.pixel_to_floor(u, v, y=0.0) → (x, z) в системе «робот», м | None (выше горизонта)
  cam.calib.floor_ok — есть ли floor.json
  NearCamera.from_sim(world, calib_dir) — кадры из симуляции (только для проверки программ)

СИСТЕМА КООРДИНАТ — «робот» из robot_common_ver_13.py: начало на полу под центром поворота,
x вправо, y вверх, z вперёд, м. cam_offset — где точка пола под камерой (x, z), по умолчанию (0, CAM_AHEAD_M).

floor.json пишет calib/vision/calibrate_floor_ver_13.py: {"R_rc": 3×3, "h": м, "cam_offset": [x, z]};
необязательно "K" (3×3) и "D" (5) — свои параметры объектива (иначе — номинальные для Pi Camera v2, 62,2°).
"""
import json
import math
import os
import threading
import time
from collections import deque

import cv2
import numpy as np

from robot_common_ver_13 import CALIB_DATA
from robot_common_ver_13 import CAM_AHEAD_M, CAM_SIZE, FramePair

SIZE = CAM_SIZE                   # кадр 640×480
CALIB_DIR = CALIB_DATA
PI_HFOV_DEG = 62.2                # горизонтальный угол Pi Camera v2
TUBE_RADIUS = 0.015               # трубочка Ø3 см — высота её оси над полом

cv2.setNumThreads(4)              # 4 ядра Pi 3 B+

# Пороги цвета в HSV OpenCV (H 0…180). Точные подбирает calib/vision/calibrate_colors_ver_13.py.
DEFAULT_COLORS = {
    'синий':     [[[100, 120, 50], [130, 255, 255]]],
    'красный':   [[[0, 120, 70], [10, 255, 255]], [[170, 120, 70], [180, 255, 255]]],
    'зелёный':   [[[40, 80, 40], [85, 255, 255]]],
    'жёлтый':    [[[20, 100, 100], [35, 255, 255]]],
    'оранжевый': [[[8, 130, 100], [22, 255, 255]]],
}


def nominal_K(hfov_deg, size=SIZE):
    f = (size[0] / 2) / math.tan(math.radians(hfov_deg / 2))
    return np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1]], float)


def tilt_R_rc(pitch_deg, yaw_deg=0.0):
    """Поворот «камера → робот» (p_робот = R_rc @ p_камера) для камеры, наклонённой вниз
    на pitch_deg и повёрнутой вправо на yaw_deg."""
    a, b = math.radians(pitch_deg), math.radians(yaw_deg)
    axes = np.array([[1, 0, 0], [0, -math.cos(a), -math.sin(a)], [0, -math.sin(a), math.cos(a)]], float)
    Ry = np.array([[math.cos(b), 0, math.sin(b)], [0, 1, 0], [-math.sin(b), 0, math.cos(b)]])
    return Ry @ axes.T


def frame_from_up(up_cam, forward_cam=None):
    """Нормаль пола «вверх» в координатах камеры → R_rc (строки — оси x, y, z робота в координатах
    камеры). forward_cam — «вперёд» робота в координатах камеры (по умолчанию — ось камеры на полу)."""
    up = np.asarray(up_cam, float)
    up = up / np.linalg.norm(up)
    f = np.array([0.0, 0.0, 1.0]) if forward_cam is None else np.asarray(forward_cam, float)
    z_r = f - (f @ up) * up
    z_r /= np.linalg.norm(z_r)
    x_r = np.cross(up, z_r)
    return np.vstack([x_r, up, z_r])


def color_mask(img, ranges):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = None
    for lo, hi in ranges:
        x = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = x if m is None else m | x
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))


# =====================================================================
#  Калибровка пола
# =====================================================================
class FloorCalib:
    """K, D — объектив; R_rc, h — камера → «камерная» система (p = R_rc p_cam + (0, h, 0));
    cam_offset — точка пола под камерой в системе «робот» (x, z)."""

    def __init__(self, folder=CALIB_DIR):
        self.folder = folder
        self.warnings = []
        self.K, self.D = nominal_K(PI_HFOV_DEG), np.zeros(5)
        self.cam_offset = np.array([0.0, CAM_AHEAD_M])
        p = os.path.join(folder, 'floor.json')
        if os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                d = json.load(f)
            self.R_rc, self.h = np.array(d['R_rc'], float), float(d['h'])
            if 'cam_offset' in d:
                self.cam_offset = np.array(d['cam_offset'], float)
            if 'K' in d:
                self.K = np.array(d['K'], float)
                self.D = np.array(d.get('D', [0] * 5), float).ravel()
            self.floor_ok = True
        else:
            self.R_rc, self.h = tilt_R_rc(15.0), 0.15
            self.floor_ok = False
            self.warnings.append(f'нет {p} — пол «на глаз»: высота 15 см, наклон 15° (calibrate_floor_ver_13.py)')
        p = os.path.join(folder, 'colors.json')
        self.colors = dict(DEFAULT_COLORS)
        if os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                d = json.load(f)
            self.colors.update(d.get('pi', d if 'far' not in d else {}))

    @classmethod
    def from_params(cls, K, R_rc, h, cam_offset=(0.0, CAM_AHEAD_M), D=None):
        """Калибровка из чисел (симуляция, тесты)."""
        c = cls.__new__(cls)
        c.folder, c.warnings = None, []
        c.K = np.asarray(K, float)
        c.D = np.zeros(5) if D is None else np.asarray(D, float).ravel()
        c.R_rc, c.h = np.asarray(R_rc, float), float(h)
        c.cam_offset = np.asarray(cam_offset, float)
        c.floor_ok = True
        c.colors = dict(DEFAULT_COLORS)
        return c

    def norm(self, pts):
        return cv2.undistortPoints(np.asarray(pts, np.float64).reshape(-1, 1, 2), self.K, self.D).reshape(-1, 2)

    def cam_to_robot(self, p_c):
        p = self.R_rc @ np.asarray(p_c, float).reshape(3) + np.array([0.0, self.h, 0.0])
        p[0] += self.cam_offset[0]
        p[2] += self.cam_offset[1]
        return p

    def robot_to_cam(self, p_r):
        p = np.asarray(p_r, float).reshape(3).copy()
        p[0] -= self.cam_offset[0]
        p[2] -= self.cam_offset[1]
        p[1] -= self.h
        return self.R_rc.T @ p

    def pixels_to_floor(self, pts, y0=0.0):
        """Пиксели → точки на плоскости y = y0 (м) в системе «робот». (N, 2): x, z; NaN — выше горизонта."""
        n = self.norm(pts)
        d = np.column_stack([n, np.ones(len(n))]) @ self.R_rc.T
        o = np.array([0.0, self.h, 0.0])
        with np.errstate(divide='ignore', invalid='ignore'):
            s = (y0 - o[1]) / d[:, 1]
        s[(s <= 0) | ~np.isfinite(s)] = np.nan
        x = o[0] + s * d[:, 0] + self.cam_offset[0]
        z = o[2] + s * d[:, 2] + self.cam_offset[1]
        return np.column_stack([x, z])

    def robot_to_pixel(self, p_r):
        """Точка «робот» → пиксель (u, v) или None (за камерой)."""
        p_c = self.robot_to_cam(p_r)
        if p_c[2] <= 0.01:
            return None
        uv, _ = cv2.projectPoints(p_c.reshape(1, 3), np.zeros(3), np.zeros(3), self.K, self.D)
        return tuple(float(v) for v in uv.reshape(2))


# =====================================================================
#  Съёмка
# =====================================================================
class PiCamera:
    def __init__(self, size=SIZE, fps=30):
        self.size, self.fps, self.run = size, fps, True
        self.clock = 'сенсор'

    def start(self, on_frame):
        from picamera2 import Picamera2
        cam = Picamera2()
        # raw 1640×1232 — полный угол обзора сенсора IMX219, затем аппаратное масштабирование до 640×480
        try:
            cfg = cam.create_video_configuration(main={'size': self.size, 'format': 'RGB888'},
                                                 raw={'size': (1640, 1232)}, buffer_count=4,
                                                 controls={'FrameRate': self.fps})
            cam.configure(cfg)
        except Exception:
            cam.configure(cam.create_video_configuration(main={'size': self.size, 'format': 'RGB888'},
                                                         buffer_count=4, controls={'FrameRate': self.fps}))
        cam.start()

        def loop():
            while self.run:
                req = cam.capture_request()
                now = time.monotonic()
                ts = req.get_metadata().get('SensorTimestamp')
                frame = req.make_array('main')           # 'RGB888' в Picamera2 = порядок BGR, как в OpenCV
                req.release()
                t = ts / 1e9 if ts else None
                if t is None or not 0 <= now - t < 0.3:
                    t, self.clock = now - 0.04, 'приход кадра'
                on_frame(frame, t)
            cam.stop()
        threading.Thread(target=loop, daemon=True).start()

    def stop(self):
        self.run = False


class _SimSource:
    """Кадры из симуляции (только для проверки программ на ПК): world.render('left') ~15 к/с."""

    def __init__(self, world, fps=15):
        self.w, self.fps, self.run = world, fps, True

    def start(self, on_frame):
        def loop():
            while self.run:
                t0 = time.monotonic()
                on_frame(self.w.render('left'), t0)
                time.sleep(max(0.0, 1 / self.fps - (time.monotonic() - t0)))
        threading.Thread(target=loop, daemon=True).start()

    def stop(self):
        self.run = False


class NearCamera:
    def __init__(self, calib_dir=CALIB_DIR, _source=None, _calib=None, **_):
        self.calib = _calib or FloorCalib(calib_dir)
        self.warnings = list(self.calib.warnings)
        self.src = _source or PiCamera()
        self.ring, self.ring_cond, self.buffer_s = deque(), threading.Condition(), 1.0
        self.fps = 0.0
        self._n, self._t_fps = 0, time.monotonic()

    @property
    def floor_ok(self):
        return self.calib.floor_ok

    @classmethod
    def from_sim(cls, world, calib_dir, **kw):
        """Симуляция: геометрия камеры из calib_dir/rig.json ({'left': {K, R_rc, pos}}), кадры — world.render."""
        with open(os.path.join(calib_dir, 'rig.json'), encoding='utf-8') as f:
            L = json.load(f)['left']
        pos = np.array(L['pos'], float)
        calib = FloorCalib.from_params(L['K'], L['R_rc'], pos[1], (pos[0], pos[2]), L.get('D'))
        return cls(_source=_SimSource(world), _calib=calib)

    def status(self):
        return dict(fps=round(self.fps, 1), floor=self.calib.floor_ok, warnings=self.warnings)

    def start(self):
        self.src.start(self._on_frame)
        return self

    def stop(self):
        try:
            self.src.stop()
        except Exception:
            pass

    def _on_frame(self, frame, t):
        with self.ring_cond:
            self.ring.append((t, frame))
            while self.ring and t - self.ring[0][0] > self.buffer_s:
                self.ring.popleft()
            self.ring_cond.notify_all()
        self._n += 1
        now = time.monotonic()
        if now - self._t_fps >= 1.0:
            self.fps, self._n, self._t_fps = self._n / (now - self._t_fps), 0, now

    def latest_frame(self):
        with self.ring_cond:
            return self.ring[-1] if self.ring else None

    latest = latest_frame

    def frame_at(self, t, wait=0.15):
        """Кадр, снятый ближе всего к моменту t → (t_кадра, кадр) или None."""
        t_end = time.monotonic() + wait
        with self.ring_cond:
            while (not self.ring or self.ring[-1][0] < t) and time.monotonic() < t_end:
                self.ring_cond.wait(0.02)
            if not self.ring:
                return None
            return min(self.ring, key=lambda r: abs(r[0] - t))

    def get_pair(self, max_age=0.3):
        """Последний кадр в обёртке FramePair (поле left) — так его ждут детекторы по договору."""
        now = time.monotonic()
        f = self.latest_frame()
        if f is None or now - f[0] > max(max_age, 0.2):
            f = self.frame_at(now, wait=0.2)
        return None if f is None else FramePair(f[0], f[1])

    def pixel_to_floor(self, u, v, y=0.0):
        p = self.calib.pixels_to_floor([(u, v)], y)[0]
        if not np.isfinite(p).all():
            return None
        return float(p[0]), float(p[1])
