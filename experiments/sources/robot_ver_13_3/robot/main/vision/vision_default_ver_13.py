#!/usr/bin/env python3
"""
vision_default_ver_13.py — зрение ПО УМОЛЧАНИЮ для комплекса v10 (пока команда зрения пишет своё).

Работает по договору vision_api_ver_13.py:
  • ближняя камера — Pi Camera v2: тот же поиск трубочек, что в версии 9 (grasp_ver_13.TubeDetector:
    цвет по HSV, осевая линия, точка захвата и ось на полу по calib/floor.json);
  • дальняя камера — веб-камера A4Tech PK-835MJ (USB, UVC): цветные пятна по HSV → пеленг; если
    в calib/far_cam.json указаны высота и наклон камеры — ещё и грубое расстояние по полу.

Замена: свой модуль с create_vision(...) и запуск robot_main_ver_13.py --vision свой_модуль.

calib/far_cam.json (всё необязательно):
  {"device": "/dev/v4l/by-id/usb-A4TECH_...-video-index0",   # иначе ищется сама
   "hfov": 56,          # угол обзора по горизонтали, °
   "height_m": 0.25,    # высота объектива над полом, м
   "pitch_deg": 8,      # наклон вниз, °
   "ahead_m": 0.10,     # насколько камера впереди центра поворота, м
   "yaw_deg": 0,        # повёрнута вправо (+), °
   "size": [640, 480]}
"""
import glob
import json
import math
import os
import threading
import time

import cv2
import numpy as np

from robot_common_ver_13 import CAM_SIZE
from vision_api_ver_13 import FAR_HFOV_DEG, VisionBase, VisionFrame, bearing_from_px, far_obs

FAR_SCALE = 0.5              # дальняя камера анализируется на 320×240
FAR_MIN_AREA = 40            # пятно меньше (px на 320×240) — шум
FAR_MAX_M = 6.0


# ============================ ВЕБ-КАМЕРА ============================
def find_webcam():
    """USB-камера: сначала /dev/v4l/by-id/ (постоянное имя), иначе /dev/video*, у которого драйвер uvcvideo.
    Pi Camera (unicam / bcm2835 / rpi) сюда не попадает."""
    ids = sorted(glob.glob('/dev/v4l/by-id/*-video-index0'))
    if ids:
        return ids[0]
    for name_file in sorted(glob.glob('/sys/class/video4linux/video*/name')):
        dev = '/dev/' + name_file.split('/')[-2]
        try:
            drv = os.path.basename(os.path.realpath(os.path.join(os.path.dirname(name_file), 'device', 'driver')))
        except OSError:
            drv = ''
        if drv == 'uvcvideo':
            return dev
    return None


class WebCam:
    """Фоновый захват кадров веб-камеры через OpenCV (V4L2). latest() → (t, кадр) или None."""

    def __init__(self, device=None, size=CAM_SIZE, fps=15):
        self.device, self.size, self.fps_req = device, size, fps
        self.fps = 0.0
        self.error = ''
        self._last = None
        self._run = False
        self._lock = threading.Lock()

    def start(self, *_):
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        return self

    def stop(self):
        self._run = False

    def _open(self):
        dev = self.device or find_webcam()
        if dev is None:
            self.error = 'веб-камера не найдена (ls /dev/v4l/by-id/)'
            return None
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.error = f'не открылась {dev}'
            return None
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        cap.set(cv2.CAP_PROP_FPS, self.fps_req)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)          # не копить старые кадры
        self.error = ''
        return cap

    def _loop(self):
        cap, n, t_fps = None, 0, time.monotonic()
        while self._run:
            if cap is None:
                cap = self._open()
                if cap is None:
                    time.sleep(2.0)
                    continue
            ok, frame = cap.read()
            now = time.monotonic()
            if not ok:
                cap.release()
                cap = None
                self.error = 'веб-камера перестала отдавать кадры'
                continue
            if frame.shape[1] != self.size[0]:
                frame = cv2.resize(frame, self.size)
            with self._lock:
                self._last = (now - 0.03, frame)
            n += 1
            if now - t_fps >= 1.0:
                self.fps, n, t_fps = n / (now - t_fps), 0, now
        if cap is not None:
            cap.release()

    def latest(self):
        with self._lock:
            return self._last


class SimFarCam:
    """Дальняя камера в симуляции: world.render('far')."""

    def __init__(self, world, fps=8):
        self.w, self.fps_req, self.fps, self.error = world, fps, 0.0, ''
        self._last, self._run = None, False

    def start(self, *_):
        self._run = True

        def loop():
            while self._run:
                t0 = time.monotonic()
                self._last = (t0, self.w.render('far'))
                self.fps = self.fps_req
                time.sleep(max(0.0, 1 / self.fps_req - (time.monotonic() - t0)))
        threading.Thread(target=loop, daemon=True).start()
        return self

    def stop(self):
        self._run = False

    def latest(self):
        return self._last


# ============================ ПОИСК ВДАЛИ ============================
class FarDetector:
    """Цветные пятна на кадре веб-камеры → [TubeObs source='far'] (пеленг, грубое расстояние)."""

    def __init__(self, calib_dir, colors=None):
        from grasp_ver_13 import DEFAULT_COLORS, _norm_color
        self.cfg = {'hfov': FAR_HFOV_DEG, 'ahead_m': 0.10, 'yaw_deg': 0.0}
        p = os.path.join(calib_dir or '', 'far_cam.json')
        if calib_dir and os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                self.cfg.update(json.load(f))
        self.ranges = dict(DEFAULT_COLORS)
        p = os.path.join(calib_dir or '', 'colors.json')
        if calib_dir and os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                d = json.load(f)
            src = d.get('far') or d.get('pi') or d
            self.ranges.update({_norm_color(k): v for k, v in src.items()})
        self.colors = [_norm_color(c) for c in colors] if colors else list(self.ranges)
        self.dist_ok = 'height_m' in self.cfg and 'pitch_deg' in self.cfg

    def _dist(self, v, H):
        """Нижний край пятна (строка v) → расстояние по полу, м (если известны высота и наклон)."""
        if not self.dist_ok:
            return None
        hfov = float(self.cfg['hfov'])
        f = (self.cfg.get('size', CAM_SIZE)[0] / 2) / math.tan(math.radians(hfov / 2))
        a = math.radians(float(self.cfg['pitch_deg'])) + math.atan2(v - H / 2, f)
        if a <= math.radians(1.0):
            return None
        d = float(self.cfg['height_m']) / math.tan(a) + float(self.cfg['ahead_m'])
        return d if d < FAR_MAX_M else None

    def detect(self, frame, t):
        from grasp_ver_13 import clean_mask, color_mask
        H, W = frame.shape[:2]
        small = cv2.resize(frame, None, fx=FAR_SCALE, fy=FAR_SCALE, interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        out = []
        for color in self.colors:
            if color not in self.ranges:
                continue
            m = clean_mask(color_mask(hsv, self.ranges[color]))
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                area = cv2.contourArea(c)
                if area < FAR_MIN_AREA:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if y + h <= 0.25 * small.shape[0]:      # высоко над горизонтом — не трубочка на полу
                    continue
                u, v_bot = (x + w / 2) / FAR_SCALE, (y + h) / FAR_SCALE
                b = bearing_from_px(u, W, float(self.cfg['hfov'])) + float(self.cfg.get('yaw_deg', 0))
                d = self._dist(v_bot, H)
                conf = min(1.0, area / 400.0)
                o = far_obs(color, b, d, conf, (u, (y + h / 2) / FAR_SCALE), t)
                o.bbox = (int(x / FAR_SCALE), int(y / FAR_SCALE), int(w / FAR_SCALE), int(h / FAR_SCALE))
                out.append(o)
        out.sort(key=lambda o: (-o.conf if not o.dist_known else o.dist))
        return out[:5]


def annotate_far(frame, obs):
    img = frame.copy()
    for i, o in enumerate(obs):
        x, y, w, h = getattr(o, 'bbox', (o.px[0] - 10, o.px[1] - 10, 20, 20))
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0) if i == 0 else (0, 200, 255), 2)
        txt = f'{o.bearing:+.0f}deg' + (f' {o.dist:.1f}m' if o.dist_known else '')
        cv2.putText(img, txt, (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return img


# ============================ ВСЁ ВМЕСТЕ ============================
class DefaultVision(VisionBase):
    name = 'по умолчанию (HSV)'
    max_hz = 10.0

    def __init__(self, calib_dir, colors=None, sim=None, webcam=None, near_only=False):
        from grasp_ver_13 import TubeDetector
        from near_camera_ver_13 import NearCamera
        self.calib_dir = calib_dir
        if sim is not None:
            self.near_cam = NearCamera.from_sim(sim, calib_dir)
            self.far_cam = None if near_only else SimFarCam(sim)
        else:
            self.near_cam = NearCamera(calib_dir=calib_dir)
            far_dev = webcam
            p = os.path.join(calib_dir or '', 'far_cam.json')
            if far_dev is None and calib_dir and os.path.exists(p):
                with open(p, encoding='utf-8') as f:
                    far_dev = json.load(f).get('device')
            self.far_cam = None if near_only else WebCam(far_dev)
        self.detector = TubeDetector(colors_file=os.path.join(calib_dir, 'colors.json'), colors=colors,
                                     calib_dir=calib_dir)
        self.far_det = FarDetector(calib_dir, colors)
        self._t_near = self._t_far = 0.0
        self._far = []
        self._near_list = []
        self._near_pair = self._far_frame = None
        self._prev_small = None
        self._near_img = self._far_img = None
        self.warnings = list(getattr(self.near_cam, 'warnings', []))

    def start(self):
        self.near_cam.start()
        if self.far_cam is not None:
            self.far_cam.start()

    def stop(self):
        for c in (self.near_cam, self.far_cam):
            if c is not None:
                try:
                    c.stop()
                except Exception:
                    pass

    def status(self):
        s = f'Pi {self.near_cam.fps:4.1f} к/с'
        if self.far_cam is None:
            return s + ', веб выкл.'
        return s + (f', веб {self.far_cam.fps:4.1f} к/с' if not self.far_cam.error else f', веб: {self.far_cam.error}')

    def process(self):
        now = time.monotonic()
        pair = self.near_cam.get_pair(max_age=0.5)
        far = self.far_cam.latest() if self.far_cam is not None else None
        new_near = pair is not None and pair.t > self._t_near
        new_far = far is not None and far[0] > self._t_far
        if not new_near and not new_far:
            return None
        change = None
        if new_near:
            self._t_near = pair.t
            self._near_list = self.detector.detect(pair, self.near_cam)
            self._near_pair = pair
            small = cv2.resize(cv2.cvtColor(pair.left, cv2.COLOR_BGR2GRAY), (80, 60)).astype(np.int16)
            if self._prev_small is not None:
                change = float(np.mean(np.abs(small - self._prev_small)))
            self._prev_small = small
        if new_far:
            self._t_far = far[0]
            self._far = self.far_det.detect(far[1], far[0])
            self._far_frame = far
        near_ok = self._t_near > 0 and now - self._t_near < 1.0
        far_ok = self._t_far > 0 and now - self._t_far < 1.0
        # время результата — время кадра БЛИЖНЕЙ камеры (по нему захват понимает, что замер новый);
        # без ближней камеры — время дальней
        t = self._t_near if near_ok else self._t_far
        return VisionFrame(t, list(self._near_list) if near_ok else [], list(self._far) if far_ok else [],
                           near_ok, far_ok, change)

    def images(self):
        """Кадры с разметкой для --stream (вызывается из потока видео, не из process — экономим CPU)."""
        from grasp_ver_13 import annotate
        out = {}
        p = getattr(self, '_near_pair', None)
        if p is not None:
            out['near'] = annotate(p.left, getattr(self, '_near_list', []))
        f = getattr(self, '_far_frame', None)
        if f is not None:
            out['far'] = annotate_far(f[1], self._far)
        return out


def create_vision(calib_dir, colors=None, sim=None):
    return DefaultVision(calib_dir, colors, sim)
