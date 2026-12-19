#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vision_color_floor_ver_13.py — зрение «трубочки на полу» по гомографии (проект color_floor_robot_v2).

Работает по договору vision_api_ver_13.py и подключается ключом:
    python3 robot_main_ver_13.py --vision vision_color_floor_ver_13 [--stream]

Штатный профиль использует калибровку объектива и гомографию пола из color_floor_robot_v2 (12 меток, RMS 0.57 см):
  • Pi Camera 1280×960, поворот 180° (как при калибровке — камеру не двигать!);
  • контактная точка — нижняя кромка цветового пятна; дисторсия исправляется по
    camera_intrinsics_raspberry_pi.json;
  • координаты: X — вправо от ОСИ МАНИПУЛЯТОРА, Y — вперёд (см, из калибровки),
    затем перенос в систему «робот» (центр поворота) по монтажу из frames.json;
  • ось трубочки phi: PCA главной оси контура, концы через гомографию, 0° — вдоль робота.

Дальней камеры нет: far всегда пуст, far_ok=False (этап «Подход» по дальней камере
не работает — только ближняя зона калибровки, Y примерно 0.31–0.61 м вперёд).
"""
import math
import os
import sys
import threading
import time

import cv2
import numpy as np

from pathlib import Path
from frames_ver_13 import Frames

DETECTOR_DIR = str(Path(__file__).resolve().parents[3] / "color_floor_robot_v2")
if DETECTOR_DIR not in sys.path:
    sys.path.insert(0, DETECTOR_DIR)

import color_floor_detector as cfd  # noqa: E402

from vision_api_ver_13 import VisionBase, VisionFrame, near_obs  # noqa: E402

# Ключи color_settings.json -> имена цветов по договору (как в colors.json)
COLOR_NAMES = {
    "RED": "красный",
    "BLUE": "синий",
    "GREEN": "зелёный",
    "PINK": "розовый",
    "PURPLE": "фиолетовый",
    "YELLOW": "жёлтый",
}


class PiCam:
    """Один владелец CSI. Исходный BGR-кадр и его ориентированная версия сняты одновременно."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.error, self.fps = '', 0.0
        self.stop_event = threading.Event()
        self.thread = None
        self.last = None

    def start(self):
        if self.thread is None:
            self.stop_event.clear()
            self.thread = threading.Thread(target=self._loop, daemon=True)
            self.thread.start()

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join()
            self.thread = None
        self.last = None

    def _loop(self):
        while not self.stop_event.is_set():
            source = None
            try:
                source = cfd.CameraSource(self.cfg)
                count, start = 0, time.monotonic()
                while not self.stop_event.is_set():
                    raw = source.read_raw()
                    now = time.monotonic()
                    if raw is None:
                        raise RuntimeError('камера перестала отдавать кадры')
                    self.last = (now, source.orient(raw), raw)
                    self.error = ''
                    count += 1
                    if now - start >= 1:
                        self.fps, count, start = count / (now-start), 0, now
            except Exception as exc:
                self.error = str(exc)
                self.last, self.fps = None, 0.0
            finally:
                if source is not None:
                    source.close()
            self.stop_event.wait(1.0)

    def latest(self):
        item = self.last
        return item if item and time.monotonic() - item[0] <= 0.75 else None


def tube_axis(contour, H, to_robot):
    """Ось трубочки: PCA главной оси контура; концы через гомографию -> угол phi и длина.

    phi: 0° — трубка вдоль робота (вперёд), 90° — поперёк; диапазон −90…90°.
    Возвращает (phi_deg, length_m); при ошибке (0.0, 0.0).
    """
    pts = contour.reshape(-1, 2).astype(np.float64)
    if len(pts) < 10:
        return 0.0, 0.0
    mean = pts.mean(axis=0)
    try:
        cov = np.cov((pts - mean).T)
        vals, vecs = np.linalg.eigh(cov)
        v = vecs[:, int(np.argmax(vals))]
    except Exception:
        return 0.0, 0.0
    half = 2.0 * math.sqrt(max(float(vals.max()), 1e-9))
    p1 = mean - v * half
    p2 = mean + v * half
    f1 = cfd.image_to_floor(p1, H)
    f2 = cfd.image_to_floor(p2, H)
    if f1 is None or f2 is None:
        return 0.0, 0.0
    r1 = to_robot(*f1)
    r2 = to_robot(*f2)
    dx, dz = r2[0] - r1[0], r2[1] - r1[1]
    phi = math.degrees(math.atan2(dx, dz))
    phi = (phi + 90.0) % 180.0 - 90.0
    return phi, math.hypot(dx, dz) / 100.0


class ColorFloorVision(VisionBase):
    name = 'color_floor (гомография)'
    max_hz = 10.0

    def __init__(self, calib_dir, colors=None, sim=None):
        if sim is not None:
            raise ValueError('Модуль гомографии принимает кадры реальной камеры. Для проверки используйте test/run_all_ver_13.py.')
        self.cfg = cfd.load_config(os.path.join(DETECTOR_DIR, "detector_config_raspberry_pi.yaml"))
        self.ranges = cfd.load_color_settings(os.path.join(DETECTOR_DIR, "color_settings.json"))
        self.cam = PiCam(self.cfg)
        self.frames = Frames.load(calib_dir)
        self.filter_rus = list(colors) if colors else None   # --color у robot_main
        self.stabilizers = {n: cfd.CoordinateStabilizer(self.cfg["stabilization"])
                            for n in self.ranges}
        w, h = (int(self.cfg["camera"][k]) for k in ("width", "height"))
        self.size = (w, h)
        self.H, K, dist, meta = cfd.load_calibration(self.cfg, w, h)
        points = np.asarray(meta['image_points_px'], dtype=np.float32).reshape(-1, 1, 2)
        self.hull = cv2.convexHull(points)
        if cv2.contourArea(self.hull) <= 0:
            raise ValueError('Метки пола вырождены')
        self.floor_hull = cv2.perspectiveTransform(self.hull, self.H)
        self.maps = (cv2.initUndistortRectifyMap(K, dist, None, K, self.size, cv2.CV_16SC2)
                     if meta.get('undistorted') else None)
        self._t = 0.0
        self._snapshot = None
        self.error = ''
        self.warnings = [] if self.frames.calibrated else ['frames.json отсутствует или не измерен: начало гомографии принято за центр робота']

    # ---- VisionBase ----
    def start(self):
        self.cam.start()

    def stop(self):
        self.cam.stop()

    def status(self):
        return self.cam.error or self.error or f'Pi {self.cam.fps:.1f} к/с, гомография'

    def robot_point(self, x_cm, y_cm):
        if self.frames.calibrated:
            return self.frames.arm_to_robot(y_cm, x_cm)
        return x_cm / 100, y_cm / 100

    def floor_visible(self, x, z):
        if self.frames.calibrated:
            y_cm, x_cm = self.frames.robot_to_arm(x, z)
        else:
            x_cm, y_cm = 100*x, 100*z
        cfg = self.cfg['robot_frame']
        dx, dy = x_cm - cfg.get('offset_x_cm', 0), y_cm - cfg.get('offset_y_cm', 0)
        angle = math.radians(cfg.get('yaw_deg', 0))
        c, s = math.cos(angle), math.sin(angle)
        point = (c*dx + s*dy, -s*dx + c*dy)
        return cv2.pointPolygonTest(self.floor_hull, point, False) >= 0

    def raw_frame(self):
        last = self.cam.latest()
        return last[2] if last is not None else None

    def process(self):
        last = self.cam.latest()
        if last is None:
            self._snapshot = None
            for stabilizer in self.stabilizers.values():
                stabilizer.miss()
            return VisionFrame(time.monotonic(), [], [], False, False)
        t, frame, _ = last
        if t <= self._t:
            return None
        self._t = t
        try:
            if frame.shape[1::-1] != self.size:
                raise ValueError(f'Размер кадра {frame.shape[1::-1]}, калибровка {self.size}')
            work = cv2.remap(frame, *self.maps, cv2.INTER_LINEAR) if self.maps is not None else frame
            dc = self.cfg["detection"]
            rcfg = self.cfg["robot_frame"]
            to_robot = lambda a, b: cfd.to_robot_frame(a, b, rcfg)  # noqa: E731
            hsv = cfd.prepare_hsv(work, dc)
            obs, items = [], []
            for name, ranges in self.ranges.items():
                rus = COLOR_NAMES.get(name, name)
                if self.filter_rus is not None and rus not in self.filter_rus:
                    continue
                mask = cfd.mask_from_hsv(hsv, ranges, dc)
                target, note = cfd.find_target(mask, dc, self.hull)
                res = None
                if target is not None:
                    res = cfd.build_result(target, work.shape, self.H, self.hull, dc,
                                           rcfg, self.stabilizers[name], t)
                if res is None:
                    self.stabilizers[name].miss()
                elif res['filter_accepted']:
                    x_m, z_m = self.robot_point(res['x_cm'], res['y_cm'])
                    phi, length = tube_axis(target["contour"], self.H, to_robot)
                    if self.frames.calibrated:
                        phi = (phi + self.frames.arm_yaw_deg + 90) % 180 - 90
                    conf = 0.9 if res.get("stable") else 0.6
                    obs.append(near_obs(rus, x_m, z_m, phi, conf=conf,
                                        px=res["contact_px"], t=t, length=length))
                items.append((name, mask, target, res, note))
            # по договору ближайшая — первая
            obs.sort(key=lambda o: o.dist)
            self._snapshot = (t, work, items, obs)
            self.error = ''
            return VisionFrame(t, obs, [], True, False)
        except Exception as exc:
            self.error = str(exc)
            self._snapshot = None
            return VisionFrame(t, [], [], False, False)

    def images(self):
        snap = self._snapshot
        if snap is None or time.monotonic() - snap[0] > 1:
            return {}
        return {"near": cfd.draw_overlay(snap[1], snap[2], self.cfg["detection"])}


def create_vision(calib_dir, colors=None, sim=None):
    return ColorFloorVision(calib_dir, colors, sim)
