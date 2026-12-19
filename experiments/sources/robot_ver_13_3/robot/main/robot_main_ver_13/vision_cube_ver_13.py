#!/usr/bin/env python3
"""
vision_cube_ver_13.py — зрение АЛГОРИТМА ПОЛЬЗОВАТЕЛЯ: фиолетовый кубик 1×1×1 см,
расстояние width-методом (подобные треугольники).

Договор — vision_api_ver_13.py. Заменяет штатный поиск трубочек на ближней камере:
  HSV-маска [130,60,40]…[168,255,255] (замер 21.11.2026) → наибольшее пятно →
  дистанция до передней грани D = fx·W/w_px, fx = 1650 px @1280×960
  (замер пользователя 21.11.2026; в кадре 640×480 — 825 px, пересчёт автоматический).
Дальняя веб-камера: то же цветовое пятно → пеленг (без дистанции).

Запуск:  python3 robot_main_ver_13.py --vision vision_cube_ver_13
Условия точности:
  • кубик ГРАНЬЮ к камере — поворот добавляет боковую грань в ширину пятна
    и занижает дистанцию до ~20%;
  • слепая зона: ближе ~15 см кубик не виден (H=7.5 см, pitch=10°, fy=1650);
  • координата z в системе «робот» = вынос камеры (CAM_AHEAD_M = 32 см) + дистанция.
"""
import math
import time

import cv2
import numpy as np

from robot_common_ver_13 import CAM_AHEAD_M
from vision_api_ver_13 import VisionBase, VisionFrame, near_obs

# ---------- параметры (детектор_config.yaml робота; калибровка 21.11.2026) ----------
# fx откалиброван НА ЖИВОМ КОНВЕЙЕРЕ NearCamera: кубик на ~20 см читался 22.9
# при fx=1650 (пятно 38 px) -> fx = 20·(38−2) = 720 @640 = 1440 @1280×960.
# Файл конфига читается при старте: значение fx меняется на роботе правкой
# ~/cube_detector/detector_config.yaml без пересборки модуля.
COLOR_LO = (130, 60, 40)
COLOR_HI = (168, 255, 255)
FX_DEFAULT = 1440.0          # фокусное, px кадра шириной CALIB_W (если конфиг недоступен)
CALIB_W, CALIB_H = 1280, 960
CUBE_W_M = 0.01              # ребро кубика, м
CUBE_DEPTH_M = 0.01
EDGE_BIAS_PX = 1.0           # маска «толще» объекта с каждой стороны, px
MIN_AREA_PX = 60
MIN_FILL = 0.55
MIN_D_CM, MAX_D_CM = 8.0, 60.0
COLOR_NAME = 'фиолетовый'    # имя цели; при --color берётся первый запрошенный цвет
CFG_PATH = '/home/pi/cube_detector/detector_config.yaml'


def _load_fx(path=CFG_PATH):
    """fx из конфига бортового детектора (секция intrinsics); нет файла — дефолт."""
    try:
        import yaml
        with open(path, encoding='utf-8') as f:
            fx = float(yaml.safe_load(f)['intrinsics']['fx'])
        return fx, fx * CALIB_H / float(CALIB_W)
    except Exception as e:
        print(f'[vision_cube] конфиг {path} не читался ({e}) — fx по умолчанию {FX_DEFAULT}')
        return FX_DEFAULT, FX_DEFAULT * CALIB_H / float(CALIB_W)


def _annotate(frame, obs_list):
    """Кадр с рамкой и подписью дистанции — для --stream (виден в пульте)."""
    img = frame.copy()
    for o in obs_list:
        x, y, w, h = getattr(o, 'bbox', (0, 0, 0, 0))
        if not (w and h):
            continue
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
        d_cm = (o.z - CAM_AHEAD_M) * 100.0 - 0.5   # до передней грани (центр − глубина/2)
        txt = f'{o.color} {d_cm:.1f} cm'
        cv2.putText(img, txt, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, txt, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return img


class CubeVision(VisionBase):
    name = 'кубик: width-метод (алгоритм пользователя)'
    max_hz = 10.0               # Pi 3 B+ греется

    def __init__(self, calib_dir, colors=None, sim=None, near_only=False):
        from near_camera_ver_13 import NearCamera
        self.calib_dir, self.colors_param, self.sim = calib_dir, colors, sim
        self.fx_calib, self.fy_calib = _load_fx()
        if sim is not None:
            self.near_cam = NearCamera.from_sim(sim, calib_dir)
        else:
            self.near_cam = NearCamera(calib_dir=calib_dir)
        self.far_cam = None
        self.far_det = None
        if not near_only:
            if sim is not None:
                from vision_default_ver_13 import SimFarCam
                self.far_cam = SimFarCam(sim)
            else:
                from vision_default_ver_13 import WebCam
                self.far_cam = WebCam()
            from vision_default_ver_13 import FarDetector
            self.far_det = FarDetector(calib_dir, [COLOR_NAME])
            # дальняя камера ищет то же пятно пользователя (пеленг, без дистанции)
            self.far_det.ranges[COLOR_NAME] = [[list(COLOR_LO), list(COLOR_HI)]]
            self.far_det.colors = [COLOR_NAME]
        self.color_name = colors[0] if colors else COLOR_NAME
        self._t_near = self._t_far = 0.0
        self._near, self._far = [], []
        self._near_pair = self._far_frame = None
        self._near_img = None
        self._prev_small = None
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
        return f'кубик width-метод: fx {self.fx_calib:.0f}@{CALIB_W}, Pi {self.near_cam.fps:4.1f} к/с'

    # ================= АЛГОРИТМ ПОЛЬЗОВАТЕЛЯ =================
    def detect_cube(self, frame, t):
        """BGR-кадр → [near_obs]: маска цвета → наибольшее пятно → D = fx·W/w_px."""
        H, W = frame.shape[:2]
        fx = self.fx_calib * W / float(CALIB_W)     # фокус под фактическую ширину кадра
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(COLOR_LO, np.uint8), np.array(COLOR_HI, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best, best_area = None, 0.0
        for c in cnts:
            area = cv2.contourArea(c)
            if area < MIN_AREA_PX:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if area / float(w * h) < MIN_FILL:
                continue
            if not (0.5 <= h / float(w) <= 3.5):
                continue
            if x <= 0 or y <= 0 or x + w >= W or y + h >= H:   # касается края — дистанция неверна
                continue
            if area > best_area:
                best, best_area = (x, y, w, h), area
        if best is None:
            return []
        x, y, w, h = best
        w_corr = max(1.0, w - 2.0 * EDGE_BIAS_PX)
        d_cm = fx * (CUBE_W_M * 100.0) / w_corr       # width-метод: D = fx·W/w
        if not (MIN_D_CM <= d_cm <= MAX_D_CM):
            return []
        u_c, v_c = x + w / 2.0, y + h / 2.0
        x_cm = (u_c - W / 2.0) / fx * d_cm            # вбок от оси камеры, см
        z_m = CAM_AHEAD_M + (d_cm + CUBE_DEPTH_M * 100.0 / 2.0) / 100.0
        o = near_obs(self.color_name, x_cm / 100.0, z_m, 0.0,
                     conf=min(1.0, best_area / 700.0), px=(int(u_c), int(v_c)), t=t)
        o.bbox = (int(x), int(y), int(w), int(h))
        return [o]

    # ================= договор vision_api =================
    def find_near(self, frame, t):
        self._near_img = frame
        self._near = self.detect_cube(frame, t)
        return self._near

    def find_far(self, frame, t):
        self._far_frame = (t, frame)
        self._far = self.far_det.detect(frame, t) if self.far_det is not None else []
        return self._far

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
            self._near = self.find_near(pair.left, pair.t)
            small = cv2.resize(cv2.cvtColor(pair.left, cv2.COLOR_BGR2GRAY), (80, 60)).astype(np.int16)
            if self._prev_small is not None:
                change = float(np.mean(np.abs(small - self._prev_small)))
            self._prev_small = small
        if new_far:
            self._t_far = far[0]
            self._far = self.find_far(far[1], far[0])
        near_ok = self._t_near > 0 and now - self._t_near < 1.0
        far_ok = self._t_far > 0 and now - self._t_far < 1.0
        t = self._t_near if near_ok else self._t_far
        return VisionFrame(t, list(self._near) if near_ok else [], list(self._far) if far_ok else [],
                           near_ok, far_ok, change)

    def images(self):
        """Кадры с разметкой для --stream (вызывается из потока видео)."""
        out = {}
        if self._near_img is not None:
            out['near'] = _annotate(self._near_img, self._near)
        f = getattr(self, '_far_frame', None)
        if f is not None and self._far:
            from vision_default_ver_13 import annotate_far
            out['far'] = annotate_far(f[1], self._far)
        return out


def create_vision(calib_dir, colors=None, sim=None):
    return CubeVision(calib_dir, colors, sim)
