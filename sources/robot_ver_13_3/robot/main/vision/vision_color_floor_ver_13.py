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

TUBE_RADIUS = 0.01          # радиус трубочки POP IT, м (Ø 2 см)
SOLIDITY_ARC = 0.78         # заполнение выпуклой оболочки ниже — пятно изогнуто (дуга, кольцо)
RING_STEP = 0.01            # шаг точек-кандидатов вдоль кольца, м (у прямой трубки — CAND_STEP = 3 см)


def smooth(a, k=5):
    """Скользящее среднее по k точкам вдоль пути."""
    if len(a) < k:
        return a
    ker = np.ones(k) / k
    pad = k // 2
    out = np.empty_like(a)
    for j in range(a.shape[1]):
        out[:, j] = np.convolve(np.pad(a[:, j], pad, mode='edge'), ker, mode='valid')
    return out


def axis_deg(d):
    """Вектор (dx, dz) на полу → угол оси −90…90° (0° — вдоль робота, + — к x)."""
    return (math.degrees(math.atan2(d[0], d[1])) + 90.0) % 180.0 - 90.0


def toward_robot(x, z, phi_deg):
    """Насколько ось трубки в точке (x, z) направлена на робота: 1 — касательная проходит через начало."""
    d = math.hypot(x, z)
    if d < 1e-6:
        return 0.0
    tx, tz = math.sin(math.radians(phi_deg)), math.cos(math.radians(phi_deg))
    return abs(-x / d * tx - z / d * tz)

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
    """Ось трубочки: направление самых длинных рёбер контура, переведённых на пол.

    Главная ось пятна в кадре (PCA) для трубки, лежащей вдоль луча зрения, даёт поперёк: при
    пологом обзоре её длина в кадре меньше ширины. На полу боковые рёбра силуэта параллельны
    оси трубки при любом ракурсе, поэтому ось берётся по длинным рёбрам контура на полу.

    phi: 0° — трубка вдоль робота (вперёд), 90° — поперёк; диапазон −90…90°.
    Возвращает (phi_deg, length_m); при ошибке (0.0, 0.0).
    """
    pts = contour.reshape(-1, 2).astype(np.float64)
    if len(pts) < 10:
        return 0.0, 0.0
    floor = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), H).reshape(-1, 2)
    if not np.isfinite(floor).all():
        return 0.0, 0.0
    curve = floor.astype(np.float32).reshape(-1, 1, 2)
    poly = cv2.approxPolyDP(curve, 0.02 * cv2.arcLength(curve, True), True).reshape(-1, 2).astype(np.float64)
    if len(poly) < 3:
        return 0.0, 0.0
    edges = np.roll(poly, -1, axis=0) - poly
    lengths = np.hypot(edges[:, 0], edges[:, 1])
    longest = float(lengths.max())
    if longest <= 0:
        return 0.0, 0.0
    keep = lengths >= 0.6 * longest
    ang = np.arctan2(edges[keep, 1], edges[keep, 0])
    w = lengths[keep] ** 2
    theta = 0.5 * math.atan2(float((w * np.sin(2 * ang)).sum()), float((w * np.cos(2 * ang)).sum()))
    d = np.array([math.cos(theta), math.sin(theta)])
    mid = poly.mean(axis=0)
    r1 = to_robot(*(mid - d * longest / 2))
    r2 = to_robot(*(mid + d * longest / 2))
    dx, dz = r2[0] - r1[0], r2[1] - r1[1]
    phi = (math.degrees(math.atan2(dx, dz)) + 90.0) % 180.0 - 90.0
    return phi, math.hypot(dx, dz) / 100.0


class ColorFloorVision(VisionBase):
    name = 'color_floor (гомография)'
    max_hz = 10.0

    def __init__(self, calib_dir, colors=None, sim=None, config=None):
        if sim is not None:
            raise ValueError('Модуль гомографии принимает кадры реальной камеры. Для проверки используйте test/run_all_ver_13.py.')
        self.cfg = cfd.load_config(config or os.path.join(DETECTOR_DIR, "detector_config_raspberry_pi.yaml"))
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
        # Проекция объектива на пол в системе гомографии (вправо от оси руки, вперёд), см — для плоскости оси трубки.
        r_cm, y_cm = self.frames.robot_to_arm(self.frames.cam_x_m, self.frames.cam_z_m)
        self.cam_ground = (y_cm, r_cm)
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

    # ---- изогнутая трубка (кольцо, дуга) ----
    @staticmethod
    def _grasp_tools():
        """Скелет пятна и путь по нему — из детектора изогнутых трубочек grasp_ver_13."""
        import sys
        from pathlib import Path
        manip = str(Path(__file__).resolve().parents[1] / 'manipulator')
        if manip not in sys.path:
            sys.path.insert(0, manip)
        import grasp_ver_13
        return grasp_ver_13

    def _floor_fn(self, y_cm):
        """Пиксель кадра → «робот» (x, z), м, на плоскости на высоте y_cm над полом (ось трубки).

        Луч камеры пересекает плоскость оси трубки раньше пола: точка на высоте y проецируется на пол
        дальше на y/h, поэтому координаты на полу сжимаются к проекции объектива в (1 − y/h) раз.
        """
        cx, cy = self.cam_ground
        k = 1.0 - y_cm / self.frames.cam_height_cm

        def floor(u, v, y=y_cm):
            if not cfd.point_in_calibrated_region((u, v), self.hull):
                return None
            p = cfd.image_to_floor((u, v), self.H)
            if p is None:
                return None
            return self.robot_point(cx + k * (p[0] - cx), cy + k * (p[1] - cy))
        return floor

    def _pixel_of(self, x, z, y_cm=0.0):
        """Точка «робот» (x, z) на высоте y_cm → пиксель кадра (обратное отображение)."""
        r_cm, y_cm_ = self.frames.robot_to_arm(x, z)
        cx, cy = self.cam_ground
        k = 1.0 - y_cm / self.frames.cam_height_cm
        if k <= 0:
            return (0, 0)
        p = cv2.perspectiveTransform(np.array([[[cx + (y_cm_ - cx) / k, cy + (r_cm - cy) / k]]], dtype=np.float64),
                                     np.linalg.inv(self.H)).reshape(2)
        return (int(round(float(p[0]))), int(round(float(p[1]))))

    def _ring_fit(self, contour, shape):
        """Кольцо, видимое сбоку: окружность по нижней кромке пятна.

        Под пологим углом дыра кольца не видна, пятно сплошное, но его нижняя кромка — ближняя дуга
        кольца, лежащая на полу: дуга радиуса R + r·tan(α/2). У прямой трубки кромка прямая, у торца
        трубки вдоль луча — дуга радиуса самой трубки. → (x, z, R), м, или None.
        """
        H, W = shape[:2]
        pts = contour.reshape(-1, 2)
        if len(pts) < 40 or pts[:, 1].max() > H - 4:      # кромка упирается в низ кадра — это не дуга
            return None
        u0, u1 = int(pts[:, 0].min()), int(pts[:, 0].max())
        if u1 - u0 < 40:
            return None
        # Пятно, обрезанное сбоку кадром, — обычное дело при подъезде: с края оставляем 12 % ширины,
        # там кромка переходит в бок силуэта и окружности не принадлежит.
        cut_l, cut_r = u0 <= 1, u1 >= W - 2
        vmax = np.full(W, -1.0)
        np.maximum.at(vmax, pts[:, 0].astype(int), pts[:, 1])
        cols = np.arange(u0, u1 + 1)
        v = vmax[u0:u1 + 1]
        keep = v >= 0
        cols, v = cols[keep], v[keep]
        n = len(cols)
        if n < 40:
            return None
        part = slice(int((0.12 if cut_l else 0.05) * n), int((0.88 if cut_r else 0.95) * n))
        floor = self._floor_fn(0.0)
        raw = [floor(u, vv) for u, vv in zip(cols[part], v[part])]
        fl = np.array([p if p is not None else (np.nan, np.nan) for p in raw], dtype=float)
        fl = fl[np.isfinite(fl).all(axis=1)]
        if len(fl) < 12:
            return None
        x, z = fl[:, 0], fl[:, 1]
        sol, *_ = np.linalg.lstsq(np.column_stack([2 * x, 2 * z, np.ones(len(x))]), x * x + z * z, rcond=None)
        r2 = sol[2] + sol[0] ** 2 + sol[1] ** 2
        if r2 <= 0:
            return None
        r_fit = math.sqrt(r2)
        resid = float(np.abs(np.hypot(x - sol[0], z - sol[1]) - r_fit).mean())
        chord = float(np.hypot(x[-1] - x[0], z[-1] - z[0]))
        sag = r_fit - math.sqrt(max(0.0, r_fit * r_fit - (chord / 2) ** 2))
        if not (0.02 <= r_fit <= 0.12) or resid > 0.008 or sag < 0.008:
            return None
        # Осевая линия: кромка — внешний силуэт трубки, смещённый к камере на r·tan(α/2).
        cam_r = self.frames.robot_to_arm(self.frames.cam_x_m, self.frames.cam_z_m)
        cx, cz = float(sol[0]), float(sol[1])
        cam_x, cam_z = self.frames.arm_to_robot(cam_r[0], cam_r[1])
        d = max(1e-3, math.hypot(cx - cam_x, cz - cam_z) - r_fit)
        alpha = math.atan2(self.frames.cam_height_cm / 100.0 - TUBE_RADIUS, d)
        return cx, cz, r_fit - TUBE_RADIUS * math.tan(alpha / 2)

    @staticmethod
    def _arc_fit(fl):
        """Окружность по точкам пути скелета. → (x, z, R, mid, lo, hi) — центр, радиус и видимая дуга
        (углы относительно mid), или None, если путь не дуга окружности."""
        x, z = fl[:, 0], fl[:, 1]
        sol, *_ = np.linalg.lstsq(np.column_stack([2 * x, 2 * z, np.ones(len(x))]), x * x + z * z, rcond=None)
        r2 = sol[2] + sol[0] ** 2 + sol[1] ** 2
        if r2 <= 0:
            return None
        cx, cz, R = float(sol[0]), float(sol[1]), math.sqrt(r2)
        if not (0.02 <= R <= 0.12) or float(np.abs(np.hypot(x - cx, z - cz) - R).mean()) > 0.004:
            return None
        ang = np.arctan2(x - cx, z - cz)
        mid = float(ang[len(ang) // 2])
        rel = (ang - mid + math.pi) % (2 * math.pi) - math.pi
        return cx, cz, R, mid, float(rel.min()), float(rel.max())

    def _ring_cands(self, cx, cz, R, arc=None):
        """Точки-кандидаты вдоль кольца с шагом RING_STEP, привязанные к точке касания — касательная к кольцу
        проходит через начало «робот». При повороте робота вокруг своего центра точка касания не меняется,
        поэтому цель не «уезжает» по кольцу. arc = (mid, lo, hi) — видимая дуга, None — всё кольцо."""
        def point(a):
            x, z = cx + R * math.sin(a), cz + R * math.cos(a)
            phi = axis_deg((math.cos(a), -math.sin(a)))
            return (x, z, phi, toward_robot(x, z, phi) - 1.5 * abs(x))
        base = math.atan2(-cx, -cz)
        off = math.acos(min(1.0, R / max(math.hypot(cx, cz), 1e-6)))
        anchor = max((base + off, base - off), key=lambda a: point(a)[3])
        if arc is None:
            n = max(12, int(round(2 * math.pi * R / RING_STEP)))
            return [point(anchor + 2 * math.pi * k / n) for k in range(n)]
        mid, lo, hi = arc
        rel = (anchor - mid + math.pi) % (2 * math.pi) - math.pi
        if not lo - 0.1 <= rel <= hi + 0.1:               # точка касания вне видимой дуги — берём лучшую видимую
            n = max(2, int(round((hi - lo) * R / RING_STEP)))
            anchor = max((mid + lo + (hi - lo) * k / n for k in range(n + 1)), key=lambda a: point(a)[3])
            rel = (anchor - mid + math.pi) % (2 * math.pi) - math.pi
        n = max(1, int(round((hi - lo) * R / RING_STEP)))
        step = (hi - lo) / n
        return [point(anchor + k * step) for k in range(-n, n + 1) if lo - 1e-6 <= rel + k * step <= hi + 1e-6]

    def _ring_obs(self, fit, rus, t, arc=None):
        """Наблюдение кольца: точки-кандидаты по осевой линии, лучшая — где касательная смотрит на робота."""
        cx, cz, R = fit
        cands = self._ring_cands(cx, cz, R, arc)
        best = max(cands, key=lambda q: q[3])
        obs = near_obs(rus, best[0], best[1], best[2], conf=0.7 if arc else 0.9,
                       px=self._pixel_of(best[0], best[1], TUBE_RADIUS * 100.0), t=t, length=2 * math.pi * R)
        obs.cands = cands
        obs.mid = (cx, cz)
        obs.bend = 360.0
        obs.width = 2 * TUBE_RADIUS
        obs.cut = arc is not None
        obs.curved = True
        obs.ring = (cx, cz, R)
        return obs

    def _is_curved(self, mask):
        """Кольцо или дуга: у пятна есть дыра, оно заметно вогнуто или его нижняя кромка — дуга окружности."""
        cnts, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        if not cnts:
            return False
        outer = [i for i in range(len(cnts)) if hier[0][i][3] < 0]
        if not outer:
            return False
        i = max(outer, key=lambda k: cv2.contourArea(cnts[k]))
        area = cv2.contourArea(cnts[i])
        if area < 200:
            return False
        holes = [cv2.contourArea(cnts[k]) for k in range(len(cnts)) if hier[0][k][3] == i]
        if holes and max(holes) > 0.08 * area:
            return True
        if area / max(1.0, cv2.contourArea(cv2.convexHull(cnts[i]))) < SOLIDITY_ARC:
            return True
        return self._ring_fit(cnts[i], mask.shape) is not None

    def _curved_obs(self, mask, rus, t):
        """Изогнутая трубка. Пятно с дырой или вогнутое — осевая линия по скелету пятна; сплошное пятно
        без дыры (кольцо, видимое сбоку) — окружность по нижней кромке. Лучшая точка — где касательная
        смотрит на робота: к кольцу подъезжают по касательной, без разворота."""
        cnts, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        if not cnts:
            return None
        outer = [i for i in range(len(cnts)) if hier[0][i][3] < 0]
        if not outer:
            return None
        i = max(outer, key=lambda k: cv2.contourArea(cnts[k]))
        area = cv2.contourArea(cnts[i])
        holes = [cv2.contourArea(cnts[k]) for k in range(len(cnts)) if hier[0][k][3] == i]
        if not (holes and max(holes) > 0.08 * area) and area / max(1.0, cv2.contourArea(cv2.convexHull(cnts[i]))) >= SOLIDITY_ARC:
            # Сплошное пятно без дыры: скелет дал бы ось эллипса, поэтому кольцо берётся по нижней кромке.
            fit = self._ring_fit(cnts[i], mask.shape)
            return self._ring_obs(fit, rus, t) if fit is not None else None
        g = self._grasp_tools()
        H, W = mask.shape[:2]
        scale = 320.0 / W
        small = cv2.resize(mask, (int(round(W * scale)), int(round(H * scale))), interpolation=cv2.INTER_AREA)
        cs, _ = cv2.findContours(small, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not cs:
            return None
        c = max(cs, key=cv2.contourArea)
        filled = np.zeros(small.shape, np.uint8)
        cv2.drawContours(filled, [c], -1, 1, -1)
        # Скелет считается по самому пятну с дырой: у кольца осевая линия — петля, а у залитого пятна — ось диска.
        path = g.longest_path(g.thin(((small > 0) & (filled > 0)).astype(np.uint8)))
        if len(path) < 6:
            return None
        pp = smooth(path / scale, 5)
        floor = self._floor_fn(TUBE_RADIUS * 100.0)
        fl = [floor(u, v) for u, v in pp]
        ok = np.array([p is not None for p in fl])
        if ok.sum() < 6:
            return None
        pp, fl = pp[ok], smooth(np.array([p for p in fl if p is not None], float), 5)
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(fl, axis=0).T))])
        if s[-1] < 2 * TUBE_RADIUS:
            return None
        # Концы видимой дуги — не концы трубки (кольцо продолжается за кадром): отступ от краёв пути 1 см.
        lo, hi = 0.01, s[-1] - 0.01
        if hi <= lo:
            lo = hi = s[-1] / 2
        cands = []
        # Концы видимой дуги — не концы трубки (кольцо продолжается за кадром): отступ от краёв пути 1 см.
        lo, hi = 0.01, s[-1] - 0.01
        if hi <= lo:
            lo = hi = s[-1] / 2
        fit = self._arc_fit(fl)
        if fit is not None:
            return self._ring_obs(fit[:3], rus, t, arc=fit[3:])
        cands = []
        for sc in (np.arange(lo, hi + 1e-6, g.CAND_STEP) if hi > lo else [lo]):
            i = int(np.argmin(np.abs(s - sc)))
            ia = int(np.argmin(np.abs(s - (sc - g.TANGENT_HALF))))
            ib = int(np.argmin(np.abs(s - (sc + g.TANGENT_HALF))))
            if ib - ia < 2:
                ia, ib = max(0, i - 2), min(len(fl) - 1, i + 2)
            phi = axis_deg(fl[ib] - fl[ia])
            score = toward_robot(fl[i][0], fl[i][1], phi) - 1.5 * abs(fl[i][0])
            cands.append((float(fl[i][0]), float(fl[i][1]), float(phi), float(score),
                          (int(pp[i][0]), int(pp[i][1]))))
        if not cands:
            return None
        best = max(cands, key=lambda q: q[3])
        cut = any(u < 6 or v < 6 or u > W - 6 or v > H - 6 for u, v in (pp[0], pp[-1]))
        obs = near_obs(rus, best[0], best[1], best[2], conf=0.7 if cut else 0.9, px=best[4], t=t,
                       length=0.0 if cut else float(s[-1]) + 2 * TUBE_RADIUS)
        obs.cands = [q[:4] for q in cands]
        obs.mid = (float(fl[len(fl) // 2][0]), float(fl[len(fl) // 2][1]))
        obs.bend = 0.0
        obs.width = 2 * TUBE_RADIUS
        obs.cut = cut
        obs.curved = True
        obs.path_px = pp.astype(np.int32)
        obs.contour = (c.reshape(-1, 2) / scale).astype(np.int32)
        return obs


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
                if self._is_curved(mask):
                    curved = self._curved_obs(mask, rus, t)
                    if curved is not None:
                        obs.append(curved)
                    else:
                        self.stabilizers[name].miss()
                    items.append((name, mask, None, None,
                                  'изогнутая трубка' if curved is not None else 'нет осевой линии'))
                    continue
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


def create_vision(calib_dir, colors=None, sim=None, config=None):
    return ColorFloorVision(calib_dir, colors, sim, config)
