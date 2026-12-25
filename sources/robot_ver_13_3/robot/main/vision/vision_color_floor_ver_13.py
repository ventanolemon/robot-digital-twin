#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vision_color_floor_ver_13.py — зрение «трубочки на полу» по гомографии (проект color_floor_robot_v2).

Работает по договору vision_api_ver_13.py и подключается ключом:
    python3 robot_main_ver_13.py --vision vision_color_floor_ver_13 [--stream]

Штатный профиль использует калибровку объектива и гомографию пола из color_floor_robot_v2:
  • Pi Camera 1280×960, поворот 180° (как при калибровке — камеру не двигать!);
  • контактная точка — нижняя кромка цветового пятна; дисторсия исправляется по
    camera_intrinsics_raspberry_pi.json;
  • координаты: X — вправо от ОСИ МАНИПУЛЯТОРА, Y — вперёд (см, из калибровки),
    затем перенос в систему «робот» (центр поворота) по монтажу из frames.json;
  • ось трубочки phi: PCA главной оси контура, концы через гомографию, 0° — вдоль робота.

Координаты выдаются в пределах разметки активного профиля. Дальней камеры нет.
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


def sheet_camera(meta, K):
    """Camera centre in the floor sheet's axes, cm. Never marks the arm calibrated."""
    if K is None or not meta.get('undistorted'):
        return None
    xy = np.asarray(meta.get('floor_points_cm', []), dtype=float)
    uv = np.asarray(meta['image_points_px'], dtype=float)
    if len(xy) < 6 or xy.shape != uv.shape or xy.shape[1:] != (2,):
        return None
    if not np.isfinite(xy).all() or not np.isfinite(uv).all():
        return None
    xyz = np.column_stack((xy, np.zeros(len(xy))))
    try:
        ok, rot, tr = cv2.solvePnP(xyz, uv, K, None)
        if not ok:
            return None
        projected = cv2.projectPoints(xyz, rot, tr, K, None)[0].reshape(-1, 2)
        rotation = cv2.Rodrigues(rot)[0]
    except cv2.error:
        return None
    center = (-rotation.T @ tr).ravel()
    rms = np.sqrt(np.mean(np.sum((projected - uv)**2, axis=1)))
    if not (np.isfinite(center).all() and 3 < center[2] < 60 and
            np.all(xyz @ rotation[2] + tr[2] > 0) and rms < .015 * meta['image_width']):
        return None
    return center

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
        if config:
            # A portable camera profile can live outside the Pi detector directory.
            for key in ('intrinsics_file', 'floor_file'):
                path = os.path.join(os.path.dirname(os.path.abspath(config)), self.cfg['calibration'][key])
                if os.path.isfile(path):
                    self.cfg['calibration'][key] = path
            mount = self.cfg.get('mount') or {}
            # The Pi detector profile can contain a reference height alone.
            if 'height_cm' in mount and 'pitch_deg' in mount:
                self.frames.cam_height_cm = float(mount['height_cm'])
                self.frames.cam_pitch_deg = float(mount['pitch_deg'])
                self.frames.mount_from = os.path.basename(config)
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
        self.axis_height = self.frames.cam_height_cm
        self.cam_ground = (0., 0.)
        self.sheet_pose = None
        if self.frames.calibrated:
            r_cm, y_cm = self.frames.robot_to_arm(self.frames.cam_x_m, self.frames.cam_z_m)
            self.cam_ground = (y_cm, r_cm)
        else:
            # Without frames.json, do not use the legacy arm's 5 cm lateral offset.
            self.sheet_pose = sheet_camera(meta, K)
            if self.sheet_pose is not None:
                x, y, self.axis_height = self.sheet_pose
                self.cam_ground = cfd.to_robot_frame(x, y, self.cfg['robot_frame'])
        self.inverse_H = np.linalg.inv(self.H)
        self._last_rim = {}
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
        point = self._sheet_xy(x, z)
        return cv2.pointPolygonTest(self.floor_hull, point, False) >= 0

    def _sheet_xy(self, x, z, height_cm=0.0):
        if self.frames.calibrated:
            y_cm, x_cm = self.frames.robot_to_arm(x, z)
        else:
            x_cm, y_cm = 100*x, 100*z
        cx, cy = self.cam_ground
        k = 1 - height_cm / self.axis_height
        x_cm, y_cm = cx + (x_cm-cx)/k, cy + (y_cm-cy)/k
        cfg = self.cfg['robot_frame']
        dx, dy = x_cm - cfg.get('offset_x_cm', 0), y_cm - cfg.get('offset_y_cm', 0)
        angle = math.radians(cfg.get('yaw_deg', 0))
        c, s = math.cos(angle), math.sin(angle)
        return (c*dx + s*dy, -s*dx + c*dy)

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
        k = 1.0 - y_cm / self.axis_height

        def floor(u, v, y=y_cm):
            if not cfd.point_in_calibrated_region((u, v), self.hull):
                return None
            p = cfd.image_to_floor((u, v), self.H)
            if p is None:
                return None
            a, b = cfd.to_robot_frame(*p, self.cfg['robot_frame'])
            return self.robot_point(cx + k * (a - cx), cy + k * (b - cy))
        return floor

    def _pixel_of(self, x, z, y_cm=0.0):
        """Точка «робот» (x, z) на высоте y_cm → пиксель кадра (обратное отображение)."""
        if y_cm >= self.axis_height:
            return (-1, -1)
        point = self._sheet_xy(x, z, y_cm)
        p = cv2.perspectiveTransform(np.array([[point]], dtype=np.float64), self.inverse_H).reshape(2)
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
        cx, cz = float(sol[0]), float(sol[1])
        cam_x, cam_z = self.robot_point(*self.cam_ground)
        d = max(1e-3, math.hypot(cx - cam_x, cz - cam_z) - r_fit)
        alpha = math.atan2(self.axis_height / 100.0 - TUBE_RADIUS, d)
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

    def _supported(self, px, mask):
        u, v = px
        return (0 <= u < mask.shape[1] and 0 <= v < mask.shape[0] and
                mask[v, u] != 0 and cfd.point_in_calibrated_region(px, self.hull))

    def _closed_obs(self, mask, hole, rus, t):
        """Ось по обеим кромкам кольца. Сжатое кольцо может быть овальным."""
        path = cfd.ring_axis(mask, hole)
        if path is None:
            return None
        floor = self._floor_fn(TUBE_RADIUS * 100)
        points = [floor(u, v) for u, v in path]
        if any(p is None for p in points):
            return None  # только видимая часть дуги — отдельный алгоритм ниже
        px = np.rint(path).astype(np.int32)
        if self.cfg['detection'].get('point_partial_left') and not mask[px[:, 1], px[:, 0]].all():
            # При перекрытии губкой прорезь в маске может то исчезать, то
            # возникать. Сглаженная ось проходит по фону даже в «замкнутом» кадре.
            return None
        fl = np.asarray(points)
        length = float(np.linalg.norm(np.roll(fl, 1, axis=0) - fl, axis=1).sum())
        if length < .05:
            return None
        tangents = np.roll(fl, -5, axis=0) - np.roll(fl, 5, axis=0)
        cands = []
        for (x, z), direction, pixel in zip(fl, tangents, px):
            uv = tuple(map(int, pixel))
            if not self._supported(uv, mask):
                continue
            phi = axis_deg(direction)
            score = toward_robot(x, z, phi) - 1.5 * abs(x)
            cands.append((float(x), float(z), phi, score, uv))
        if not cands:
            return None
        # Равнозначные касательные по разные стороны кольца. Сохраняем сторону,
        # пока она видна и даёт почти ту же оценку, что и лучшая текущая точка.
        best = max(cands, key=lambda p: p[3])
        previous = self._last_rim.get(rus)
        if previous and 0 < t - previous[0] < .75:
            close = [p for p in cands if best[3] - p[3] < .02 and
                     math.hypot(p[0]-previous[1], p[1]-previous[2]) < .008]
            if close:
                best = min(close, key=lambda p: math.hypot(p[0]-previous[1], p[1]-previous[2]))
        self._last_rim[rus] = (t, best[0], best[1])
        obs = near_obs(rus, *best[:3], conf=.9, px=best[4], t=t, length=length)
        step = max(1, round(RING_STEP * len(cands) / length))
        obs.cands = [best[:4]] + [p[:4] for p in cands[::step] if p != best]
        obs.mid = tuple(map(float, (fl.max(axis=0) + fl.min(axis=0)) / 2))
        obs.ring = (*obs.mid, length / (2 * math.pi))
        obs.bend, obs.width, obs.cut, obs.curved = 360., 2*TUBE_RADIUS, False, True
        obs.path_px, obs.closed = px, True
        return obs

    def _ring_obs(self, fit, rus, t, mask, arc=None):
        """Оставить только видимые участки аппроксимированной окружности."""
        cx, cz, R = fit
        cands = [q for q in self._ring_cands(cx, cz, R, arc)
                 if self._supported(self._pixel_of(q[0], q[1], TUBE_RADIUS*100), mask)]
        if not cands:
            return None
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

    def _curved_obs(self, mask, rus, t):
        """Return (curved, observation). Never use a failed arc as a straight grasp."""
        cnts, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
        outer = [i for i in range(len(cnts)) if hier[0][i][3] < 0]
        if not outer:
            return False, None
        i = max(outer, key=lambda k: cv2.contourArea(cnts[k]))
        area = cv2.contourArea(cnts[i])
        dc = self.cfg['detection']
        if area < max(200, dc.get('min_area_px', 60)) or (dc.get('max_area_px') and area > dc['max_area_px']):
            return False, None
        components = sum(cv2.contourArea(cnts[k]) >= max(200, dc.get('min_area_px', 60))
                         for k in outer)
        holes = [cnts[k] for k in range(len(cnts)) if hier[0][k][3] == i]
        hole = max(holes, key=cv2.contourArea, default=None)
        if hole is not None and cv2.contourArea(hole) > .06 * area:
            ring = self._closed_obs(mask, hole, rus, t)
            if ring is not None:
                ring.contour = cnts[i]
                ring.components = components
                return True, ring
        elif area / max(1.0, cv2.contourArea(cv2.convexHull(cnts[i]))) >= SOLIDITY_ARC:
            fit = self._ring_fit(cnts[i], mask.shape)
            if fit is None:
                return False, None
            obs = self._ring_obs(fit, rus, t, mask)
            if obs is not None:
                obs.contour = cnts[i]
                obs.components = components
            return True, obs
        if dc.get('point_partial_left'):
            obs = self._visible_left_band(mask, cnts[i], rus, t)
            # Губка иногда отсекает целую дугу. При двух пятнах отдельно
            # проверяем, относятся ли они к одному и тому же ободу.
            if obs is None and components == 2 and hole is None:
                j = max((k for k in outer if k != i), key=lambda k: cv2.contourArea(cnts[k]))
                if hier[0][j][2] < 0:
                    obs = self._split_rim(mask, cnts[i], cnts[j], rus, t)
                    if obs is not None:
                        components = 1
        else:
            obs = self._partial_obs(mask, rus, t, hole is not None and cv2.contourArea(hole) > .06 * area)
        if obs is not None:
            obs.components = components
        return True, obs

    def _split_rim(self, mask, large, small, rus, t):
        """Точка на видимой основной дуге. Маску через перекрытие не достраиваем."""
        x, y, w, h = cv2.boundingRect(large)
        a, b, sw, sh = cv2.boundingRect(small)
        margin = .05 * min(w, h)
        if (not .04 <= cv2.contourArea(small)/cv2.contourArea(large) <= .35
                or a < x-margin or a+sw > x+w+margin or b < y-margin or b+sh > y+h+margin):
            return None
        # Определяем окружность исключительно по большой дуге.
        main = np.zeros_like(mask)
        cv2.drawContours(main, [large], -1, 255, -1)
        obs = self._partial_obs(main, rus, t, False)
        if obs is None or getattr(obs, 'ring', None) is None or not self._supported(obs.px, mask):
            return None
        # Подтверждение по цвету малой дуги хотя бы на 35° подряд.
        cx, cz, radius = obs.ring
        sequence = 0
        for deg in range(0, 395, 5):
            angle = math.radians(deg)
            p = self._pixel_of(cx + radius*math.cos(angle), cz + radius*math.sin(angle), TUBE_RADIUS*100)
            if self._supported(p, mask) and cv2.pointPolygonTest(small, tuple(map(float, p)), False) > 0:
                sequence += 1
                if sequence >= 8:
                    obs.cut = True
                    return obs
            else:
                sequence = 0
        return None

    def _visible_left_band(self, mask, contour, rus, t):
        """Точечный режим. Измерить середины видимой полосы без достройки кольца."""
        x, y, w, h = cv2.boundingRect(contour)
        v, half = y + h // 2, h // 16
        if half < 4 or x == 0 or x + w >= mask.shape[1]:
            return None
        # По обе стороны отверстия нужны две отдельные широкие полосы.
        # Проверяем серию строк, чтобы не взять блик или одиночный зубец.
        rows = mask[v-half:v+half+1, x:x+w] > 0
        edges = np.diff(np.pad(rows, ((0, 0), (1, 1))), axis=1)
        valid = np.flatnonzero(edges.sum(axis=1) == 4)
        if len(valid) < .8 * len(rows) or half not in valid:
            return None
        a, b, c, d = np.nonzero(edges[valid])[1].reshape(-1, 4).T
        if min((b-a).min(), (d-c).min()) < w * .10 or (c-b).min() < w * .08:
            return None
        mid = x + (a+b-1) / 2.
        slope, center = np.polyfit(valid-half, mid, 1)
        if np.max(np.abs(mid - (center + slope*(valid-half)))) > w * .03:
            return None
        offsets = np.arange(-half, half+1)
        path = np.column_stack((np.rint(center + slope*offsets), v + offsets)).astype(np.int32)
        if not mask[path[:, 1], path[:, 0]].all():
            return None
        floor = self._floor_fn(TUBE_RADIUS * 100)
        start, point, end = (floor(*path[k]) for k in (0, half, -1))
        if start is None or point is None or end is None:
            return None
        phi = axis_deg(np.subtract(start, end))
        obs = near_obs(rus, *point, phi, conf=.7, px=path[half], t=t)
        obs.path_px, obs.contour = path, contour
        obs.curved, obs.cut, obs.closed = True, True, False
        obs.cands = [(*point, phi, toward_robot(*point, phi))]
        return obs

    def _partial_obs(self, mask, rus, t, loop):
        g = self._grasp_tools()
        H, W = mask.shape[:2]
        scale = min(1.0, 180.0 / W)
        small = cv2.resize(mask, (int(round(W * scale)), int(round(H * scale))), interpolation=cv2.INTER_AREA)
        cs, _ = cv2.findContours(small, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not cs:
            return None
        c = max(cs, key=cv2.contourArea)
        filled = np.zeros(small.shape, np.uint8)
        cv2.drawContours(filled, [c], -1, 1, -1)
        # Скелет считается по самому пятну с дырой: у кольца осевая линия — петля, а у залитого пятна — ось диска.
        skel = g.thin(((small > 0) & (filled > 0)).astype(np.uint8))
        floor = self._floor_fn(TUBE_RADIUS * 100.0)
        if loop:
            # У петли диаметр графа охватывает только половину обода, иногда
            # целиком за границей калибровки. Для подгонки нужны обе половины.
            pixels = (np.column_stack(np.nonzero(skel)[::-1]) + .5) / scale - .5
            visible = np.array([q for p in pixels if (q := floor(*p)) is not None])
            if len(visible) >= 12:
                fit = self._arc_fit(visible)
                if fit is not None:
                    obs = self._ring_obs(fit[:3], rus, t, mask)
                    if obs is not None:
                        obs.cut, obs.conf = True, .7
                        obs.contour = (c.reshape(-1, 2) / scale).astype(np.int32)
                        return obs
        path = g.longest_path(skel)
        if len(path) < 6:
            return None
        pp = smooth((path + .5) / scale - .5, 5)
        fl = [floor(u, v) for u, v in pp]
        ok = np.array([p is not None for p in fl])
        # Не соединять два участка через разрыв за границей калибровки.
        spans = np.flatnonzero(np.diff(np.r_[False, ok, False])).reshape(-1, 2)
        if not len(spans):
            return None
        start, end = max(spans, key=lambda ab: ab[1]-ab[0])
        if end - start < 6:
            return None
        pp, fl = pp[start:end], smooth(np.asarray(fl[start:end], float), 5)
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(fl, axis=0).T))])
        if s[-1] < 2 * TUBE_RADIUS:
            return None
        lo, hi = .01, s[-1] - .01
        fit = self._arc_fit(fl)
        if fit is not None:
            obs = self._ring_obs(fit[:3], rus, t, mask, arc=fit[3:])
            if obs is not None:
                obs.contour = (c.reshape(-1, 2) / scale).astype(np.int32)
                obs.path_px = pp.astype(np.int32)
                return obs
        cands = []
        for sc in (np.arange(lo, hi + 1e-6, RING_STEP) if hi > lo else [lo]):
            i = int(np.argmin(np.abs(s - sc)))
            ia = int(np.argmin(np.abs(s - (sc - g.TANGENT_HALF))))
            ib = int(np.argmin(np.abs(s - (sc + g.TANGENT_HALF))))
            if ib - ia < 2:
                ia, ib = max(0, i - 2), min(len(fl) - 1, i + 2)
            phi = axis_deg(fl[ib] - fl[ia])
            score = toward_robot(fl[i][0], fl[i][1], phi) - 1.5 * abs(fl[i][0])
            uv = self._pixel_of(*fl[i], TUBE_RADIUS * 100)
            if self._supported(uv, mask):
                cands.append((float(fl[i][0]), float(fl[i][1]), float(phi), float(score), uv))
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
                is_curve, curved = self._curved_obs(mask, rus, t)
                if not getattr(curved, 'closed', False):
                    self._last_rim.pop(rus, None)
                if is_curve:
                    self.stabilizers[name].miss()
                    if curved is not None:
                        obs.append(curved)
                        contour = curved.contour
                        target = dict(contour=contour, bbox=cv2.boundingRect(contour))
                        if hasattr(curved, 'path_px'):
                            target.update(axis=curved.path_px, closed=getattr(curved, 'closed', False))
                        fwd, right = (self.frames.robot_to_arm(curved.x, curved.z)
                                      if self.frames.calibrated else (100*curved.z, 100*curved.x))
                        result = dict(contact_px=curved.px, x_cm=right, y_cm=fwd)
                        items.append((name, mask, target, result, 'изогнутая трубка'))
                    else:
                        items.append((name, mask, None, None, 'нет осевой линии'))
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
                    obs[-1].components = target['candidate_count']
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
