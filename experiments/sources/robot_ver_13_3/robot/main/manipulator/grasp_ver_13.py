#!/usr/bin/env python3
"""
grasp_ver_13.py — поиск цветных трубочек (изогнутых, «как сифон») и их захват манипулятором.

Часть авто-режима версии 7. Интерфейсы — по договору robot_common_ver_13.py:
  TubeDetector.detect(pair, cam)               → [TubeObs], ближайшая первой
  GraspController.reset(target)
  GraspController.step(perc, st, odom, dt)     → Command (state ЦЕЛЬ / ПОДЪЕЗД / ЗАХВАТ / ПРОВЕРКА,
                                                  status run / done / lost / fail)
  GraspController.teach(perc, arm_now)         → строка-сообщение (клавиша G в ручном режиме)

Почему не так, как в версии 6 (robot_v6, vision.py):
  • Трубочка изогнута. Центр пятна и главная ось пятна у дуги лежат в пустоте внутри изгиба,
    рука схватила бы воздух (отчёт №6 ver_2, табл. 7, п. 3). Здесь пятно «утоньшается» до осевой
    линии (скелет), по ней берутся точки-кандидаты, и для каждой — своя МЕСТНАЯ ось трубки.
    Точка захвата — самый прямой участок поближе к середине дуги.
  • Отбор не по форме прямоугольника, а по «трубчатости»: толщина пятна почти постоянна, а длина
    осевой линии в несколько раз больше толщины. Кубик, плакат, ножка стула отсеиваются.
  • Близкие оттенки (красный / оранжевый / розовый): одно пятно, попавшее в два цвета, остаётся
    в том, где его пикселей больше.
  • Дальность — по одной камере ближнего обзора (Pi Camera, наклонена вниз-вперёд): пиксель
    переводится в точку на полу по калибровке calib/data/floor.json.
  • Поворот основания (серво 360° на CH11, «стоп» = 115) угол не держит, кисти нет — поэтому
    ось трубки выставляется поперёк губок ПОВОРОТОМ КОРПУСА робота (как в версии 6).

Система координат — как в договоре: от точки на полу под центром поворота робота,
x вправо, z вперёд, м; φ оси трубки −90…90°, 0° — вдоль робота.
"""
import json
import math
import os
import time
from collections import deque

import cv2
import numpy as np

from robot_common_ver_13 import CALIB_DATA        # 12_2: calib/data
from robot_common_ver_13 import (CAM_AHEAD_M, CAM_SIZE, Command, GRIP_CLOSED, GRIP_OPEN, TRAVEL_POSE,
                                TubeObs, wrap, wrap_axis)

# ============================ НАСТРОЙКИ ============================
TUBE_RADIUS = 0.016          # радиус трубочки, м (Ø ≈ 3 см). Поправьте под свои трубочки!
SCALE = 0.5                  # поиск на кадре 320×240 (Pi 3 B+ успевает ~10 раз/с)
MIN_AREA = 250               # пятно меньше (px полного кадра) — не трубочка
MIN_ELONG = 2.2              # длина осевой линии / толщина: меньше — пятно, кубик, не трубочка
WIDTH_OK = (0.45, 2.4)       # толщина на полу / Ø трубки — вне этого не трубочка
EDGE_PX = 6                  # конец у края кадра ближе — трубка обрезана кадром
CAND_STEP = 0.03             # шаг точек-кандидатов захвата по дуге, м
END_MARGIN = 0.035           # не брать ближе к концу трубки, м
TANGENT_HALF = 0.035         # местная ось — по участку ± столько, м

# Пороги цвета HSV (OpenCV, H 0…180) — из программы команды color_contours_pi_record.py.
# Точнее под свет аудитории: calib/data/colors.json ({"pi": {...}} или просто {...}).
DEFAULT_COLORS = {
    'красный':    [[[0, 120, 70], [5, 255, 255]], [[175, 120, 70], [179, 255, 255]]],
    'зелёный':    [[[35, 50, 50], [85, 255, 255]]],
    'синий':      [[[100, 80, 100], [129, 255, 255]]],
    'жёлтый':     [[[20, 100, 120], [35, 255, 255]]],
    'розовый':    [[[145, 50, 120], [174, 255, 255]]],
    'оранжевый':  [[[8, 150, 130], [19, 255, 255]]],
    'фиолетовый': [[[130, 50, 50], [155, 255, 255]]],
    'голубой':    [[[85, 80, 80], [99, 255, 255]]],
}
COLOR_ALIASES = {'RED': 'красный', 'GREEN': 'зелёный', 'BLUE': 'синий', 'YELLOW': 'жёлтый', 'PINK': 'розовый',
                 'ORANGE': 'оранжевый', 'PURPLE': 'фиолетовый', 'CYAN': 'голубой', 'зеленый': 'зелёный',
                 'желтый': 'жёлтый'}


def _norm_color(name):
    return COLOR_ALIASES.get(name, COLOR_ALIASES.get(str(name).upper(), name))


def load_colors(path):
    """→ {'pi': {цвет: пороги}} (недостающее — DEFAULT_COLORS). Другие разделы файла не используются."""
    out = {'pi': dict(DEFAULT_COLORS)}
    if path and os.path.exists(path):
        try:
            with open(path, encoding='utf-8') as f:
                d = json.load(f)
            if isinstance(d.get('pi'), dict):
                d = d['pi']
            out['pi'].update({_norm_color(k): v for k, v in d.items() if isinstance(v, list)})
        except (OSError, ValueError):
            pass
    return out


def color_mask(hsv, ranges):
    m = None
    for lo, hi in ranges:
        r = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        m = r if m is None else m | r
    return m


_K3 = np.ones((3, 3), np.uint8)
_K7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))


def clean_mask(m):
    """Убрать точки-шум и склеить полосы гофры (тени между кольцами)."""
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, _K3)
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, _K7, iterations=2)


# ============================ ГЕОМЕТРИЯ ПО УМОЛЧАНИЮ ============================
class FloorGeometry:
    """Пиксель Pi Camera → точка на плоскости y (м) в системе «робот».
    Нужна, только если у камеры нет pixel_to_floor (например, для проверки без камер).
    Берёт calib/floor.json в формате версии 6 (R_rc, h), иначе — «на глаз»: высота 15 см, наклон 20°."""

    def __init__(self, calib_dir=CALIB_DATA, hfov=62.2, h=0.15, pitch=20.0, size=CAM_SIZE, ahead=CAM_AHEAD_M):
        f = (size[0] / 2) / math.tan(math.radians(hfov / 2))
        self.K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1]], float)
        a = math.radians(pitch)
        # столбцы — оси камеры (x вправо, y вниз, z вдоль взгляда) в координатах робота
        self.R_rc = np.array([[1, 0, 0], [0, -math.cos(a), -math.sin(a)], [0, -math.sin(a), math.cos(a)]], float).T
        self.h, self.ahead, self.floor_ok = h, ahead, False
        p = os.path.join(calib_dir or '', 'floor.json')
        if calib_dir and os.path.exists(p):
            with open(p, encoding='utf-8') as fh:
                d = json.load(fh)
            self.R_rc, self.h, self.floor_ok = np.array(d['R_rc'], float), float(d['h']), True

    def pixel_to_floor(self, u, v, cam='left', y=0.0):
        n = np.linalg.solve(self.K, np.array([u, v, 1.0]))
        d = self.R_rc @ n
        if d[1] >= -1e-6:
            return None
        s = (y - self.h) / d[1]
        if s <= 0:
            return None
        return float(s * d[0]), float(s * d[2] + self.ahead)

    def floor_to_pixel(self, x, z, y=0.0):
        p_c = self.R_rc.T @ (np.array([x, y, z - self.ahead]) - np.array([0, self.h, 0]))
        if p_c[2] <= 0.01:
            return None
        uv = self.K @ (p_c / p_c[2])
        return float(uv[0]), float(uv[1])


# ============================ СКЕЛЕТ (осевая линия пятна) ============================
def thin(mask01):
    """Утоньшение Чжана — Суня (только numpy, без opencv-contrib). mask01 — 0/1, uint8."""
    img = (mask01 > 0).astype(np.uint8)
    while True:
        changed = False
        for step in (0, 1):
            P = np.pad(img, 1)
            p2, p3, p4 = P[:-2, 1:-1], P[:-2, 2:], P[1:-1, 2:]
            p5, p6, p7 = P[2:, 2:], P[2:, 1:-1], P[2:, :-2]
            p8, p9 = P[1:-1, :-2], P[:-2, :-2]
            nb = [p2, p3, p4, p5, p6, p7, p8, p9, p2]
            B = sum(n.astype(np.int16) for n in nb[:8])
            A = sum(((nb[i] == 0) & (nb[i + 1] == 1)).astype(np.int16) for i in range(8))
            if step == 0:
                c = ((p2 & p4 & p6) == 0) & ((p4 & p6 & p8) == 0)
            else:
                c = ((p2 & p4 & p8) == 0) & ((p2 & p6 & p8) == 0)
            m = (img == 1) & (B >= 2) & (B <= 6) & (A == 1) & c
            if m.any():
                img[m] = 0
                changed = True
        if not changed:
            return img


def longest_path(skel):
    """Самый длинный путь по скелету (диаметр графа, два обхода в ширину) — отрезает «усики».
    → массив (N, 2) точек (x, y) по порядку."""
    ys, xs = np.nonzero(skel)
    if len(xs) == 0:
        return np.zeros((0, 2))
    idx = {(int(x), int(y)): i for i, (x, y) in enumerate(zip(xs, ys))}
    pts = list(idx.keys())
    nbr = [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)]

    def bfs(start):
        par = {start: None}
        dq = deque([start])
        last = start
        while dq:
            p = dq.popleft()
            last = p
            for dx, dy in nbr:
                q = (p[0] + dx, p[1] + dy)
                if q in idx and q not in par:
                    par[q] = p
                    dq.append(q)
        return last, par

    # если скелет распался на куски — берём самый большой
    a, par = bfs(pts[0])
    if len(par) < 0.5 * len(pts):
        seen, best = set(), None
        for p in pts:
            if p in seen:
                continue
            _, pr = bfs(p)
            seen |= set(pr)
            if best is None or len(pr) > len(best):
                best = pr
        a, _ = bfs(next(iter(best)))
    b, par = bfs(a)
    path = []
    p = b
    while p is not None:
        path.append(p)
        p = par[p]
    return np.array(path, float)


def _smooth(a, k=5):
    if len(a) < k:
        return a
    ker = np.ones(k) / k
    pad = k // 2
    out = np.empty_like(a)
    for j in range(a.shape[1]):
        e = np.pad(a[:, j], pad, mode='edge')
        out[:, j] = np.convolve(e, ker, mode='valid')
    return out


def _axis_deg(d):
    """Вектор (dx, dz) на полу → угол оси −90…90° (0 — вдоль робота, + — к x)."""
    return wrap_axis(math.degrees(math.atan2(d[0], d[1])))


# ============================ ДЕТЕКТОР ============================
class TubeDetector:
    """Ищет цветные трубочки на паре кадров.

    detect(pair, cam) → [TubeObs], ближайшая первой. У каждой TubeObs:
      x, z, φ  — ТОЧКА ЗАХВАТА на самой трубке и местная ось трубки в ней
                 (у прямой трубочки — середина, у изогнутой — самый прямой участок ближе к середине);
      length   — длина по осевой линии, м; conf — уверенность 0…1;
      px       — точка захвата на кадре Pi.
    Дополнительно (атрибуты, для GraspController и экрана):
      cands    — [(x, z, φ, оценка)] все точки-кандидаты вдоль трубки (чтобы не «прыгать» между
                 плечами изогнутой трубочки при подъезде);
      mid      — (x, z) середина дуги; bend — суммарный изгиб, °; width — толщина на полу, м;
      cut      — трубка обрезана краем кадра; contour, path_px — для рисования.
    """

    def __init__(self, colors_file=os.path.join(CALIB_DATA, 'colors.json'), colors=None, radius=TUBE_RADIUS, calib_dir=CALIB_DATA):
        self.ranges = load_colors(colors_file)
        if colors:
            colors = [_norm_color(c) for c in ([colors] if isinstance(colors, str) else colors)]
            unknown = [c for c in colors if c not in self.ranges['pi']]
            if unknown:
                raise ValueError(f'неизвестный цвет: {unknown}; есть: {list(self.ranges["pi"])}')
        self.colors = colors or list(self.ranges['pi'])
        self.radius = radius
        self._geom = None
        self._calib_dir = calib_dir
        self.last_ms = 0.0

    # ---- геометрия: от камеры ближнего обзора или своя ----
    def _floor_fn(self, cam):
        if cam is not None and hasattr(cam, 'pixel_to_floor'):
            def f(u, v, y=0.0):
                try:
                    return cam.pixel_to_floor(float(u), float(v), y)
                except Exception:
                    return None
            cal = getattr(cam, 'calib', None)
            return f, bool(getattr(cam, 'floor_ok', getattr(cal, 'floor_ok', True)))
        if self._geom is None:
            self._geom = FloorGeometry(self._calib_dir)
        return (lambda u, v, y=0.0: self._geom.pixel_to_floor(u, v, 'left', y)), self._geom.floor_ok

    # ---- основной вызов ----
    def detect(self, pair, cam=None):
        t0 = time.monotonic()
        frame = pair.left
        H, W = frame.shape[:2]
        small = cv2.resize(frame, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        floor, floor_ok = self._floor_fn(cam)
        found = []
        for color in self.colors:
            m = clean_mask(color_mask(hsv, self.ranges['pi'][color]))
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            for c in cnts:
                if cv2.contourArea(c) / SCALE ** 2 < MIN_AREA:
                    continue
                obs = self._analyze(c, color, small.shape, (W, H), floor, pair.t)
                if obs is not None:
                    found.append(obs)
        found = self._dedupe(found)
        found.sort(key=lambda o: o.dist)
        self.last_ms = (time.monotonic() - t0) * 1000
        return found

    def _analyze(self, c, color, small_shape, size, floor, t):
        W, H = size
        x0, y0, w, h = cv2.boundingRect(c)
        blob = np.zeros((h + 2, w + 2), np.uint8)
        cv2.drawContours(blob, [c - [x0 - 1, y0 - 1]], -1, 1, -1)      # залитый контур: дырки гофры не мешают
        dt = cv2.distanceTransform(blob, cv2.DIST_L2, 3)
        sk = thin(blob)
        path = longest_path(sk)
        if len(path) < 6:
            return None
        r_small = float(np.median(dt[path[:, 1].astype(int), path[:, 0].astype(int)]))
        L_small = float(np.sum(np.hypot(*np.diff(path, axis=0).T)))
        # скелет укорочен на ~толщину с каждого конца — возвращаем
        elong = (L_small + 2 * r_small) / max(2 * r_small, 1.0)
        if elong < MIN_ELONG:
            return None
        # путь в пиксели полного кадра
        pp = (path + [x0 - 1, y0 - 1]) / SCALE
        pp = _smooth(pp, 5)
        r_px = r_small / SCALE
        # на пол: ось трубки лежит на высоте её радиуса
        fl = [floor(u, v, self.radius) for u, v in pp]
        ok = np.array([p is not None for p in fl])
        if ok.sum() < 6:
            return None
        pp, fl = pp[ok], np.array([p for p in fl if p is not None], float)
        fl = _smooth(fl, 5)
        seg = np.hypot(*np.diff(fl, axis=0).T)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        L = float(s[-1]) + 2 * self.radius
        if L < 3 * self.radius:
            return None
        # толщина в метрах: сдвиг на ± радиус пятна ПО СТРОКЕ кадра (на одной строке — одна дальность;
        # сдвиг по столбцу на полу растянут в разы и считает верх и низ трубки на одной высоте)
        i_mid = int(np.argmin(np.abs(s - s[-1] / 2)))
        a = floor(pp[i_mid][0] + r_px, pp[i_mid][1], self.radius)
        b = floor(pp[i_mid][0] - r_px, pp[i_mid][1], self.radius)
        width = math.dist(a, b) if a is not None and b is not None else 2 * self.radius
        wr = width / (2 * self.radius)
        if not WIDTH_OK[0] <= wr <= WIDTH_OK[1]:
            return None
        # обрезана ли кадром
        cut = any(u < EDGE_PX or v < EDGE_PX or u > W - EDGE_PX or v > H - EDGE_PX for u, v in (pp[0], pp[-1]))
        # кандидаты захвата вдоль дуги
        lo, hi = END_MARGIN, s[-1] - END_MARGIN
        if hi <= lo:
            lo = hi = s[-1] / 2
        cands = []
        for sc in np.arange(lo, hi + 1e-6, CAND_STEP) if hi > lo else [lo]:
            i = int(np.argmin(np.abs(s - sc)))
            ia = int(np.argmin(np.abs(s - (sc - TANGENT_HALF))))
            ib = int(np.argmin(np.abs(s - (sc + TANGENT_HALF))))
            if ib - ia < 2:
                ia, ib = max(0, i - 2), min(len(fl) - 1, i + 2)
            d1, d2 = fl[i] - fl[ia], fl[ib] - fl[i]
            phi = _axis_deg(fl[ib] - fl[ia])
            if np.hypot(*d1) > 1e-4 and np.hypot(*d2) > 1e-4:
                bend = abs(math.degrees(wrap(math.atan2(d2[0], d2[1]) - math.atan2(d1[0], d1[1]))))
            else:
                bend = 0.0
            central = abs(sc - s[-1] / 2) / max(s[-1] / 2, 1e-6)
            u, v = pp[i]
            border = u < 3 * EDGE_PX or u > W - 3 * EDGE_PX or v > H - 3 * EDGE_PX
            score = 1.0 - 0.45 * central - bend / 50.0 - (0.5 if border else 0.0)
            cands.append((float(fl[i][0]), float(fl[i][1]), float(phi), float(score), (int(u), int(v))))
        if not cands:
            return None
        best = max(cands, key=lambda q: q[3])
        # суммарный изгиб
        heads = [math.atan2(d[0], d[1]) for d in np.diff(fl[::max(1, len(fl) // 12)], axis=0) if np.hypot(*d) > 1e-4]
        bend_total = abs(math.degrees(sum(wrap(b2 - b1) for b1, b2 in zip(heads, heads[1:])))) if len(heads) > 1 else 0.0
        conf = 1.0
        conf *= min(1.0, (elong - 1.5) / 2.0)
        conf *= max(0.2, 1.0 - abs(math.log(wr)))
        conf *= 0.7 if cut else 1.0
        conf = float(max(0.05, min(1.0, conf)))
        obs = TubeObs(color, best[0], best[1], best[2], length=0.0 if cut else L, conf=conf,
                      px=best[4], t=t)
        obs.cands = [q[:4] for q in cands]
        obs.mid = (float(fl[i_mid][0]), float(fl[i_mid][1]))
        obs.bend = bend_total
        obs.width = width
        obs.cut = cut
        obs.contour = (c.reshape(-1, 2) / SCALE).astype(np.int32)
        obs.path_px = pp.astype(np.int32)
        obs.area = cv2.contourArea(c) / SCALE ** 2
        obs.centroid_px = tuple(pp.mean(axis=0))
        m = cv2.moments(c)
        obs.blob_px = (m['m10'] / m['m00'] / SCALE, m['m01'] / m['m00'] / SCALE) if m['m00'] else obs.centroid_px
        return obs

    @staticmethod
    def _dedupe(found):
        """Одно пятно в двух соседних цветах (красный/оранжевый, розовый/красный) — оставить, где оно больше."""
        found = sorted(found, key=lambda o: -o.area)
        out = []
        for o in found:
            if any(math.dist(o.blob_px, k.blob_px) < 25 for k in out):
                continue
            out.append(o)
        return out


def annotate(frame, tubes, spot_px=None):
    """Кадр с найденными трубочками — для видео в браузере (--stream)."""
    img = frame.copy()
    for i, o in enumerate(tubes):
        col = (0, 255, 0) if i == 0 else (0, 180, 255)
        if getattr(o, 'contour', None) is not None:
            cv2.drawContours(img, [o.contour], -1, col, 2)
        if getattr(o, 'path_px', None) is not None:
            cv2.polylines(img, [o.path_px.reshape(-1, 1, 2)], False, (255, 255, 255), 1)
        cv2.circle(img, tuple(int(v) for v in o.px), 6, (0, 0, 255), -1)
        cv2.putText(img, f'{o.color} {o.dist * 100:.0f}cm phi {o.phi:+.0f}',
                    (int(o.px[0]) + 8, int(o.px[1]) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
    if spot_px is not None:
        cv2.drawMarker(img, tuple(int(v) for v in spot_px), (0, 0, 255), cv2.MARKER_CROSS, 30, 2)
    return img


# ============================ ТОЧКА ЗАХВАТА (обучение) ============================
class GraspCalib:
    """calib/grasp_calib.json: где лежит трубочка, когда рука её достаёт, и углы руки.
    spot = (x, z, φ) — точка захвата и ось трубки в системе «робот»; pose = (нижний, средний)."""

    def __init__(self, path):
        self.path = path
        self.spot = self.pose = None
        self.place_pose = None                 # v13: (нижний, средний) — рука над местом укладки (клавиша U)
        self.grip_open, self.grip_closed = GRIP_OPEN, GRIP_CLOSED
        if path and os.path.exists(path):
            try:
                with open(path, encoding='utf-8') as f:
                    d = json.load(f)
                self.spot = tuple(d['spot']) if d.get('spot') else None
                self.pose = tuple(d['pose']) if d.get('pose') else None
                self.place_pose = tuple(d['place_pose']) if d.get('place_pose') else None
                self.grip_open = d.get('grip_open', GRIP_OPEN)
                self.grip_closed = d.get('grip_closed', GRIP_CLOSED)
            except (OSError, ValueError, KeyError, TypeError):
                pass

    @property
    def ok(self):
        return self.spot is not None and self.pose is not None

    def save(self):
        if not self.path:
            return
        d = os.path.dirname(self.path)
        if d:
            os.makedirs(d, exist_ok=True)
        with open(self.path, 'w', encoding='utf-8') as f:
            json.dump({'spot': self.spot, 'pose': self.pose, 'place_pose': self.place_pose,
                       'grip_open': self.grip_open, 'grip_closed': self.grip_closed},
                      f, ensure_ascii=False, indent=2)


# ============================ ЗАХВАТ ============================
FAR_M, NEAR_M = 0.90, 0.55     # дальше FAR — сначала подъехать до NEAR
PRE_M = 0.25                   # точка начала доводки: на столько не доезжая до позы захвата, м
TOL_X, TOL_Z, TOL_PHI = 0.015, 0.015, 12.0
MAX_TRIES = 3                  # попыток захвата одной трубочки
MAX_REPLANS = 5                # заходов заново при доводке
TURN_FAST, TURN_SLOW = 45, 34  # %, поворот на месте (прошивка v2: ШИМ сразу, мёртвая зона ~18 %)
DRIVE_PCT = 38                 # %, проезд к точке доводки
FINE_PCT = 30                  # %, короткие шаги доводки
GATE_FAR, GATE_NEAR = 0.15, 0.07   # м: насколько наблюдение может отличаться от ожидаемого
SETTLE_S = 0.45                # постоять перед замером, с
CHECK_RADIUS = 0.06            # после подъёма трубочка ближе к точке захвата — не взята
PUSHED_RADIUS = 0.25           # … или сдвинута губками и лежит рядом


class GraspController:
    """ЦЕЛЬ → ПОДЪЕЗД → ЗАХВАТ → ПРОВЕРКА.

    ЦЕЛЬ     — стоим, усредняем 3 свежих наблюдения цели (точка захвата и местная ось).
               Далеко (> 0.9 м) — подъехать до 0.55 м и снова ЦЕЛЬ.
    ПОДЪЕЗД  — манёвр «повернуть — проехать — повернуть»: встать так, чтобы трубочка легла
               в точку захвата под тем же углом, что при обучении (кисти нет — поворачивается
               корпус), затем ДОВОДКА короткими шагами «шаг — стоп — посмотрел».
    ЗАХВАТ   — открыть, опустить руку (углы из обучения), сжать, поднять. Основание (CH11) не трогаем.
    ПРОВЕРКА — трубочка осталась на полу (или отодвинута) → открыть, отъехать, снова ЦЕЛЬ;
               после MAX_TRIES неудач — status 'fail'. Пропала из точки захвата → 'done'.
    """

    def __init__(self, calib_dir=CALIB_DATA, navigator=None):
        self.calib = GraspCalib(os.path.join(calib_dir, 'grasp_calib.json') if calib_dir else None)
        self.nav = navigator
        self._teach_t = None
        self.target = None
        self.state, self.status, self.msg = 'ЦЕЛЬ', 'run', ''
        self.t_state = time.monotonic()

    # ------------------------------------------------------------ обучение (клавиша G)
    def teach(self, perc, arm_now):
        """1-е нажатие: трубочка лежит перед роботом, рука поднята → запомнить, где она.
        2-е нажатие (в течение 3 минут): рука опущена к трубочке, губки её обхватывают → запомнить углы."""
        arm = list(arm_now)
        if len(arm) == 4:
            arm = arm[1:]
        now = time.monotonic()
        if self._teach_t is not None and now - self._teach_t < 180 and self.calib.spot is not None:
            self._teach_t = None
            self.calib.pose = (round(arm[0]), round(arm[1]))
            if len(arm) == 3 and arm[2] < self.calib.grip_open - 4:
                self.calib.grip_closed = round(arm[2])
            self.calib.save()
            return (f'Запомнил углы руки: нижний {arm[0]:.0f}°, средний {arm[1]:.0f}°. '
                    f'Точка захвата готова — можно включать авто-режим (2).')
        tube = perc.target if perc is not None else None
        if tube is None:
            return 'Не вижу трубочку. Положите её перед роботом поперёк, поднимите руку (H) и нажмите G.'
        self.calib.spot = (round(tube.x, 4), round(tube.z, 4), round(tube.phi, 1))
        self.calib.save()
        self._teach_t = now
        warn = ''
        if getattr(tube, 'cut', False):
            warn = ' Трубочка обрезана краем кадра — лучше положить её дальше.'
        elif getattr(tube, 'bend', 0) > 60:
            warn = ' Для обучения лучше прямая трубочка.'
        return (f'Запомнил: трубочка в {tube.dist * 100:.0f} см, ось {tube.phi:+.0f}°.{warn} Теперь опустите руку '
                f'к ней (W/S/E/D), проверьте захват (O/C) и нажмите G ещё раз.')

    def teach_place(self, arm_now):
        """v13, клавиша U: запомнить позу руки «Размещение» (над резервуаром / местом укладки)."""
        arm = list(arm_now)
        if len(arm) == 4:
            arm = arm[1:]
        self.calib.place_pose = (round(arm[0]), round(arm[1]))
        self.calib.save()
        return (f'Запомнил позу «Размещение»: нижний {arm[0]:.0f}°, средний {arm[1]:.0f}°. '
                f'В авто-режиме после захвата рука будет класть цель так.')

    # ------------------------------------------------------------ служебное
    def reset(self, target):
        self.target = target
        self.color = target.color if target is not None else None
        self.wt = None                         # цель в «мировых» координатах одометрии: (x, z, φ_мир °)
        self.tries = self.replans = 0
        self.obs_buf = []
        self.actions, self.act_t0 = [], None
        self.pulse_until, self.pulse_err, self.pulse_scale, self.turn_rate = 0.0, 0.0, 1.0, 60.0
        self.fine_phase, self.fine_t, self.fine_turned = 'look', time.monotonic(), False
        self.fine_stall, self.fine_last, self.flip, self.fine_seen = 0, None, False, False
        self.fine_pct, self.fine_ok, self.fine_ok_xz = FINE_PCT, 0, (0.0, 0.0)
        self.wt_dist = target.dist if target is not None else 1.0
        self.grasp_i, self.grasp_t = 0, 0.0
        self.arm_out = None
        self.after = None
        self.status = 'run'
        self._go('ЦЕЛЬ', 'Цель: ' + (f'{target.color} трубочка, {target.dist * 100:.0f} см.' if target else '—'))
        self.arm_out = (*TRAVEL_POSE, self.calib.grip_open)

    def _go(self, state, msg=None):
        self.state, self.t_state = state, time.monotonic()
        self.actions, self.act_t0 = [], None
        self.pulse_until = 0.0
        self.obs_buf = []
        if msg:
            self.msg = msg

    def _end(self, status, msg):
        self.status = status
        self.actions = []
        self.msg = msg
        if self.nav is not None and hasattr(self.nav, 'resume'):
            try:
                self.nav.resume(success=(status == 'done'))
            except Exception:
                pass

    def _cmd(self, vl=0.0, vr=0.0):
        arm, self.arm_out = self.arm_out, None
        return Command(vl, vr, arm, 0.0, self.state, self.msg, self.status)

    def elapsed(self):
        return time.monotonic() - self.t_state

    # ------------------------------------------------------------ наблюдения
    def _match(self, perc, odom, gate):
        """Наблюдение цели: из всех трубочек нужного цвета и всех их точек-кандидатов —
        ближайшая к ожидаемому месту (чтобы не перескочить на другое плечо изогнутой трубочки)."""
        tubes = [o for o in (perc.tubes or []) if self.color is None or o.color == self.color]
        if not tubes:
            return None
        if self.wt is None:
            o = tubes[0]
            return o.x, o.z, o.phi, o
        ex, ez = odom.to_robot(self.wt[0], self.wt[1])
        ephi = wrap_axis(self.wt[2] - math.degrees(odom.th))
        best = None
        for o in tubes:
            for cx, cz, ph, sc in getattr(o, 'cands', [(o.x, o.z, o.phi, 1.0)]):
                d = math.hypot(cx - ex, cz - ez) + 0.002 * abs(wrap_axis(ph - ephi)) - 0.01 * sc
                if best is None or d < best[0]:
                    best = (d, cx, cz, ph, o)
        if best is None or best[0] > gate:
            return None
        return best[1], best[2], best[3], best[4]

    def _remember(self, odom, x, z, phi):
        self.wt_dist = math.hypot(x, z)
        wx, wz = odom.to_world(x, z)
        self.wt = (wx, wz, wrap_axis(phi + math.degrees(odom.th)))

    # ------------------------------------------------------------ движения
    def _turn_cmd(self, odom, target):
        """Поворот по гироскопу. Большие углы — непрерывно, малые (< 12°) — импульсами
        «повернул → постоял → проверил» с самоподстройкой длительности (из версии 6)."""
        err = math.degrees(wrap(target - odom.th))
        now = time.monotonic()
        if self.pulse_until and now < self.pulse_until:
            return self.pulse_cmd
        if self.pulse_until and now < self.pulse_until + 0.3:
            return 0, 0
        if self.pulse_until:
            if (err > 0) != (self.pulse_err > 0) and abs(err) > 2.0:
                self.pulse_scale = max(0.4, self.pulse_scale * 0.7)
            elif abs(self.pulse_err) - abs(err) < 0.3 * abs(self.pulse_err):
                self.pulse_scale = min(6.0, self.pulse_scale * 1.6)
            self.pulse_until = 0.0
        if abs(err) < 2.0:
            return None
        sgn = 1 if err > 0 else -1
        if abs(err) >= 12:
            s = TURN_SLOW if abs(err) < 30 else TURN_FAST
            if abs(odom.rate) > 10:
                self.turn_rate = 0.9 * self.turn_rate + 0.1 * abs(odom.rate) * TURN_SLOW / s
            return s * sgn, -s * sgn
        dur = max(0.05, min(0.6, abs(err) / max(self.turn_rate, 10) * self.pulse_scale))
        self.pulse_cmd = (TURN_SLOW * sgn, -TURN_SLOW * sgn)
        self.pulse_until, self.pulse_err = now + dur, err
        return self.pulse_cmd

    def _run_actions(self, perc, st, odom):
        """Очередь манёвра → (vl, vr) или None, когда пуста.
        ('turn', θ_мир) · ('drive', wx, wz) · ('dist', %, м) · ('back', м) · ('wait', с) · ('arm', поза)."""
        while self.actions:
            a = self.actions[0]
            now = time.monotonic()
            if self.act_t0 is None:
                self.act_t0, self.act_from = now, (odom.x, odom.z)
            if now - self.act_t0 > 12:
                self.actions.pop(0)
                self.act_t0 = None
                continue
            moved = math.hypot(odom.x - self.act_from[0], odom.z - self.act_from[1])
            if a[0] == 'turn':
                c = self._turn_cmd(odom, a[1])
                if c:
                    return c
            elif a[0] == 'drive':
                rx, rz = odom.to_robot(a[1], a[2])
                dist = math.hypot(rx, rz)
                bearing = math.degrees(math.atan2(rx, rz))
                # v9: рядом с точкой (< 8 см) пеленг «прыгает» от малых ошибок одометрии, и робот
                # мог бесконечно доворачиваться туда-обратно (найдено в симуляции v9, seed 3).
                # Ближе 8 см считаем, что приехали: дальше точность даёт доводка по камере.
                if dist > 0.03 and rz > 0 and not (dist < 0.08 and abs(bearing) > 20):
                    if abs(bearing) > 20:
                        self.actions.insert(0, ('turn', wrap(odom.th + math.radians(bearing))))
                        self.act_t0 = None
                        continue
                    if self._blocked(perc, st, min(dist, 0.45)):    # смотрим только ближний участок пути
                        return 'obstacle'
                    k = max(-10, min(10, bearing * 0.8))
                    gl, gr = self._side_gaps()                   # HC-SR04 видит только узкий конус впереди
                    if min(gl, gr) < 0.04:                       # борт почти касается — пусть объезжает навигация
                        return 'obstacle'
                    if gl < 0.12:
                        k += 5                                   # отворачиваем вправо от препятствия слева
                    if gr < 0.12:
                        k -= 5
                    return DRIVE_PCT + k, DRIVE_PCT - k
            elif a[0] == 'dist':
                if moved + abs(odom.v) * 0.08 < a[2] and now - self.act_t0 < 2.5:
                    return a[1], a[1]
            elif a[0] == 'back':
                if moved < a[1] and now - self.act_t0 < 4:
                    return -DRIVE_PCT, -DRIVE_PCT
            elif a[0] == 'wait':
                if now - self.act_t0 < a[1]:
                    return 0, 0
            elif a[0] == 'arm':
                self.arm_out = a[1]
                if not st.at_pose(a[1]):
                    if now - self.act_t0 > 6:
                        self._end('arm_fault', 'Перед отходом положение руки не подтверждено.')
                    return 0, 0
            self.actions.pop(0)
            self.act_t0 = None
        return None

    def _side_gaps(self):
        """Зазоры слева/справа от бортов по памяти препятствий навигатора (м; 9 — ничего)."""
        f = getattr(self.nav, '_corridor', None)
        if f is None:
            return 9.0, 9.0
        try:
            _, gl, gr = f()
            return gl, gr
        except Exception:
            return 9.0, 9.0

    def _blocked(self, perc, st, need_m):
        if self.nav is not None and hasattr(self.nav, 'obstacle_ahead'):
            try:
                return bool(self.nav.obstacle_ahead(perc, st, need_m))
            except Exception:
                return False
        return False

    # ------------------------------------------------------------ шаг
    def step(self, perc, st, odom, dt):
        if self.status != 'run':
            return self._cmd()
        if self.state in ('ЦЕЛЬ', 'ПОДЪЕЗД') and not self.calib.ok:
            self._end('fail', 'Нет точки захвата: в ручном режиме положите трубочку и нажмите G дважды.')
            return self._cmd()
        r = self._run_actions(perc, st, odom)
        if r == 'obstacle':
            self._end('lost', 'Препятствие на пути к трубочке — объезжаю.')
            return self._cmd()
        if r:
            return self._cmd(*r)
        h = {'ЦЕЛЬ': self.st_target, 'ПОДЪЕЗД': self.st_approach, 'ЗАХВАТ': self.st_grasp,
             'ПРОВЕРКА': self.st_check}[self.state]
        vl, vr = h(perc, st, odom)
        return self._cmd(vl, vr)

    # ---------- ЦЕЛЬ ----------
    def _gate_far(self, odom):
        """Издалека место трубочки по полу известно грубо (наклон камеры на 1° — это ~10 см на 80 см),
        поэтому после подъезда ищем её в окне, растущем с прошлой дальностью."""
        if self.wt is None:
            return GATE_FAR
        return max(GATE_FAR, 0.08 + 0.25 * self.wt_dist)

    def st_target(self, perc, st, odom):
        if self.elapsed() < SETTLE_S:
            return 0, 0
        m = self._match(perc, odom, self._gate_far(odom))
        if m is not None and (perc.t if perc.t else 0) >= self.t_state + 0.1 - 1e-9:
            if not self.obs_buf or perc.t != self.obs_buf[-1][3]:
                self.obs_buf.append((*m[:3], perc.t, m[3]))
        if len(self.obs_buf) < 3:
            if self.elapsed() > 2.5:
                self.tries += 1
                if self.tries >= MAX_TRIES or self.wt is None:
                    self._end('lost', 'Потерял трубочку.')
                    return 0, 0
                # возможно, отвернулись — повернуться к ожидаемому месту
                ex, ez = odom.to_robot(self.wt[0], self.wt[1])
                self._go('ЦЕЛЬ', 'Не вижу трубочку — поворачиваюсь туда, где она была.')
                self.actions = [('turn', wrap(odom.th + math.atan2(ex, ez))), ('wait', 0.2)]
            return 0, 0
        xs = np.array([[o[0], o[1]] for o in self.obs_buf[-3:]])
        x, z = np.median(xs, axis=0)
        phis = [o[2] for o in self.obs_buf[-3:]]
        phi = phis[0] + float(np.median([wrap_axis(p - phis[0]) for p in phis]))
        phi = wrap_axis(phi)
        o = self.obs_buf[-1][4]
        self._remember(odom, x, z, phi)
        dist = math.hypot(x, z)
        how = 'по полу' + (f', изгиб {o.bend:.0f}°' if getattr(o, 'bend', 0) > 25 else '')
        if dist > FAR_M:
            k = (dist - NEAR_M) / dist
            wx, wz = odom.to_world(x * k, z * k)
            self._go('ПОДЪЕЗД', f'Трубочка в {dist * 100:.0f} см ({how}). Подъезжаю ближе.')
            self.actions = [('drive', wx, wz)]
            self.after = 'ЦЕЛЬ'
            return 0, 0
        self._go('ПОДЪЕЗД', f'Трубочка: {dist * 100:.0f} см, ось {phi:+.0f}° ({how}). Выхожу на точку захвата.')
        self.actions = self.plan(odom, x, z, phi)
        self.after = 'ДОВОДКА'
        self.fine_phase, self.fine_t, self.fine_seen = 'look', time.monotonic(), False
        return 0, 0

    def target_pose(self, x, z, phi, flip=False):
        """→ (θ, px, pz): поворот и положение центра робота (в текущих координатах робота),
        при которых точка (x, z) с осью φ окажется в точке захвата с осью из обучения.
        Ось без направления → два варианта (θ и θ+180°); берём ближайший к текущему курсу."""
        sx, sz, sphi = self.calib.spot
        opts = sorted((wrap(math.radians(phi - sphi + e)) for e in (0, 180)), key=abs)
        th = opts[1] if flip else opts[0]
        c, s = math.cos(th), math.sin(th)
        return th, x - (sx * c + sz * s), z - (-sx * s + sz * c)

    def plan(self, odom, x, z, phi):
        opts = []
        for flip in (False, True):
            th, px, pz = self.target_pose(x, z, phi, flip)
            qx, qz = px - PRE_M * math.sin(th), pz - PRE_M * math.cos(th)
            d = math.hypot(qx, qz)
            b = math.atan2(qx, qz) if d > 0.05 else th
            cost = abs(wrap(b)) + abs(wrap(th - b)) + 2.0 * d
            opts.append((cost, th, qx, qz, d))
        opts.sort(key=lambda q: q[0])
        _, th, qx, qz, d = opts[1] if self.flip else opts[0]
        acts = []
        if d > 0.05:
            wx, wz = odom.to_world(qx, qz)
            acts += [('turn', wrap(odom.th + math.atan2(qx, qz))), ('drive', wx, wz)]
        acts += [('turn', wrap(odom.th + th)), ('wait', 0.2)]
        return acts

    # ---------- ПОДЪЕЗД (манёвр + доводка) ----------
    def st_approach(self, perc, st, odom):
        if self.after == 'ЦЕЛЬ':
            self._go('ЦЕЛЬ', 'Подъехал. Замеряю.')
            return 0, 0
        return self._fine(perc, st, odom)

    def _fine(self, perc, st, odom):
        now = time.monotonic()
        if self.fine_phase == 'move':
            self.fine_phase, self.fine_t = 'look', now
            return 0, 0
        if now - self.fine_t < 0.35:
            return 0, 0
        gate = GATE_NEAR if self.fine_seen else max(GATE_NEAR, 0.05 + 0.15 * self.wt_dist)   # 1-й взгляд после манёвра — шире
        m = self._match(perc, odom, gate) if perc.t >= self.fine_t + 0.05 else None
        if m is None:
            if now - self.fine_t > 1.5:
                return self._replan(odom, 'Не вижу трубочку при доводке — отъезжаю и замеряю заново.', back=0.12)
            return 0, 0
        x, z, phi, o = m
        self._remember(odom, x, z, phi)
        self.fine_seen = True
        sx, sz, sphi = self.calib.spot
        ex, ez, ephi = x - sx, z - sz, wrap_axis(phi - sphi)
        self.msg = f'Доводка: Δx {ex * 100:+.1f} Δz {ez * 100:+.1f} см, Δφ {ephi:+.0f}°'
        if self.fine_last is not None:
            ez0, step0 = self.fine_last
            self.fine_last = None
            self.fine_stall = self.fine_stall + 1 if abs(ez0 - ez) < 0.3 * abs(step0) else 0
            if self.fine_stall:                           # шаг не сдвинул робот — короткий шаг ниже порога колёс
                self.fine_pct = min(FINE_PCT + 20, self.fine_pct + 5)
            if self.fine_stall >= 4:
                self.fine_stall = 0
                self.flip = not self.flip
                why = 'Uno не пускает вперёд (дальномер < 15 см)' if st.blocked else 'не продвигаюсь'
                return self._replan(odom, f'{why} — захожу к трубочке с другой стороны.', back=0.20)
        if abs(ex) <= TOL_X and abs(ez) <= TOL_Z and abs(ephi) <= TOL_PHI:
            # подтвердить ещё одним взглядом: робот мог докатиться, а точка на кадре — «прыгнуть»
            if self.fine_ok < 1 or math.hypot(x - self.fine_ok_xz[0], z - self.fine_ok_xz[1]) > 0.012:
                self.fine_ok, self.fine_ok_xz = 1, (x, z)
                self.fine_phase, self.fine_t = 'look', now
                return 0, 0
            self._go('ЗАХВАТ', 'В точке захвата. Беру трубочку.')
            self.grasp_i, self.grasp_t = 0, now
            return 0, 0
        self.fine_ok = 0
        th, px, pz = self.target_pose(x, z, phi)
        if abs(math.degrees(th)) > 50:
            return self._replan(odom, f'Ось трубочки ушла на {ephi:+.0f}° — захожу заново.')
        dx, dz = math.sin(th), math.cos(th)
        along = -(px * dx + pz * dz)
        side = -(px * dz - pz * dx)
        self.fine_phase, self.fine_t = 'move', now
        if along < -0.03:
            if abs(side) > 0.03 and -along < 0.08:
                return self._replan(odom, f'Сбоку {side * 100:+.0f} см, места мало — отъезжаю.', back=0.15)
            psi = th - math.atan2(side, 0.15)
            psi = max(th - 0.45, min(th + 0.45, psi))
            if abs(math.degrees(wrap(psi))) > (12 if self.fine_turned else 5):
                self.actions = [('turn', wrap(odom.th + psi))]
                self.fine_turned = True
                return 0, 0
            self.fine_turned = False
            step = min(0.07, -along)
        elif along > 0.02:
            step = -min(0.07, along)
        else:
            if abs(math.degrees(wrap(th))) > 2.0:
                self.actions = [('turn', wrap(odom.th + th))]
                return 0, 0
            if abs(side) > TOL_X:
                return self._replan(odom, f'Сбоку {side * 100:+.0f} см — отъезжаю и захожу заново.', back=0.15)
            step = math.copysign(max(0.01, min(0.04, abs(ez))), -ez)   # на месте: шаг по Δz, не меньше 1 см
        if step > 0 and self._blocked(perc, st, step + 0.05):
            self._end('lost', 'Препятствие у трубочки — объезжаю.')
            return 0, 0
        self.actions = [('dist', math.copysign(self.fine_pct, step), abs(step))]
        if abs(step) >= 0.01:
            self.fine_last = (ez, step)
        return 0, 0

    def _replan(self, odom, msg, back=0.20):
        self.replans += 1
        if self.replans > MAX_REPLANS:
            self._end('fail', 'Не удаётся встать в точку захвата — ищу другую трубочку.')
            return 0, 0
        self._go('ПОДЪЕЗД', msg)
        self.actions = [('back', back), ('wait', 0.2)]
        self.after = 'ЦЕЛЬ'
        return 0, 0

    # ---------- ЗАХВАТ ----------
    def st_grasp(self, perc, st, odom):
        t2, t3 = self.calib.pose
        go, gc = self.calib.grip_open, self.calib.grip_closed
        seq = [((*TRAVEL_POSE, go), 0.5, True),          # открыть
               ((t2, t3, go), 0.4, True),                # опустить
               ((t2, t3, gc), 0.5, True),                # сжать
               ((*TRAVEL_POSE, gc), 0.5, True)]          # поднять
        now = time.monotonic()
        pose, pause, wait_arm = seq[self.grasp_i]
        if now - self.grasp_t < 0.12:                    # дать главной программе принять новую позу
            self.arm_out = pose
            return 0, 0
        if (not wait_arm or st.at_pose(pose)) and now - self.grasp_t >= pause:
            self.grasp_i += 1
            self.grasp_t = now
            if self.grasp_i >= len(seq):
                self._go('ПРОВЕРКА', 'Проверяю, взята ли трубочка.')
                return 0, 0
            self.arm_out = seq[self.grasp_i][0]
            return 0, 0
        if now - self.grasp_t > 6:
            self._end('arm_fault', 'Захват: заданная поза не подтверждена за 6 с.')
        return 0, 0

    # ---------- ПРОВЕРКА ----------
    def st_check(self, perc, st, odom):
        if self.elapsed() < 0.8:
            return 0, 0
        if not perc.near_ok or perc.t < self.t_state + 0.4:
            return 0, 0
        sx, sz, _ = self.calib.spot
        near = None
        for o in perc.tubes or []:
            if self.color is not None and o.color != self.color:
                continue
            for cx, cz, _, _ in getattr(o, 'cands', [(o.x, o.z, o.phi, 1.0)]):
                d = math.hypot(cx - sx, cz - sz)
                if near is None or d < near:
                    near = d
        if near is not None and near < PUSHED_RADIUS:
            self.tries += 1
            what = 'осталась на полу' if near < CHECK_RADIUS else 'сдвинулась'
            if self.tries >= MAX_TRIES:
                self._end('fail', f'Трубочка {what}: не взял за {MAX_TRIES} попытки — ищу другую.')
                self.arm_out = (*TRAVEL_POSE, self.calib.grip_open)       # губки открыть; отъедет навигатор
                return 0, 0
            self._go('ПОДЪЕЗД', f'Трубочка {what} — попытка {self.tries + 1}.')
            self.actions = [('arm', (*TRAVEL_POSE, self.calib.grip_open)), ('wait', 0.5), ('back', 0.12), ('wait', 0.2)]
            self.after = 'ЦЕЛЬ'
            self.wt = None if near >= CHECK_RADIUS else self.wt
            return 0, 0
        self._end('done', 'Трубочка взята!')
        return 0, 0
