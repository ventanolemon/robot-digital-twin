#!/usr/bin/env python3
"""
test_grasp_ver_13.py — проверка grasp_ver_13.py без робота: синтетические кадры и серия захватов.

Что делает:
  1. Рисует пол аудитории, гофрированные трубочки разной формы (прямая, дуга, «сифон» U, S, J)
     и помехи (синий кубик, серый ящик) так, как их видит Pi Camera v2 на высоте 15 см.
     Камера «на самом деле» стоит чуть иначе, чем думает программа (высота +4 мм, наклон +1°),
     Дальность — только по полу (одна камера), как на настоящем роботе.
  2. Детектор: точность точки захвата и оси на 200 случайных кадрах.
  3. Захват: робот с моделью ходовой (прошивка v2: ШИМ сразу, мёртвая зона; реальная скорость
     на 6 % больше, чем думает одометрия; шум гироскопа) обучается клавишей G на прямой
     трубочке и затем N раз подъезжает к случайной трубочке и берёт её.

Запуск (на ноутбуке или Pi):  python3 test_grasp_ver_13.py [число_захватов] [--show]
Нужны numpy и opencv-python; robot_common_ver_13.py — рядом или в ../common.
"""
# --- комплекс 13_1: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')   # pid.json, motion.json, colors.json …
LOG_DIR = _os.path.join(ROOT, 'logs')                     # отчёты диагностики и записи тестов
_os.makedirs(CALIB_DATA_DIR, exist_ok=True)
_os.makedirs(LOG_DIR, exist_ok=True)
_os.chdir(ROOT)
# --- конец вставки ---

import math
import os
import random
import tempfile
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, '..', 'common')):
    if p not in sys.path:
        sys.path.insert(0, p)

import cv2
import numpy as np

import grasp_ver_13 as G
from robot_common_ver_13 import FramePair, Odom, Perception, RobotState, TRAVEL_POSE

W, H = 640, 480
TRACK = 0.20                 # колея, м
K_TRUE, DEAD = 0.0064, 18.0  # реальная скорость борта: k · (|%| − 18), м/с; одометрия думает 0.006
R = G.TUBE_RADIUS


# ============================ сцена ============================
def tube_shape(kind, length=0.20):
    """Осевая линия трубочки в её собственной системе (x, z), точки через 4 мм."""
    if kind == 'прямая':
        z = np.arange(-length / 2, length / 2 + 1e-9, 0.004)
        return np.column_stack([np.zeros_like(z), z])
    if kind == 'дуга':                       # четверть-полуокружность
        rr = length / (0.6 * math.pi)
        a = np.linspace(-0.3 * math.pi, 0.3 * math.pi, int(length / 0.004))
        return np.column_stack([rr * (1 - np.cos(a)), rr * np.sin(a)])
    if kind == 'сифон':                      # U: два плеча + изгиб
        rr = 0.045
        arm = (length - math.pi * rr) / 2
        z1 = np.arange(arm, 0, -0.004)
        a = np.linspace(math.pi, 0, int(math.pi * rr / 0.004))
        pts = [np.column_stack([np.full_like(z1, -rr), z1]),
               np.column_stack([rr * np.cos(a), -rr * np.sin(a)]),
               np.column_stack([np.full_like(z1, rr), z1[::-1]])]
        return np.vstack(pts)
    if kind == 'S':
        t = np.linspace(-1, 1, int(length / 0.004))
        return np.column_stack([0.03 * np.sin(t * math.pi), t * length / 2.2])
    if kind == 'J':
        rr = 0.04
        z1 = np.arange(length * 0.6, 0, -0.004)
        a = np.linspace(math.pi, math.pi * 0.1, 30)
        return np.vstack([np.column_stack([np.full_like(z1, -rr), z1]), np.column_stack([rr * np.cos(a), -rr * np.sin(a)])])
    raise ValueError(kind)


class Tube:
    def __init__(self, kind, x, z, rot_deg, color_bgr=(200, 90, 20), name='синий'):
        local = tube_shape(kind)
        local = local - local.mean(axis=0)
        a = math.radians(rot_deg)
        Rm = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
        self.pts = local @ Rm.T + [x, z]          # мировые (x, z)
        self.kind, self.bgr, self.name = kind, color_bgr, name
        self.held = False


class Scene:
    def __init__(self, seed=0):
        rng = np.random.default_rng(seed)
        base = rng.normal(150, 12, (H // 4, W // 4)).astype(np.float32)
        self.floor_tex = cv2.resize(base, (W, H), interpolation=cv2.INTER_CUBIC)
        self.tubes = []
        self.cubes = []            # (x, z, сторона, bgr) — помехи
        self.true_geom = G.FloorGeometry(None, h=0.154, pitch=21.0)
        self.rng = rng

    def render(self, pose, geom=None):
        X, Z, TH = pose
        img = np.dstack([self.floor_tex * 0.95, self.floor_tex, self.floor_tex * 1.02]).clip(0, 255).astype(np.uint8)
        geom = geom or self.true_geom

        def to_robot(wx, wz):
            dx, dz = wx - X, wz - Z
            c, s = math.cos(TH), math.sin(TH)
            return dx * c - dz * s, dx * s + dz * c

        f = geom.K[0, 0]
        for (cx, cz, a, bgr) in self.cubes:
            rx, rz = to_robot(cx, cz)
            uv = geom.floor_to_pixel(rx, rz, a / 2)
            if uv is None:
                continue
            d = max(0.05, math.hypot(rx, rz - geom.ahead))
            half = f * a / 2 / d
            cv2.rectangle(img, (int(uv[0] - half), int(uv[1] - half)), (int(uv[0] + half), int(uv[1] + half)), bgr, -1)
        for t in self.tubes:
            if t.held:
                continue
            # дальние точки рисуем первыми
            rp = np.array([to_robot(*p) for p in t.pts])
            order = np.argsort(-rp[:, 1])
            for i in order:
                rx, rz = rp[i]
                uv = geom.floor_to_pixel(rx, rz, R)
                if uv is None or not (-50 < uv[0] < W + 50 and -50 < uv[1] < H + 50):
                    continue
                d = math.hypot(rx, rz - geom.ahead, geom.h - R)
                rad = max(1, int(round(f * R / d)))
                shade = 0.72 if (i // 3) % 2 else 1.0          # гофра: тёмные кольца
                col = tuple(int(c * shade) for c in t.bgr)
                cv2.circle(img, (int(round(uv[0])), int(round(uv[1]))), rad, col, -1, cv2.LINE_AA)
        noise = self.rng.normal(0, 4, img.shape)
        return (img + noise).clip(0, 255).astype(np.uint8)


class FakeCam:
    """Как камера ближнего обзора (near_camera_ver_13): pixel_to_floor — по КАЛИБРОВКЕ
    (номинальная, с ошибкой: программа думает 15 см и 20°, а на самом деле иначе)."""

    def __init__(self, scene):
        self.scene = scene
        self.geom = G.FloorGeometry(None)          # программа думает: 15 см, 20°
        self.floor_ok = True

    def pixel_to_floor(self, u, v, y=0.0):
        return self.geom.pixel_to_floor(u, v, 'left', y)


# ============================ 1. детектор ============================
def local_axis(t, wx, wz):
    i = int(np.argmin(np.hypot(t.pts[:, 0] - wx, t.pts[:, 1] - wz)))
    a, b = t.pts[max(0, i - 8)], t.pts[min(len(t.pts) - 1, i + 8)]
    return i, math.hypot(t.pts[i, 0] - wx, t.pts[i, 1] - wz), G.wrap_axis(math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])))


def test_detector(n=200, seed=1, show=False):
    random.seed(seed)
    det = G.TubeDetector(colors_file=None, colors=['синий'])
    errs, phi_errs, misses, false_pos, on_tube = [], [], 0, 0, 0
    kinds = ['прямая', 'дуга', 'сифон', 'S', 'J']
    per_kind = {k: [] for k in kinds}
    for i in range(n):
        sc = Scene(seed + i)
        st = FakeCam(sc)
        kind = kinds[i % len(kinds)]
        x, z = random.uniform(-0.2, 0.2), random.uniform(0.32, 1.1)
        t = Tube(kind, x, z, random.uniform(0, 180))
        sc.tubes.append(t)
        sc.cubes.append((random.choice([-1, 1]) * random.uniform(0.3, 0.5), random.uniform(0.5, 1.0), 0.05, (200, 90, 20)))
        img = sc.render((0, 0, 0))
        obs = det.detect(FramePair(time.monotonic(), img), st)
        tubes = [o for o in obs if math.hypot(o.x - x, o.z - z) < 0.25]
        false_pos += len(obs) - len(tubes)
        if not tubes:
            misses += 1
            continue
        o = tubes[0]
        _, d_on, phi_true = local_axis(t, o.x, o.z)
        errs.append(d_on)
        e_phi = abs(G.wrap_axis(o.phi - phi_true))
        phi_errs.append(e_phi)
        per_kind[kind].append((d_on, e_phi, z))
        on_tube += d_on < R * 1.2
        if show and i < 10:
            cv2.imwrite(os.path.join(HERE, f'_test_det_{i}_{kind}.jpg'), G.annotate(img, obs))
    print(f'ДЕТЕКТОР: {n} кадров, не найдено {misses}, лишних находок {false_pos} (синий кубик рядом в каждом кадре или трубочка, далеко смещённая издалека)')
    if errs:
        print(f'  точка захвата от оси трубки: медиана {np.median(errs) * 1000:.1f} мм, 95 % < {np.percentile(errs, 95) * 1000:.1f} мм;'
              f' на самой трубке (≤ {R * 1.2 * 1000:.0f} мм): {on_tube}/{len(errs)}')
        print(f'  ось в точке захвата: медиана ошибки {np.median(phi_errs):.1f}°, 95 % < {np.percentile(phi_errs, 95):.1f}°')
        for k, v in per_kind.items():
            if v:
                a = np.array(v)
                near, far = a[a[:, 2] < 0.6], a[a[:, 2] >= 0.6]
                fmt = lambda b: f'точка {np.median(b[:, 0]) * 1000:4.1f} мм, ось {np.median(b[:, 1]):4.1f}° ({len(b)})' if len(b) else '—'
                print(f'    {k:7s}: ближе 60 см: {fmt(near)};  дальше: {fmt(far)}')
    print(f'  время поиска на кадр (этот компьютер): {det.last_ms:.0f} мс')
    return misses, errs, phi_errs


# ============================ 2. захват ============================
class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Robot:
    def __init__(self):
        self.X = self.Z = self.TH = 0.0
        self.arm = [115, *TRAVEL_POSE, 120]
        self.arm_target = list(self.arm)

    def side(self, pct):
        a = abs(pct)
        return 0.0 if a <= DEAD else math.copysign(K_TRUE * (a - DEAD), pct)

    def move(self, vl, vr, dt):
        sl, sr = self.side(vl), self.side(vr)
        v, w = (sl + sr) / 2, (sl - sr) / TRACK          # w > 0 — вправо
        self.TH = G.wrap(self.TH + w * dt)
        self.X += v * dt * math.sin(self.TH)
        self.Z += v * dt * math.cos(self.TH)
        return math.degrees(w)

    def step_arm(self, dt):
        for j in range(1, 4):
            d = self.arm_target[j] - self.arm[j]
            self.arm[j] += max(-60 * dt, min(60 * dt, d))
        return all(abs(self.arm[j] - self.arm_target[j]) < 1 for j in range(1, 4))

    def to_robot(self, wx, wz):
        dx, dz = wx - self.X, wz - self.Z
        c, s = math.cos(self.TH), math.sin(self.TH)
        return dx * c - dz * s, dx * s + dz * c


def run_grasps(n=30, seed=7, show=False, verbose=False):
    clock = Clock()
    G.time.monotonic = clock                 # симуляция быстрее реального времени
    random.seed(seed)
    det = G.TubeDetector(colors_file=None, colors=['синий'])
    workspace = tempfile.TemporaryDirectory()
    calib_dir = workspace.name

    # ---- обучение: прямая трубочка поперёк, в 33 см от центра поворота ----
    sc = Scene(seed)
    st_src = FakeCam(sc)
    teach_tube = Tube('прямая', 0.0, 0.33, 90)
    sc.tubes.append(teach_tube)
    img = sc.render((0, 0, 0))
    obs = det.detect(FramePair(clock(), img), st_src)
    ctl = G.GraspController(calib_dir)
    print('ОБУЧЕНИЕ G #1:', ctl.teach(Perception(clock(), obs), [115, 90, 90, 120]))
    print('ОБУЧЕНИЕ G #2:', ctl.teach(Perception(clock(), obs), [115, 128, 62, 120]))
    # где рука хватает на самом деле: истинная точка трубочки под точкой из обучения
    i, _, jaw_phi = local_axis(teach_tube, *ctl.calib.spot[:2])
    jaw = teach_tube.pts[i]                  # робот стоял в (0, 0, 0) → мировые = координаты робота
    print(f'  точка захвата по камере: x {ctl.calib.spot[0] * 100:+.1f} z {ctl.calib.spot[1] * 100:.1f} см, '
          f'φ {ctl.calib.spot[2]:+.0f}°; истинная: x {jaw[0] * 100:+.1f} z {jaw[1] * 100:.1f} см, φ {jaw_phi:+.0f}°')

    results = []
    kinds = ['прямая', 'дуга', 'сифон', 'S', 'J']
    for trial in range(n):
        sc = Scene(seed * 100 + trial)
        cam = FakeCam(sc)
        kind = kinds[trial % len(kinds)]
        dist, brg = random.uniform(0.5, 1.2), math.radians(random.uniform(-25, 25))
        rot = random.uniform(0, 180)
        tube = Tube(kind, dist * math.sin(brg), dist * math.cos(brg), rot)
        sc.tubes.append(tube)
        if random.random() < 0.5:
            sc.cubes.append((random.uniform(-0.6, 0.6), random.uniform(0.3, 1.4), 0.05, (200, 90, 20)))
        rb = Robot()
        odom = Odom(0.006, DEAD, -1.0)
        dt = 0.05
        img = sc.render((rb.X, rb.Z, rb.TH))
        obs = det.detect(FramePair(clock(), img), cam)
        if not obs:
            results.append((kind, 'не увидел', 0.0, 0))
            print(f'  #{trial + 1:2d} {kind:7s} {dist * 100:3.0f} см: детектор не нашёл трубочку с исходной точки '
                  f'(ось {G.wrap_axis(rot):+.0f}° к лучу зрения) — в авто-режиме навигация подъедет / осмотрится')
            continue
        ctl = G.GraspController(calib_dir)
        ctl.reset(obs[0])
        perc = Perception(clock(), obs)
        t0, cmd, arrived, grabbed, closes = clock(), None, True, False, 0
        gyro_bias = random.uniform(-1.5, 1.5)
        last_det = -1
        while clock() - t0 < 90:
            clock.t += dt
            step_i = int(round((clock() - t0) / dt))
            if step_i % 2 == 0 and step_i != last_det:       # камера ~10 кадров/с
                last_det = step_i
                img = sc.render((rb.X, rb.Z, rb.TH))
                obs = det.detect(FramePair(clock() - 0.03, img), cam)
                perc = Perception(clock() - 0.03, obs, near_ok=True)
            st = RobotState(999, 0.0, 0, list(rb.arm), arrived, clock())
            cmd = ctl.step(perc, st, odom, dt)
            if cmd.arm is not None:
                prev_grip = rb.arm_target[3]
                rb.arm_target = [115, *cmd.arm]
                lowered = abs(cmd.arm[0] - ctl.calib.pose[0]) < 2 and abs(cmd.arm[1] - ctl.calib.pose[1]) < 2
                if lowered and cmd.arm[2] < 60 <= prev_grip:          # сжали губки у пола
                    closes += 1
                    for tb in sc.tubes:
                        if tb.held:
                            continue
                        rp = np.array([rb.to_robot(*p) for p in tb.pts])
                        d = np.hypot(rp[:, 0] - jaw[0], rp[:, 1] - jaw[1])
                        k = int(np.argmin(d))
                        a, b = rp[max(0, k - 8)], rp[min(len(rp) - 1, k + 8)]
                        ax = G.wrap_axis(math.degrees(math.atan2(b[0] - a[0], b[1] - a[1])))
                        ok = d[k] < 0.018 and abs(G.wrap_axis(ax - jaw_phi)) < 25
                        if verbose:
                            print(f'    сжал: до оси {d[k] * 1000:.0f} мм, ось {G.wrap_axis(ax - jaw_phi):+.0f}° → {"ВЗЯЛ" if ok else "мимо"}')
                        if ok:
                            tb.held, grabbed = True, True
            arrived = rb.step_arm(dt)
            w = rb.move(cmd.vl, cmd.vr, dt)
            gz = -(w + random.gauss(0, 0.8)) + gyro_bias        # Odom.sign = −1
            odom.update(cmd.vl, cmd.vr, RobotState(999, gz, 0, list(rb.arm), arrived), dt)
            if verbose and cmd.message and cmd.message != getattr(ctl, '_last_print', None):
                ctl._last_print = cmd.message
                print(f'  [{clock() - t0:5.1f} с] {cmd.state:8s} {cmd.message}')
            if cmd.status != 'run':
                break
        status = cmd.status if cmd else 'run'
        truth = 'взята' if grabbed else 'на полу'
        results.append((kind, status, clock() - t0, closes, truth))
        print(f'  #{trial + 1:2d} {kind:7s} {dist * 100:3.0f} см: status={status:4s} фактически {truth:7s} '
              f'сжатий {closes}, {clock() - t0:4.1f} с — {cmd.message}')
    ok = sum(1 for r in results if len(r) > 4 and r[1] == 'done' and r[4] == 'взята')
    wrong = sum(1 for r in results if len(r) > 4 and r[1] == 'done' and r[4] != 'взята')
    print(f'ЗАХВАТ: {ok}/{n} взято и подтверждено; ложных «взята» {wrong}; '
          f'среднее время успешного {np.mean([r[2] for r in results if len(r) > 4 and r[4] == "взята"] or [0]):.1f} с')
    for k in kinds:
        rr = [r for r in results if r[0] == k]
        print(f'    {k:7s}: {sum(1 for r in rr if len(r) > 4 and r[4] == "взята")}/{len(rr)}')
    workspace.cleanup()
    return ok, wrong, results


if __name__ == '__main__':
    n = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 25
    show = '--show' in sys.argv
    test_detector(200, show=show)
    ok, wrong, _ = run_grasps(n, show=show, verbose='-v' in sys.argv)
    sys.exit(0 if ok > 0 and wrong == 0 else 1)
