#!/usr/bin/env python3
"""
test_arm_planner.py — математика руки без железа:
  1. прямая и обратная кинематика (IK ↔ FK);
  2. подгонка геометрии по замерам линейкой с шумом (то, что делает calib/manipulator/calibrate_arm_ver_13.py);
  3. системы координат: камера → робот → рука, доворот корпуса, слепая зона;
  4. траектория захвата: пределы серв, высота над полом, плавность, конечная точка, защита;
  5. проигрыватель траектории: время стоит, пока рука не успевает.

Запуск:  python3 test/manipulator/test_arm_planner_ver_13.py
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto', 'calib/manipulator'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
# --- конец вставки ---

import math
import os
import sys


import numpy as np  # noqa: E402

from arm_planner_ver_13 import Trajectory, TrajectoryPlayer  # noqa: E402
from robot_common_ver_13 import GRIP_CLOSED, LIMITS  # noqa: E402
from frames_ver_13 import Frames, blind_zone_cm  # noqa: E402
from arm_kinematics_ver_13 import ArmGeometry, fit_geometry  # noqa: E402
from arm_planner_ver_13 import GeometryNotCalibrated, Planner  # noqa: E402

Q1, Q2 = LIMITS[1], LIMITS[2]
# «истинная» рука для проверок (в реальности — то, что покажет линейка)
TRUTH = ArmGeometry(l1=11.5, l2=13.2, shoulder_h=9.0, q1_zero=100, q1_sign=-1, q2_zero=80, q2_sign=1, calibrated=True)
FAILS = []


def check(name, ok, info=''):
    print(('  ok   ' if ok else '  ОШИБКА ') + name + (f'  {info}' if info else ''))
    if not ok:
        FAILS.append(name)


def t_ik_fk():
    rng = np.random.default_rng(1)
    pl, n, bad = Planner(TRUTH), 0, 0
    for _ in range(400):
        q1, q2 = rng.uniform(30, 150), rng.uniform(30, 150)
        _, (tx, tz), _ = TRUTH.fk(q1, q2)
        sols = pl.solve(tx, tz) if tz > 0 else None
        if not sols:
            continue
        n += 1
        err = min(math.hypot(TRUTH.fk(s['q1'], s['q2'])[1][0] - tx, TRUTH.fk(s['q1'], s['q2'])[1][1] - tz) for s in sols)
        bad += err > 1e-6
    check('IK совпадает с FK', bad == 0 and n > 50, f'({n} точек)')


def t_fit():
    rng = np.random.default_rng(2)
    samples = []
    for _ in range(10):
        q1, q2 = rng.uniform(40, 140), rng.uniform(40, 140)
        _, (tx, tz), _ = TRUTH.fk(q1, q2)
        samples.append((q1, q2, tx + rng.normal(0, 0.3), tz + rng.normal(0, 0.3)))
    g, res = fit_geometry(samples, verbose=False)
    perr = np.mean([math.hypot(g.fk(a, b)[1][0] - TRUTH.fk(a, b)[1][0], g.fk(a, b)[1][1] - TRUTH.fk(a, b)[1][1])
                    for a, b in rng.uniform(40, 140, (200, 2))])
    check('подгонка по замерам с шумом 3 мм', perr < 0.6, f'(ошибка положения губок {perr:.2f} см, знаки {g.q1_sign:+d}{g.q2_sign:+d})')


def t_frames():
    f = Frames(cam_x_m=0.0, cam_z_m=0.12, arm_right_of_cam_cm=5.0, arm_ahead_of_cam_cm=3.0)
    r, y = f.cam_ground_to_arm(22.0, 8.0)
    check('камера → рука: D=22, X=8 → r=19, y=3', abs(r - 19.0) < 1e-9 and abs(y - 3.0) < 1e-9, f'({r:.2f}, {y:.2f})')
    rng = np.random.default_rng(3)
    ok = True
    for _ in range(50):
        f2 = Frames(arm_ahead_of_cam_cm=rng.uniform(-8, 8), arm_yaw_deg=rng.uniform(-10, 10))
        x, z = rng.uniform(-0.3, 0.3), rng.uniform(0.1, 0.9)
        ok &= math.dist(f2.arm_to_robot(*f2.robot_to_arm(x, z)), (x, z)) < 1e-9
    check('робот → рука → робот: тождество (с учётом угла плоскости руки)', ok)
    ok, n = True, 0
    for _ in range(100):
        f2 = Frames(arm_ahead_of_cam_cm=rng.uniform(-8, 8), arm_yaw_deg=rng.uniform(-8, 8))
        x, z = rng.uniform(-0.4, 0.4), rng.uniform(0.2, 0.9)
        d = f2.turn_to_align(x, z)
        if d is None:
            continue
        n += 1
        a = math.radians(d)
        y = f2.robot_to_arm(x * math.cos(a) - z * math.sin(a), x * math.sin(a) + z * math.cos(a))[1]
        ok &= abs(y) < 1e-4
    check('доворот корпуса кладёт цель в плоскость руки (y = 0)', ok and n > 80, f'({n} точек)')
    d = Frames().turn_to_align(0.0, 0.5)
    check('камера левее руки на 5 см: цель прямо перед камерой → довернуть ВЛЕВО', d is not None and -8 < d < -4, f'({d:+.1f}°)')
    check('цель сбоку ближе оси руки → доворотом не поймать (None)', Frames().turn_to_align(0.5, 0.02) is None)
    check('слепая зона 12.5 см при наклоне 18° ≈ 13.7 см', abs(blind_zone_cm(12.5, 18) - 13.7) < 0.1, f'({blind_zone_cm(12.5, 18):.1f})')


def t_plan():
    pl = Planner(TRUTH)
    lim = pl.reach_limits(0.5)
    check('полоса достижимости на уровне пола существует', lim is not None, f'({lim[0]:.1f}…{lim[1]:.1f} см)' if lim else '')
    r = (lim[0] + lim[1]) / 2
    tr = pl.plan_pick(r, 0.5)
    ks = tr.keys
    jump = max(max(abs(b[1] - a[1]), abs(b[2] - a[2])) / max(b[0] - a[0], 1e-6) for a, b in zip(ks, ks[1:]) if b[0] - a[0] > 1e-3)
    inlim = all(Q1[0] <= k[1] <= Q1[1] and Q2[0] <= k[2] <= Q2[1] for k in ks)
    tipz = min(TRUTH.fk(k[1], k[2])[1][1] for k in ks)
    close = [k for k in ks if abs(k[3] - GRIP_CLOSED) < 1][0]
    tx, tz = TRUTH.fk(close[1], close[2])[1]
    check('траектория: пределы серв', inlim)
    check('траектория: скорость суставов не выше 25°/с', jump < 26, f'({jump:.0f}°/с)')
    check('траектория: губки не уходят под пол', tipz > -0.35, f'(мин. {tipz:.2f} см)')
    check('траектория: в момент сжатия губки в точке объекта', abs(tx - r) < 0.05 and abs(tz - 0.5) < 0.05, f'({tx:.2f}; {tz:.2f})')
    check('траектория: возвращается в позу переезда', tuple(round(v) for v in tr.at(tr.duration)[:2]) == (90, 90))
    try:
        Planner(ArmGeometry()).plan_pick(15, 0.5)
        check('незамеренная геометрия → отказ', False)
    except GeometryNotCalibrated:
        check('незамеренная геометрия → отказ', True)
    try:
        pl.plan_pick(lim[1] + 20, 0.5)
        check('недостижимая точка → отказ', False)
    except ValueError as e:
        check('недостижимая точка → отказ', 'вне досягаемости' in str(e))


def t_player():
    tr = Trajectory([(0.0, 90, 90, 120), (2.0, 110, 70, 120)])
    p = TrajectoryPlayer(lag_limit_deg=5.0, stall_s=1.0)
    p.start(tr)
    out = [p.step(0.5) for _ in range(4)]
    check('проигрыватель: доходит до конца за 2 с', p.done and abs(out[-1][0] - 110) < 1e-9 and abs(out[-1][1] - 70) < 1e-9)
    p.start(tr)
    t0 = p.t
    p.step(0.5, actual=(60, 60))                       # рука далеко от цели
    check('проигрыватель: время стоит, пока рука отстаёт', p.t == t0 and p.waited > 0)
    for _ in range(3):
        p.step(0.5, actual=(60, 60))
    check('проигрыватель: застревание фиксируется', p.stalled)
    p.step(0.5, actual=p.traj.at(p.t)[:2])
    check('проигрыватель: время идёт, когда рука догнала', p.t > t0 and p.waited == 0)


def main():
    for name, fn in (('кинематика', t_ik_fk), ('подгонка геометрии', t_fit), ('системы координат', t_frames),
                     ('траектория', t_plan), ('проигрыватель', t_player)):
        print(name)
        fn()
    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if not FAILS else f'ПРОВАЛЕНО: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
