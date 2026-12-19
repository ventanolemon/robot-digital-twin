#!/usr/bin/env python3
"""
test_calibrate_arm_ver_13.py — calib/manipulator/calibrate_arm_ver_13.py без робота: поддельная связь и «линейка» (ответы считаются из истинной
геометрии руки с шумом 3 мм).

Проверяет: режим arm целиком (позы → замеры → подгонка → файл; руку двигают плавно и в пределах серв), CSV-режим,
отказ записать при грубо ошибочном замере, frames (значения по умолчанию на Enter), trim (среднее и накопление), show.

Запуск:  python3 test/manipulator/test_calibrate_arm_ver_13.py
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

import contextlib
import io
import json
import math
import os
import re
import sys
import tempfile


import numpy as np  # noqa: E402

from robot_common_ver_13 import ARM_SPEED, LIMITS  # noqa: E402
from frames_ver_13 import Frames  # noqa: E402
from arm_kinematics_ver_13 import ArmGeometry  # noqa: E402
import calibrate_arm_ver_13 as C  # noqa: E402

TRUTH = ArmGeometry(l1=11.5, l2=13.2, shoulder_h=9.0, q1_zero=100, q1_sign=-1, q2_zero=80, q2_sign=1, calibrated=True)
FAILS = []


def check(name, ok, info=''):
    print(('  ok   ' if ok else '  ОШИБКА ') + name + (f'  {info}' if info else ''))
    if not ok:
        FAILS.append(name)


class FakeTime:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def sleep(self, s):
        self.t += s


class FakeLink:
    def __init__(self):
        self.sent = []

    def send(self, vl, vr, angles):
        self.sent.append(list(angles))

    def poll(self):
        pass


def quiet(fn, *a, **k):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        r = fn(*a, **k)
    return r, buf.getvalue()


def geom_err(g):
    rng = np.random.default_rng(9)
    return float(np.mean([math.hypot(g.fk(a, b)[1][0] - TRUTH.fk(a, b)[1][0], g.fk(a, b)[1][1] - TRUTH.fk(a, b)[1][1])
                          for a, b in rng.uniform(40, 140, (100, 2))]))


def main():
    rng = np.random.default_rng(5)
    ruler = lambda q1, q2, bad=0.0: tuple(v + rng.normal(0, 0.3) + bad for v in TRUTH.fk(q1, q2)[1])  # noqa: E731
    C.time = FakeTime()

    # --- arm целиком с поддельной связью
    d = tempfile.mkdtemp()
    link, asked = FakeLink(), []

    def ask(prompt):
        asked.append(prompt)
        m = re.search(r'нижний (\d+)°, средний (\d+)°', prompt)
        q1, q2 = int(m.group(1)), int(m.group(2))
        if (q1, q2) == (45, 90):
            return 'п'                                              # одну позу пропускаем (упирается)
        r, z = ruler(q1, q2)
        return f'{r:.1f} {z:.1f}'.replace('.', ',')                 # с запятой, как печатает человек
    g, out = quiet(C.run_arm, link, ask, d)
    check('arm: геометрия подогнана и записана', g is not None and os.path.exists(os.path.join(d, 'arm_geometry.json')))
    check('arm: ошибка положения губок по всей области < 0.6 см', g is not None and geom_err(g) < 0.6, f'({geom_err(g):.2f} см)' if g else '')
    check('arm: записанный файл читается и помечен calibrated', ArmGeometry.load(os.path.join(d, 'arm_geometry.json')).calibrated)
    n_used = int(re.search(r'Подгонка по (\d+) замерам', out).group(1))
    check('arm: пропущенная поза не попала в замеры (13 поз − 1 пропущена = 12)', n_used == len(C.POSES) - 1 == 12, f'(в подгонке {n_used})')
    step = ARM_SPEED / 2 * 0.05 + 1e-9
    jumps = [max(abs(b[i] - a[i]) for i in (1, 2, 3)) for a, b in zip(link.sent, link.sent[1:])]
    check('arm: рука идёт плавно (шаг за 50 мс не больше ARM_SPEED/2)', max(jumps) <= step, f'(макс. шаг {max(jumps):.2f}°)')
    check('arm: углы в пределах серв', all(LIMITS[1][0] <= a[1] <= LIMITS[1][1] and LIMITS[2][0] <= a[2] <= LIMITS[2][1] for a in link.sent))
    check('arm: в конце рука возвращена в «домой»', abs(link.sent[-1][1] - 90) < 0.1 and abs(link.sent[-1][2] - 90) < 0.1)

    # --- грубо неверный замер → отказ
    d2 = tempfile.mkdtemp()
    samples = []
    for i, (q1, q2) in enumerate(C.POSES[:10]):
        r, z = ruler(q1, q2, bad=9.0 if i in (2, 5) else 0.0)
        samples.append((q1, q2, r, z))
    g2, out2 = quiet(C.fit_and_save, samples, d2)
    check('два грубо неверных замера (+9 см) → файл НЕ записан', g2 is None and not os.path.exists(os.path.join(d2, 'arm_geometry.json')) and 'НЕ записано' in out2)
    # --- CSV
    csvp = os.path.join(d2, 'poses.csv')
    with open(csvp, 'w', encoding='utf-8') as fh:
        fh.write('нижний,средний,r,z\n')
        for q1, q2 in C.POSES[:10]:
            r, z = ruler(q1, q2)
            fh.write(f'{q1},{q2},{r:.2f},{z:.2f}\n')
    rows = C.load_csv(csvp)
    g3, _ = quiet(C.fit_and_save, rows, d2)
    check('CSV: заголовок пропущен, 10 строк, подгонка записана', len(rows) == 10 and g3 is not None and geom_err(g3) < 0.6)
    g4, out4 = quiet(C.run_arm, None, lambda p: 'к', tempfile.mkdtemp())
    check('меньше 6 замеров → ничего не записано', g4 is None and 'минимум 6' in out4)

    # --- frames
    d5 = tempfile.mkdtemp()
    answers = iter(['', '', '12.5', '18', '5', '-3', ''])           # Enter — оставить; арм позади объектива на 3 см
    f, _ = quiet(C.run_frames, lambda p: next(answers), d5)
    f2 = Frames.load(d5)
    check('frames: записан, Enter оставляет значения по умолчанию',
          f2.calibrated and abs(f2.cam_z_m - Frames().cam_z_m) < 1e-9 and abs(f2.cam_pitch_deg - 18) < 1e-9
          and abs(f2.arm_ahead_of_cam_cm + 3) < 1e-9 and abs(f2.arm_right_of_cam_cm - 5) < 1e-9)
    check('frames: слепая зона посчитана (12.5 см, 18° → 13.7 см)', abs(f2.blind_cm() - 13.7) < 0.1, f'({f2.blind_cm():.1f})')

    # --- trim
    d6 = tempfile.mkdtemp()
    it = iter(['0,8 0,2', '1.0 -0.2', ''])
    cfg, _ = quiet(C.run_trim, lambda p: next(it), d6)
    check('trim: среднее по попыткам (0.9; 0.0)', cfg is not None and abs(cfg['bias_y_cm'] - 0.9) < 1e-9 and abs(cfg['bias_r_cm']) < 1e-9)
    it = iter(['0.5 0.5', ''])
    cfg2, _ = quiet(C.run_trim, lambda p: next(it), d6)
    check('trim: повторный запуск накапливает (1.4; 0.5)', abs(cfg2['bias_y_cm'] - 1.4) < 1e-9 and abs(cfg2['bias_r_cm'] - 0.5) < 1e-9)
    check('trim: пустой ввод файл не меняет', quiet(C.run_trim, lambda p: '', d6)[0] is None
          and json.load(open(os.path.join(d6, 'calc_grasp.json')))['bias_y_cm'] == 1.4)

    # --- show
    _, o = quiet(C.show, tempfile.mkdtemp())
    check('show: пустая папка — честно «НЕ замерен»', o.count('НЕ замерен') >= 2)
    _, o = quiet(C.show, d)
    check('show: с замеренной рукой печатает полосу достижимости', 'достаёт на r =' in o)

    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if not FAILS else f'ПРОВАЛЕНО: {len(FAILS)}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
