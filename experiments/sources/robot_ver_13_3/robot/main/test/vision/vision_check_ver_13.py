#!/usr/bin/env python3
"""
vision_check_ver_13.py — проверка модуля зрения по договору vision_api_ver_13.py (без Uno).

  python3 vision_check_ver_13.py                               # зрение по умолчанию, настоящие камеры
  python3 vision_check_ver_13.py --vision vision_team          # модуль команды
  python3 vision_check_ver_13.py --vision vision_team --sim    # на кадрах симуляции (2 трубочки)
  python3 vision_check_ver_13.py --seconds 20 --save           # + сохранить кадры с разметкой в vision_check/

Что проверяется: модуль создаётся и запускается; process() не висит дольше 0.5 с; частота;
у целей правильные поля и единицы (метры, градусы, время); near_ok/far_ok. В конце — итог.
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

import argparse
import math
import os
import time

from robot_common_ver_13 import TubeObs
from vision_api_ver_13 import VisionFrame, load_vision

HERE = os.path.dirname(os.path.abspath(__file__))


def check_obs(o, kind, problems):
    if not isinstance(o, TubeObs):
        problems.add(f'{kind}: цель не TubeObs (используйте near_obs/far_obs)')
        return
    if kind == 'near':
        if not (-1.5 < o.x < 1.5 and 0.05 < o.z < 3.0):
            problems.add(f'near: x={o.x:.2f}, z={o.z:.2f} — похоже, не метры или не система «робот»')
        if not -90.001 <= o.phi <= 90.001:
            problems.add(f'near: phi={o.phi:.0f} вне −90…90°')
    else:
        if abs(o.bearing) > 60:
            problems.add(f'far: пеленг {o.bearing:.0f}° — шире обзора веб-камеры')
    if not 0 <= o.conf <= 1:
        problems.add(f'{kind}: conf={o.conf} вне 0…1')
    if o.t and abs(time.monotonic() - o.t) > 5:
        problems.add(f'{kind}: t не похоже на time.monotonic() (разница {time.monotonic() - o.t:.0f} с)')


def main():
    ap = argparse.ArgumentParser(description='Проверка модуля зрения v10')
    ap.add_argument('--vision', default='vision_default_ver_13')
    ap.add_argument('--calib', default=CALIB_DATA_DIR)
    ap.add_argument('--sim', action='store_true')
    ap.add_argument('--seconds', type=float, default=10)
    ap.add_argument('--save', action='store_true')
    a = ap.parse_args()

    world = None
    if a.sim:
        from sim_ver_13 import SIM_DIR, SimWorld
        world = SimWorld(1)
        with world.lock:                       # повернуть робота к синей трубочке (3.0, 2.9)
            world.th = math.atan2(3.0 - world.x, 2.9 - world.z)
            world.last_cmd = 0
        world.write_calib(SIM_DIR)
        a.calib = SIM_DIR
    v = load_vision(a.vision, a.calib, sim=world)
    print(f'Модуль: {a.vision} ({getattr(v, "name", "?")}), max_hz = {getattr(v, "max_hz", "?")}')
    v.start()
    problems, n, n_near, n_far, worst, t_end = set(), 0, 0, 0, 0.0, time.monotonic() + a.seconds
    last_print = 0.0
    try:
        while time.monotonic() < t_end:
            t0 = time.monotonic()
            fr = v.process()
            dt = time.monotonic() - t0
            worst = max(worst, dt)
            if dt > 0.5:
                problems.add(f'process() шёл {dt:.2f} с (> 0.5 с)')
            if fr is None:
                time.sleep(0.01)
                continue
            if not isinstance(fr, VisionFrame):
                problems.add('process() вернул не VisionFrame')
                continue
            n += 1
            n_near += bool(fr.near)
            n_far += bool(fr.far)
            for o in fr.near:
                check_obs(o, 'near', problems)
            for o in fr.far:
                check_obs(o, 'far', problems)
            if t0 - last_print > 1:
                last_print = t0
                nt = fr.near[0] if fr.near else None
                ft = fr.far[0] if fr.far else None
                print(f'  ближняя {"OK " if fr.near_ok else "НЕТ"} {len(fr.near)} цел.'
                      + (f' ({nt.color} x {nt.x * 100:+.0f} z {nt.z * 100:.0f} см, ось {nt.phi:+.0f}°)' if nt else '')
                      + f' | дальняя {"OK " if fr.far_ok else "НЕТ"} {len(fr.far)} цел.'
                      + (f' ({ft.color} {ft.bearing:+.0f}°' + (f' ~{ft.dist:.1f} м' if ft.dist_known else '') + ')' if ft else '')
                      + (f' | {v.status()}' if hasattr(v, 'status') else ''))
            time.sleep(max(0.0, 1.0 / max(1.0, getattr(v, 'max_hz', 10)) - (time.monotonic() - t0)))
        if a.save and hasattr(v, 'images'):
            import cv2
            os.makedirs(os.path.join(LOG_DIR, 'vision_check'), exist_ok=True)
            for k, img in v.images().items():
                p = os.path.join(LOG_DIR, 'vision_check', f'{k}.jpg')
                cv2.imwrite(p, img)
                print(f'  кадр: {p}')
    finally:
        v.stop()
    rate = n / a.seconds
    print(f'\nИтог: {n} результатов за {a.seconds:.0f} с ({rate:.1f} Гц), с целями вблизи — {n_near}, вдали — {n_far}; '
          f'самый долгий process() {worst * 1000:.0f} мс.')
    if rate < 2:
        problems.add(f'частота {rate:.1f} Гц — мало (нужно ≥ 3 Гц, иначе захват неточен)')
    for p in sorted(problems):
        print('  ЗАМЕЧАНИЕ:', p)
    print('Модуль соответствует договору.' if not problems else 'Есть замечания — см. выше.')


if __name__ == '__main__':
    main()
