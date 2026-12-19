#!/usr/bin/env python3
"""
test_calc_auto_ver_13.py — захват по расчёту ВНУТРИ настоящего авто-режима комплекса (AutoMode + Navigator).

Перенесено из версии Егора (tests/test_cube_auto.py) и подогнано под комплекс 13: здесь есть этап РАЗМЕЩЕНИЕ,
поэтому проверяется и он. Сцена, камера, рука и корпус — из test_calc_grasp_ver_13.py (симулятор, без железа).

Что проверяется:
  1. автомат сам включает захват, понимает этапы и статусы, предмет реально взят (ГОТОВО);
  2. предмет пропал во время подъезда → автомат возвращается в ПОИСК, а не зависает;
  3. РАЗМЕЩЕНИЕ по позе U (place_mode='pose'): после захвата рука кладёт предмет и снова ПОИСК;
  4. сборка в главной программе: --grasp calc без arm_geometry.json → честное предупреждение и захват по обучению;
     с замерами руки → захват по расчёту (+ предупреждение, пока frames.json не замерен).

Запуск:  python3 test_calc_auto_ver_13.py [число_прогонов]
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto', 'robot_main_ver_13'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
# --- конец вставки ---

import json
import os
import shutil
import sys
import tempfile
import time

import test_calc_grasp_ver_13 as T  # noqa: E402  (сцена, камера, рука, корпус)
from calc_grasp_ver_13 import CalcGraspController, PlaceCalib  # noqa: E402
from auto_mode_ver_13 import AutoMode  # noqa: E402
from nav_ver_13 import Navigator  # noqa: E402


class StubVision:
    max_hz = 10.0
    name = 'sim'
    detector = None

    def start(self): pass
    def stop(self): pass
    def process(self): return None


def run(seed, vanish_at=None, limit_s=150.0, place_pose=None):
    sim = T.Sim(seed)
    real = time.monotonic
    time.monotonic = sim.clock
    try:
        nav = Navigator(calib_dir='/nonexistent')
        place = PlaceCalib(None)
        place.place_pose = place_pose
        ctrl = CalcGraspController(T.FRAMES, T.NOMINAL, cfg={'object_height_cm': T.OBJ_H}, navigator=nav,
                                   clock=sim.clock, place_calib=place)
        auto = AutoMode(StubVision(), nav, ctrl, odom=sim.odom)
        if place_pose:
            auto.place_mode = 'pose'
        states, last_perc_t, placed_t = [], -1.0, None
        while sim.t < limit_s:
            st = sim.state()
            if sim.t - last_perc_t >= 0.1 - 1e-9:
                auto.worker.perc, last_perc_t = sim.perception(), sim.t
            if vanish_at is not None and sim.t >= vanish_at and not sim.cube_taken:
                sim.cube = [1e6, 1e6]                                      # предмет «унесли»
            cmd = auto.step(st, T.DT)
            if not states or states[-1] != auto.state:
                states.append(auto.state)
            sim.move(cmd.vl, cmd.vr)
            sim.move_arm(cmd.arm)
            sim.t += T.DT
            if auto.state == 'ГОТОВО' and sim.cube_taken:
                break
            if place_pose and auto.placed_count >= 1:
                placed_t = sim.t
                break
        return {'states': states, 'taken': sim.cube_taken, 'done': auto.done_count, 'placed': auto.placed_count,
                't': sim.t, 'arm': list(sim.arm), 'placed_t': placed_t}
    finally:
        time.monotonic = real


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 8
    fails = []
    print(f'1. {n} прогонов через AutoMode (предмет {T.OBJ_H:g} см, виден с начала):')
    ok = 0
    for i in range(n):
        r = run(300 + i)
        good = r['taken'] and r['done'] == 1 and r['states'][-1] == 'ГОТОВО'
        ok += good
        if not good:
            fails.append(f'seed {300 + i}: {r}')
    print(f'  успешно {ok}/{n}; пример цепочки этапов: ' + ' → '.join(run(300)['states']))
    if ok < n - 1:
        fails.append(f'слишком много провалов: {ok}/{n}')

    r = run(300, vanish_at=4.0, limit_s=40.0)
    back = 'ПОИСК' in r['states'][2:] and not r['taken']
    print('2. Предмет пропал на 4-й секунде: ' + ' → '.join(r['states']) + ('   ok: вернулся в ПОИСК' if back else '   ОШИБКА'))
    if not back:
        fails.append('после пропажи предмета автомат не вернулся в ПОИСК')

    pose = (100, 60)
    r = run(301, place_pose=pose, limit_s=200.0)
    okp = r['placed'] == 1 and 'РАЗМЕЩЕНИЕ' in r['states'] and r['states'][-1] == 'ПОИСК'
    print('3. РАЗМЕЩЕНИЕ по позе U: ' + ' → '.join(r['states']) + ('   ok' if okp else f'   ОШИБКА {r}'))
    if not okp:
        fails.append('РАЗМЕЩЕНИЕ с захватом по расчёту не завершилось')

    print('4. Сборка в главной программе (--grasp calc)')
    import robot_main_ver_13 as M
    d = tempfile.mkdtemp()
    try:
        warn = []
        g = M.make_grasp('calc', d, None, warn)
        ok1 = type(g).__name__ == 'GraspController' and any('по расчёту недоступен' in w for w in warn)
        print('  без arm_geometry.json: ' + ('ok — ' + warn[0][:90] + '…' if ok1 else f'ОШИБКА {warn}'))
        if not ok1:
            fails.append('без замеров руки должен быть захват по обучению и предупреждение')
        T.NOMINAL.save(os.path.join(d, 'arm_geometry.json'))
        warn = []
        g = M.make_grasp('calc', d, None, warn)
        ok2 = isinstance(g, CalcGraspController) and any('frames.json' in w for w in warn)
        print('  с рукой, без frames.json: ' + ('ok — собран, предупреждает про frames.json' if ok2 else f'ОШИБКА {warn}'))
        if not ok2:
            fails.append('с замерами руки должен собраться CalcGraspController с предупреждением про frames.json')
        T.FRAMES.save(d)
        with open(os.path.join(d, 'grasp_calib.json'), 'w', encoding='utf-8') as f:
            json.dump({'spot': [0.0, 0.3, 0.0], 'pose': [80, 70], 'place_pose': None, 'grip_open': 110,
                       'grip_closed': 45}, f)
        warn = []
        g = M.make_grasp('calc', d, None, warn)
        ok3 = isinstance(g, CalcGraspController) and not warn and g.calib.grip_open == 110
        msg = g.teach_place([115, 70, 120, 110])
        saved = json.load(open(os.path.join(d, 'grasp_calib.json'), encoding='utf-8'))
        ok4 = saved['place_pose'] == [70, 120] and saved['pose'] == [80, 70] and saved['spot'] == [0.0, 0.3, 0.0]
        print('  со всеми калибровками: ' + ('ok — без предупреждений, губки из grasp_calib.json' if ok3 else f'ОШИБКА {warn}'))
        print('  U (поза «Размещение») не стирает обучение G: ' + ('ok' if ok4 else f'ОШИБКА {saved}'))
        if not (ok3 and ok4):
            fails.append('сборка со всеми калибровками / U')
        ok5 = type(M.make_grasp('taught', d, None, [])).__name__ == 'GraspController'
        print('  --grasp taught: ' + ('ok — прежний захват по обучению' if ok5 else 'ОШИБКА'))
        if not ok5:
            fails.append('--grasp taught')
    finally:
        shutil.rmtree(d, ignore_errors=True)
    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if not fails else 'ПРОВАЛЕНО:\n  ' + '\n  '.join(fails))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
