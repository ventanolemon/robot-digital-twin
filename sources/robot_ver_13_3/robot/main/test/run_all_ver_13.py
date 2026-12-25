#!/usr/bin/env python3
"""
run_all_ver_13.py — все проверки комплекса без робота одной командой (идея из версии Егора, tests/run_all.py).

  python3 test/run_all_ver_13.py           все проверки (несколько минут на Pi, ~2 мин на ПК)
  python3 test/run_all_ver_13.py --quick   то же, но замкнутый контур захвата — 10 прогонов вместо 30

Нужен робот? Нет: связь, зрение и захват проверяются на поддельных кадрах и симуляторе.
Тесты, которым нужен робот (test/wheels/Test_5.py, test/vision/vision_check_ver_13.py), сюда не входят.
"""
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    quick = '--quick' in sys.argv
    n = '10' if quick else '30'
    tests = [
        ('обратная связь и гомография штатного комплекса', ['test_running_stack.py']),
        ('контрольные точки и удержание CH8', ['manipulator/test_point_grasp_ver_13.py']),
        ('ручной пульт и точки по мВ', ['manipulator/test_point_mv.py']),
        ('запись обратной связи', ['manipulator/test_point_feedback_sample.py']),
        ('синхронизация с работающим наблюдателем', ['manipulator/test_point_observer.py']),
        ('видимая часть обода для контрольных точек', ['vision/test_point_band.py']),
        ('связь с Uno, пульт, одометрия', ['link/test_link_ver_13.py']),
        ('зрение по пропорциям', ['vision/test_vision_object_ver_13.py']),
        ('обратная кинематика и траектория', ['manipulator/test_arm_planner_ver_13.py']),
        ('калибровка руки', ['manipulator/test_calibrate_arm_ver_13.py']),
        ('захват по расчёту (замкнутый контур)', ['manipulator/test_calc_grasp_ver_13.py', n]),
        ('захват по расчёту в авто-режиме', ['manipulator/test_calc_auto_ver_13.py', '4' if quick else '8']),
        ('захват трубочки по обучению', ['manipulator/test_grasp_ver_13.py', '3' if quick else '25']),
    ]
    bad = []
    for title, cmd in tests:
        t0 = time.monotonic()
        p = subprocess.run([sys.executable, os.path.join(HERE, cmd[0])] + cmd[1:], capture_output=True, text=True)
        out = (p.stdout + p.stderr).strip().splitlines()
        ok = p.returncode == 0
        summary = next((line for line in out if line.startswith('ЗАХВАТ:')), out[-1] if out else '')
        print(f'{"ok  " if ok else "ОШИБКА"}  {title:40s} {time.monotonic() - t0:5.0f} с   {summary}')
        if not ok:
            bad.append(title)
            print('      ' + '\n      '.join(out[-15:]))
    print('\nВСЕ ПРОВЕРКИ ПРОЙДЕНЫ' if not bad else '\nПРОВАЛЕНО: ' + ', '.join(bad))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
