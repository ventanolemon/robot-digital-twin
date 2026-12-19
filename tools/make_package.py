# -*- coding: utf-8 -*-
"""Сборка ZIP-пакета проекта для передачи на другой компьютер.

В пакет входят исходники, модель, источники, тесты, журнал и симулятор. Не входят виртуальное
окружение и кэши Python. Из out/ добавляются экспортированные модели и результаты проверки.

Запуск: python tools/make_package.py [имя_файла.zip]
"""
import os
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOP = 'robot-digital-twin'
INCLUDE = ('README.md', 'CHANGELOG.md', 'NAVIGATION.md', 'SONARS.md', 'INTEGRATION.md', 'run_unified.py', 'start_unified.cmd',
           'start_13_3_sonar.cmd', 'requirements.txt', 'run_demo.py', 'run_grasp.py', 'run_viewer.py',
           'run_vision_grasp.py', 'run_near_pick.py', 'start_near_pick.cmd', 'start_sim.cmd',
           'lab_near/near_pick.py', 'lab_near/pick_control.py', 'lab_near/angles.csv',
           'lab_near/README.md', 'lab_near/check_ring.py', 'lab_near/near_check.py',
           'model', 'sources', 'tools', 'twin', 'tests', 'viewer', 'logs', 'start_4wd.cmd', 'start_13_3.cmd')
EXTRA = ('out/memory/collection.mp4', 'out/memory/results.json', 'out/memory/timeline.svg', 'out/memory/comparison.md',
         'out/grip/results.csv', 'out/grip/results.json', 'out/grip/comparison.md', 'out/grip/navigation.json',
         'out/braking/results.csv', 'out/braking/results.json', 'out/braking/comparison.md',
         'out/tyres/results.csv', 'out/tyres/results.json', 'out/tyres/comparison.md', 'out/tyres/timeseries.csv',
         'out/mjcf/photo_review.png', 'out/photo_audit.json', 'out/grasp/results.json', 'out/grasp/pop_tube/results.json', 'out/near_pick/results.json',
         'out/vision_grasp/report.md', 'out/vision_grasp/results.json', 'out/vision_grasp/vision-4wd.zip', 'out/successful-collections.mp4',
         'out/oval-cameras.mp4', 'out/corrugation.mp4',
         'out/mjcf/robot_v6.xml', 'out/mjcf/robot_ont.xml',
         'out/mjcf/4WD.glb', 'out/mjcf/overview.png', 'out/mjcf/assembly.png',
         'out/mjcf/upper.png', 'out/mjcf/lower.png', 'out/mjcf/fittings.png',
         'out/mjcf/robot_4wd_bump.xml', 'out/mjcf/view_iso.png', 'out/mjcf/suspension.png',
         'out/mjcf/front_unit.png', 'out/mjcf/wheel.png', 'out/mjcf/cam_near.png', 'out/mjcf/cam_far.png', 'out/mjcf/view_side.png')
SKIP_DIRS = {'.venv', '__pycache__', '.git', 'out', 'build'}
SKIP_EXT = ('.pyc', '.pyo', '.zip')


def files():
    """Файлы пакета: по одному из INCLUDE и всё содержимое папок из INCLUDE."""
    for name in INCLUDE:
        path = os.path.join(ROOT, name)
        if os.path.isfile(path):
            yield path
        elif os.path.isdir(path):
            for base, dirs, names in os.walk(path):
                dirs[:] = sorted(d for d in dirs if d not in SKIP_DIRS)
                for n in sorted(names):
                    if not n.endswith(SKIP_EXT):
                        yield os.path.join(base, n)
        else:
            print('нет: %s' % name, file=sys.stderr)
    for name in EXTRA:
        path = os.path.join(ROOT, name)
        if os.path.isfile(path):
            yield path


def main():
    out = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, TOP + '.zip'))
    count = total = 0
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for path in files():
            rel = os.path.relpath(path, ROOT).replace(os.sep, '/')
            z.write(path, TOP + '/' + rel)
            count += 1
            total += os.path.getsize(path)
    print('файлов: %d, исходный размер %.2f МБ, архив %.2f МБ' % (count, total / 1048576.0, os.path.getsize(out) / 1048576.0))
    print(out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
