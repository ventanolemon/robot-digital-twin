# -*- coding: utf-8 -*-
"""Сборка ZIP-пакета проекта для передачи на другой компьютер.

В пакет входят исходники, модель, источники, тесты, журнал и симулятор. Не входят виртуальное
окружение, кэши Python и результаты прогонов (out/, build/) — они создаются при первых запусках.

Запуск: python tools/make_package.py [имя_файла.zip]
"""
import os
import sys
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOP = 'robot-digital-twin'
INCLUDE = ('README.md', 'requirements.txt', 'run_demo.py', 'run_grasp.py', 'run_viewer.py',
           'model', 'sources', 'tools', 'twin', 'tests', 'viewer', 'logs')
EXTRA = ('out/grasp/results.json',)      # журнал проблем ссылается на результат прогона захвата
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
