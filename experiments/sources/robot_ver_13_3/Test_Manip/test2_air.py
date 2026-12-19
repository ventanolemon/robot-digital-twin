#!/usr/bin/env python3
"""Тест 2 (замена без обучения): вытянуть руку вперёд и попробовать схватить воздух.

Использует примитивы Test_Manip: те же серво-каналы, пределы, скорости и
протокол Uno. Основание всё время в STOP (115), колёса во всех командах 0/0.
Полный сценарий 'с пола в контейнер' остаётся недоступным до --teach --execute.
"""
import argparse
import logging
import sys

from configuration import load_settings
from motion import HOME, movement, validate_steps
from Test_Manip import describe, play
from uno_link import UnoLink

LOG = logging.getLogger('test2_air')


def air_grab_steps(cfg):
    arm = cfg['arm']
    # Условная поза вытягивания из настроек теста 3 (та же, что в --test 3).
    reach = tuple(cfg['test3']['reach_pose'])
    fast, slow = arm['speed_deg_s'], arm['slow_speed_deg_s']
    steps, cur = [], HOME

    def move(name, pose, speed=None):
        nonlocal cur
        steps.extend(movement(name, cur, pose, speed or fast, arm['settle_s']))
        cur = tuple(pose)

    move('Раскрыть захват', (*cur[:2], arm['grip_open']))
    move('Потянуться вперёд', (*reach, arm['grip_open']), slow)
    move('Сжать захват (попытка схватить воздух)', (*reach, arm['grip_closed']))
    move('Разжать захват', (*reach, arm['grip_open']))
    move('Убрать руку в исходную позу', HOME, slow)
    return validate_steps(steps, cfg)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--execute', action='store_true', help='Выполнять реальные движения')
    mode.add_argument('--dry-run', action='store_true', help='Без USB-команд (по умолчанию)')
    p.add_argument('--port', help='/dev/serial/by-id/... или /dev/ttyACM0')
    p.add_argument('--log', help='Дополнительный журнал в файл')
    args = p.parse_args(argv)
    handlers = [logging.StreamHandler()]
    if args.log:
        import pathlib
        pathlib.Path(args.log).parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(args.log, encoding='utf-8'))
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S', handlers=handlers)
    cfg, _ = load_settings(None)
    steps = air_grab_steps(cfg)
    describe(steps)
    if not args.execute:
        return 0
    LOG.info('Открытие Uno устанавливает штатную позу 90/90/90. Ctrl+C — остановка.')
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    try:
        play(steps, cfg, link)
        LOG.info('Тест 2 (воздух) завершён. Предмета в захвате нет: удержание не проверялось.')
    finally:
        link.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
