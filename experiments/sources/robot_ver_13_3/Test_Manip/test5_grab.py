#!/usr/bin/env python3
"""Тест 5: полный захват объекта — взять, поднять, подержать, вернуть, отпустить.

Позы из режима обучения: транспортная (lift) и «губки у стола» (floor).
Объект ставится оператором на линию движения руки в точке касания.
Основание не используется, колёса 0/0. Захват при переносе остаётся закрытым.
"""
import argparse
import logging
import sys

from configuration import load_settings
from motion import HOME, Step, movement, validate_steps
from Test_Manip import describe, play
from uno_link import UnoLink

LOG = logging.getLogger('grab')


def grab_steps(cfg, lift, floor, grip_open, grip_closed, transit_speed, work_speed, carry_s):
    arm = cfg['arm']
    steps, cur = [], HOME

    def move(name, pose, speed):
        nonlocal cur
        steps.extend(movement(name, cur, pose, speed, arm['settle_s']))
        cur = tuple(pose)

    def grip(name, value):
        nonlocal cur
        steps.extend(movement(name, cur, (*cur[:2], value), arm['speed_deg_s'], arm['settle_s']))
        cur = (*cur[:2], value)

    move('Транспортная поза', (*lift, grip_open), transit_speed)
    move('Спуск к объекту', (*floor, grip_open), work_speed)
    grip('Сжать захват на объекте', grip_closed)
    steps.append(Step('Удержание захвата', cur, arm['hold_s']))
    move('Поднять объект в транспортную позу', (*lift, grip_closed), work_speed)
    steps.append(Step('Перенос: объект в захвате', cur, carry_s))
    move('Опустить объект обратно', (*floor, grip_closed), work_speed)
    grip('Открыть захват', grip_open)
    steps.append(Step('Выдержка после отпускания', cur, arm['hold_s']))
    move('Убрать руку в транспортную позу', (*lift, grip_open), transit_speed)
    move('Вернуться в исходную', HOME, transit_speed)
    return validate_steps(steps, cfg)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--floor', type=float, nargs=2, required=True, metavar=('CH4', 'CH8'),
                   help='поза «губки у стола» из режима обучения')
    p.add_argument('--lift', type=float, nargs=2, required=True, metavar=('CH4', 'CH8'),
                   help='транспортная поза из режима обучения')
    p.add_argument('--grip-open', type=float, default=120.0)
    p.add_argument('--grip-closed', type=float, default=40.0,
                   help='до какого угла сжимать на объекте (40 — до упора)')
    p.add_argument('--transit-speed', type=float, default=15.0, help='переходы, град/с')
    p.add_argument('--work-speed', type=float, default=8.0, help='спуск/подъём с объектом, град/с')
    p.add_argument('--carry-s', type=float, default=2.0, help='выдержка переноса, с')
    p.add_argument('--execute', action='store_true', help='реальное движение (по умолчанию dry-run)')
    p.add_argument('--port', help='порт Uno')
    p.add_argument('--log', help='журнал в файл')
    args = p.parse_args(argv)

    handlers = [logging.StreamHandler()]
    if args.log:
        import pathlib
        pathlib.Path(args.log).parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(args.log, encoding='utf-8'))
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S', handlers=handlers)
    cfg, _ = load_settings(None)
    steps = grab_steps(cfg, tuple(args.lift), tuple(args.floor), args.grip_open,
                       args.grip_closed, args.transit_speed, args.work_speed, args.carry_s)
    describe(steps)
    if not args.execute:
        LOG.info('DRY-RUN. Добавьте --execute для реального движения.')
        return 0
    LOG.info('Открытие Uno ставит 90/90/90. Ctrl+C — остановка; объект при этом остаётся в захвате.')
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    try:
        play(steps, cfg, link)
        LOG.info('Тест 5 завершён: объект взят, поднят и возвращён на место.')
    finally:
        link.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
