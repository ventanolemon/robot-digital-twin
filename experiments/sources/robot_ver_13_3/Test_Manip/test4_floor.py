#!/usr/bin/env python3
"""Тест 4: плавно опустить манипулятор до поверхности и вернуться.

Позы задаёт оператор с режимом обучения (--teach): клешня у стола и
транспортная поза. Формат углов: (первый канал CH4, второй канал CH8) —
как их печатает режим обучения ('Углы по командам: a/b/c').
Основание не используется (не отвечает), колёса 0/0.
"""
import argparse
import logging
import sys

from configuration import load_settings
from motion import HOME, Step, movement, validate_steps
from Test_Manip import describe, play
from uno_link import UnoLink

LOG = logging.getLogger('floor')


def floor_steps(cfg, lift, floor, grip, transit_speed, descend_speed, hold):
    arm = cfg['arm']
    home_grip = 90.0
    steps, cur = [], HOME

    def move(name, pose, speed):
        nonlocal cur
        steps.extend(movement(name, cur, pose, speed, arm['settle_s']))
        cur = tuple(pose)

    move('Раскрыть захват', (*cur[:2], grip), arm['speed_deg_s'])
    move('Транспортная поза', (*lift, grip), transit_speed)
    move('Плавно опустить до поверхности', (*floor, grip), descend_speed)
    steps.append(Step('Удержание у стола', cur, hold))
    move('Поднять в транспортную позу', (*lift, grip), descend_speed)
    move('Вернуться в исходную', HOME, transit_speed)
    return validate_steps(steps, cfg)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--floor', type=float, nargs=2, required=True, metavar=('CH4', 'CH8'),
                   help='поза «губки у стола» из режима обучения')
    p.add_argument('--lift', type=float, nargs=2, required=True, metavar=('CH4', 'CH8'),
                   help='транспортная поза из режима обучения')
    p.add_argument('--grip', type=float, default=120.0, help='угол захвата при спуске')
    p.add_argument('--transit-speed', type=float, default=15.0, help='скорость переходов, град/с')
    p.add_argument('--descend-speed', type=float, default=10.0, help='скорость спуска/подъёма, град/с')
    p.add_argument('--hold', type=float, default=1.5, help='выдержка у стола, с')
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
    steps = floor_steps(cfg, tuple(args.lift), tuple(args.floor), args.grip,
                        args.transit_speed, args.descend_speed, args.hold)
    describe(steps)
    if not args.execute:
        LOG.info('DRY-RUN. Добавьте --execute для реального движения.')
        return 0
    LOG.info('Открытие Uno ставит 90/90/90. Ctrl+C — остановка.')
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    try:
        play(steps, cfg, link)
        LOG.info('Тест 4 завершён: рука коснулась поверхности и вернулась в 90/90/90.')
    finally:
        link.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
