#!/usr/bin/env python3
"""Перевести руку из 90/90/90 в заданную позу (медленно) и сохранить кадр камеры.

Каждый запуск: открытие Uno перезагружает плату, прошивка ставит 90/90/90,
далее плавный переход в --pose, выдержка --hold и (опционально) кадр камеры.
Основание всё время STOP (115), колёса 0/0. Позы проверяются пределами настроек.
"""
import argparse
import logging
import pathlib
import sys

from configuration import load_settings
from motion import HOME, movement, validate_steps
from Test_Manip import describe, play
from uno_link import UnoLink

LOG = logging.getLogger('probe')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pose', type=float, nargs=3, required=True, metavar=('LOW', 'MID', 'GRIP'),
                   help='нижний сустав, средний сустав, захват (градусы)')
    p.add_argument('--speed', type=float, default=8.0, help='скорость суставов, град/с')
    p.add_argument('--hold', type=float, default=2.0, help='выдержка в позе, с')
    p.add_argument('--frame', help='путь JPEG на роботе для кадра камеры')
    p.add_argument('--port', help='порт Uno')
    args = p.parse_args(argv)

    handlers = [logging.StreamHandler()]
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S', handlers=handlers)
    cfg, _ = load_settings(None)
    steps = validate_steps(movement('Переход', HOME, tuple(args.pose), args.speed, args.hold), cfg)
    describe(steps)

    LOG.info('Uno ставит 90/90/90, затем переход в %s (скорость %.1f град/с).', args.pose, args.speed)
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    try:
        play(steps, cfg, link)
        LOG.info('Поза %s достигнута, удержание активно.', args.pose)
        if args.frame:
            import cv2
            from color_vision import Camera
            cam_cfg = dict(cfg['test3']['camera'])
            cam_cfg.update(width=1280, height=960)  # повышенное разрешение для контроля
            cam = Camera(cam_cfg)
            try:
                frame = cam.read()
            finally:
                cam.close()
            if frame is None:
                LOG.error('Кадр не получен')
            else:
                pathlib.Path(args.frame).parent.mkdir(parents=True, exist_ok=True)
                # Camera.read отдаёт BGR — imwrite ожидает BGR.
                LOG.info('Кадр сохранён %s: %s', args.frame, cv2.imwrite(args.frame, frame))
    finally:
        link.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
