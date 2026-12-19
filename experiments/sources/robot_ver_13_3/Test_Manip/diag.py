#!/usr/bin/env python3
"""Быстрая диагностика каналов: направления суставов и реакция основания.

ПОСЛЕДОВАТЕЛЬНОСТЬ (кадр после каждого шага):
  обзор [125,95,90] -> нижний -30 -> обзор -> нижний +30 -> обзор ->
  средний -30 -> обзор -> средний +30 -> обзор -> импульс основания +8 ->
  импульс основания -8. Скорость 15 град/с. По кадрам видно направление
  каждого сустава и сдвигается ли вся рука от импульсов основания.
"""
import argparse
import logging
import pathlib
import sys
import time

import cv2

from color_vision import Camera
from configuration import load_settings
from motion import HOME, ROT_STOP, Step, movement, validate_steps
from Test_Manip import play
from uno_link import UnoLink

LOG = logging.getLogger('diag')
REF = (125.0, 95.0, 90.0)  # обзорная поза: клешня крупно в верхней части кадра
SPEED = 15.0


def shot(cam, path):
    frame = cam.read()
    ok = frame is not None and cv2.imwrite(path, frame)
    LOG.info('Кадр %s: %s', path, ok)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--frames', default='/home/pi/pframes/diag')
    p.add_argument('--port', help='порт Uno')
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S')
    cfg, _ = load_settings(None)
    pathlib.Path(args.frames).parent.mkdir(parents=True, exist_ok=True)
    cam = Camera(dict(cfg['test3']['camera'], width=1280, height=960))
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    link.command_timeout = 8.0

    plan = [
        ('0_obzor', movement('Обзор', HOME, REF, SPEED, 0.4)),
        ('1_nizh_minus30', movement('Нижний-30', REF, (125.0, 65.0, 90.0), SPEED, 0.3)),
        ('2_obzor', movement('Обзор', (125.0, 65.0, 90.0), REF, SPEED, 0.3)),
        ('3_nizh_plus30', movement('Нижний+30', REF, (125.0, 125.0, 90.0), SPEED, 0.3)),
        ('4_obzor', movement('Обзор', (125.0, 125.0, 90.0), REF, SPEED, 0.3)),
        ('5_sred_minus30', movement('Средний-30', REF, (95.0, 95.0, 90.0), SPEED, 0.3)),
        ('6_obzor', movement('Обзор', (95.0, 95.0, 90.0), REF, SPEED, 0.3)),
        ('7_sred_plus30', movement('Средний+30', REF, (155.0, 95.0, 90.0), SPEED, 0.3)),
        ('8_obzor', movement('Обзор', (155.0, 95.0, 90.0), REF, SPEED, 0.3)),
    ]
    pulses = ((+1, 'plus'), (-1, 'minus'))

    try:
        for name, steps in plan:
            play(validate_steps(steps, cfg), cfg, link)
            shot(cam, f'{args.frames}_{name}.jpg')
        for sign, tag in pulses:
            # Импульс основания при неподвижной позе (допустимо validate_steps).
            play(validate_steps([Step('Пауза', REF, 0.1, ROT_STOP),
                                 Step('Импульс', REF, 0.6, ROT_STOP + sign * 8)], cfg), cfg, link)
            end = time.monotonic() + 0.55
            while time.monotonic() < end:
                link.command(REF, ROT_STOP + sign * 8)
                time.sleep(0.04)
            link.command(REF, ROT_STOP)
            time.sleep(1.0)
            shot(cam, f'{args.frames}_9_base_{tag}.jpg')
        LOG.info('Диагностика завершена.')
    finally:
        link.close()
        cam.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
