#!/usr/bin/env python3
"""Повернуть основание импульсами, пока клешня не появится в кадре камеры.

Ищет оранжевый узел/кабель захвата (HSV-маска) в кадре при обзорной позе
[90,130,90]. Если клешни не видно — короткий импульс основания и повтор.
В конце два контрольных кадра: видно ли ползучесть основания на STOP.
"""
import argparse
import logging
import pathlib
import sys
import time

import cv2
import numpy as np

# Оранжевую маску/камеру грузим ДО Uno: импорты блокируют GIL надолго.
from color_vision import Camera
from configuration import load_settings
from motion import HOME, ROT_STOP, movement, validate_steps
from Test_Manip import play
from uno_link import UnoLink

LOG = logging.getLogger('sweep')
POSE = (90.0, 130.0, 90.0)


def orange_blob(frame, min_area):
    """Крупное оранжевое пятно; возвращает (площадь, центроид) или (0, None)."""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([15, 110, 90], np.uint8), np.array([40, 255, 255], np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best, best_box = 0.0, None
    for c in contours:
        x, y, w, h = cv2.boundingRect(c)
        if y + h > 450:  # клешня на обзорной позе видна в верхней части кадра
            continue
        area = cv2.contourArea(c)
        if area > best:
            best = area
            best_box = (x, y, w, h)
    if best < min_area or best_box is None:
        return 0.0, None
    x, y, w, h = best_box
    return best, (x + w / 2, y + h / 2)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--frames', default='/home/pi/pframes/sweep')
    p.add_argument('--max-sweeps', type=int, default=14)
    p.add_argument('--pulse-s', type=float, default=0.35)
    p.add_argument('--power', type=int, default=8)
    p.add_argument('--min-area', type=float, default=700)
    p.add_argument('--port', help='порт Uno')
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S')
    cfg, _ = load_settings(None)
    pathlib.Path(args.frames).parent.mkdir(parents=True, exist_ok=True)
    cam = Camera(dict(cfg['test3']['camera'], width=1280, height=960))
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    link.command_timeout = 8.0
    found = -1
    try:
        steps = validate_steps(movement('Обзор', HOME, POSE, 6.0, 0.5), cfg)
        play(steps, cfg, link)
        prev_centroid = None
        for i in range(args.max_sweeps):
            frame = cam.read()
            area, centroid = orange_blob(frame, args.min_area) if frame is not None else (0.0, None)
            path = f'{args.frames}_{i}.jpg'
            if frame is not None:
                cv2.imwrite(path, frame)
            # Сцена (червяк и пр.) неподвижна; клешня после импульса смещается.
            moved = centroid is not None and prev_centroid is not None and (
                abs(centroid[0] - prev_centroid[0]) > 80 or abs(centroid[1] - prev_centroid[1]) > 80)
            ok = centroid is not None and (moved or (prev_centroid is None and False))
            LOG.info('Кадр %s: пятно %.0f px, центроид %s, сдвиг %s', path, area,
                     'нет' if centroid is None else f'({centroid[0]:.0f},{centroid[1]:.0f})',
                     'ЕСТЬ — КЛЕШНЯ' if moved else ('первый кадр' if centroid is not None else '—'))
            prev_centroid = centroid
            if ok:
                found = i
                break
            end = time.monotonic() + args.pulse_s
            while time.monotonic() < end:
                link.command(POSE, ROT_STOP + args.power)
                time.sleep(0.04)
            link.command(POSE, ROT_STOP)
            time.sleep(0.8)
        if found >= 0:
            # Контроль ползучести основания на STOP: два кадра с интервалом.
            f1 = cam.read()
            cv2.imwrite(f'{args.frames}_hold1.jpg', f1)
            time.sleep(4.0)
            f2 = cam.read()
            cv2.imwrite(f'{args.frames}_hold2.jpg', f2)
            LOG.info('Клешня в кадре (шаг %d). Контрольные кадры hold1/hold2 записаны.', found)
        else:
            LOG.info('Клешня не найдена за %d импульсов.', args.max_sweeps)
    finally:
        link.close()
        cam.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
