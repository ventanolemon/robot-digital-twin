#!/usr/bin/env python3
"""Сохраняет ориентированный кадр с уже работающего robot_main --stream."""
import os
from pathlib import Path
from color_floor_robot_v2.color_floor_detector import CameraSource, load_config
import cv2


def main():
    profile = Path(__file__).resolve().parent / 'color_floor_robot_v2/detector_config_raspberry_pi.yaml'
    cfg = load_config(profile)
    server = os.getenv('ROBOT_STREAM_URL', 'http://127.0.0.1:8000').rstrip('/')
    cfg['camera'].update(backend='http', url=server + '/frame.jpg')
    source = CameraSource(cfg)
    try:
        frame = source.read()
        if frame is None or not cv2.imwrite('/tmp/frame.jpg', frame):
            raise SystemExit('Нет кадра. Проверьте robot_main --stream.')
    finally:
        source.close()
    print('Сохранён /tmp/frame.jpg')


if __name__ == '__main__':
    main()
