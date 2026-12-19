#!/usr/bin/env python3
"""Лестница поз: несколько шагов подряд в одной сессии Uno, кадр камеры после каждого.

Каждый шаг: плавный переход из текущей позы в следующую (--pose L M G, можно
повторять), кадр камеры, далее следующая поза. В конце — возврат в 90/90/90.
Камера открывается один раз до Uno; command_timeout поднят, чтобы съёмка кадра
не рвала связь с Uno (основание всё время STOP, поэтому это безопасно);
keepalive-поток страхует на случай редких остановок основного потока.
"""
import argparse
import logging
import pathlib
import sys
import threading

# Тяжёлые импорты камеры делаем ДО открытия Uno: они блокируют GIL на секунды,
# а UnoLink требует команды чаще command_timeout_s.
import cv2  # noqa: F401
from color_vision import Camera
from configuration import load_settings
from motion import HOME, movement, validate_steps
from Test_Manip import play
from uno_link import UnoLink

LOG = logging.getLogger('ladder')


class Keepalive:
    """Повторяет текущую позу каждые 0.1 с, пока основной поток занят кадром."""

    def __init__(self, holder):
        self.holder, self.stop = holder, threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self.stop.is_set():
            try:
                self.holder['link'].command(self.holder['pose'], 115)
            except Exception as exc:  # связь умерла — бессмысленно спамить
                LOG.warning('Keepalive остановлен: %s', exc)
                break
            self.stop.wait(0.1)

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(timeout=1)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pose', type=float, nargs=3, action='append', required=True,
                   metavar=('LOW', 'MID', 'GRIP'), help='поза шага (можно указывать несколько раз)')
    p.add_argument('--grip-first', type=float, default=None,
                   help='угол захвата перед началом лестницы')
    p.add_argument('--speed', type=float, default=5.0, help='скорость, град/с')
    p.add_argument('--frames', default='/home/pi/pframes/ladder', help='префикс имён кадров')
    p.add_argument('--port', help='порт Uno')
    args = p.parse_args(argv)

    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S')
    cfg, _ = load_settings(None)
    poses = [tuple(v) for v in args.pose]

    cam_cfg = dict(cfg['test3']['camera'])
    cam_cfg.update(width=1280, height=960)
    LOG.info('Открываю камеру (одна сессия на всю лестницу)...')
    cam = Camera(cam_cfg)

    holder = {'pose': HOME, 'link': None}
    LOG.info('Открываю Uno (прошивка ставит 90/90/90)...')
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    link.command_timeout = 8.0  # съёмка кадра не должна рвать связь; основание всегда STOP
    holder['link'] = link
    try:
        out_dir = pathlib.Path(args.frames).parent
        out_dir.mkdir(parents=True, exist_ok=True)
        with Keepalive(holder):
            if args.grip_first is not None:
                target = (*HOME[:2], args.grip_first)
                steps = validate_steps(movement('Захват', HOME, target, cfg['arm']['speed_deg_s'], 0.3), cfg)
                play(steps, cfg, link)
                holder['pose'] = target
            for i, pose in enumerate(poses):
                steps = validate_steps(movement(f'Шаг{i+1}', holder['pose'], pose, args.speed, 0.4), cfg)
                play(steps, cfg, link)
                holder['pose'] = tuple(pose)
                frame = cam.read()
                path = f'{args.frames}_{i}_{int(pose[0])}_{int(pose[1])}_{int(pose[2])}.jpg'
                ok = frame is not None and cv2.imwrite(path, frame)
                LOG.info('Кадр %s: %s', path, ok)
            steps = validate_steps(movement('Домой', holder['pose'], HOME, args.speed, 0.5), cfg)
            play(steps, cfg, link)
            holder['pose'] = HOME
            LOG.info('Лестница завершена, рука в 90/90/90.')
    finally:
        link.close()
        cam.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
