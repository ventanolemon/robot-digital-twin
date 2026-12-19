#!/usr/bin/env python3
"""Test_Manip: 1 — wave, 2 — floor to rear bin, 3 — reach toward a color target."""
import argparse
import logging
import math
from pathlib import Path
import signal
import sys
import time

from configuration import load_settings, save_settings
from motion import HOME, ROT_STOP, Player, aim_steps, pick_place_steps, wave_steps
from target_gate import TargetGate
from uno_link import UnoLink

LOG = logging.getLogger('Test_Manip')


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    task = p.add_mutually_exclusive_group()
    task.add_argument('--test', type=int, choices=(1, 2, 3), help='Номер теста (по умолчанию 1)')
    task.add_argument('--teach', action='store_true', help='Пошаговое обучение позам и поворотам теста 2')
    task.add_argument('--check', action='store_true', help='Проверить настройки без камеры и USB')
    task.add_argument('--list-ports', action='store_true', help='Показать USB-порты')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--execute', action='store_true', help='Выполнять реальные движения')
    mode.add_argument('--dry-run', action='store_true', help='Без USB-команд (по умолчанию)')
    p.add_argument('--config', type=Path, help='settings.json')
    p.add_argument('--port', help='/dev/serial/by-id/... или /dev/ttyACM0')
    p.add_argument('--color', help='Цель теста 3: RED, BLUE, GREEN, PINK, PURPLE')
    p.add_argument('--show', action='store_true', help='Окно камеры для теста 3; Q/Esc — остановка')
    p.add_argument('--timeout', type=float, default=60, help='Ожидание цели теста 3, секунд; 0 — без ограничения')
    p.add_argument('--target', type=float, nargs=2, metavar=('U', 'V'),
                   help='Тест 3 без камеры: координаты в долях кадра 0…1; только dry-run')
    p.add_argument('--log', type=Path, help='Дополнительный журнал в файл')
    args = p.parse_args(argv)
    if args.test is None and not (args.teach or args.check or args.list_ports):
        args.test = 1
    if not math.isfinite(args.timeout) or args.timeout < 0:
        p.error('--timeout должен быть конечным неотрицательным числом')
    if args.execute and (args.check or args.list_ports or args.target is not None):
        p.error('--execute несовместим с --check, --list-ports и --target')
    if args.target is not None:
        if args.test != 3 or not all(math.isfinite(v) and 0 <= v <= 1 for v in args.target):
            p.error('--target допустим только в тесте 3; U/V от 0 до 1')
    if args.show and args.test != 3:
        p.error('--show относится только к тесту 3')
    return args


def describe(steps):
    elapsed = 0.0
    for step in steps:
        LOG.info('%5.1f…%5.1f с | %-34s | суставы %.1f/%.1f/%.1f | основание %d',
                 elapsed, elapsed+step.seconds, step.name, *step.pose, step.base)
        elapsed += step.seconds
    LOG.info('Длительность сценария около %.1f с. Колёса во всех командах: 0/0.', elapsed)


def fresh_frame(vision, max_age):
    item = vision.get()
    if item is None or time.monotonic()-item[1] > max_age:
        raise RuntimeError('Пропали свежие кадры; тест остановлен')
    return item


def play(steps, cfg, link, vision=None, show=False):
    player = Player(steps)
    last = time.monotonic()
    previous_stage = None
    while not player.done:
        now = time.monotonic()
        if vision is not None:
            item = fresh_frame(vision, cfg['test3']['max_frame_age_s'])
            if show:
                from color_vision import show as show_frame
                if show_frame(item[2], item[3], 'TEST 3 - MOVING / Q: STOP', cfg['test3']['center_x']):
                    raise KeyboardInterrupt
        if player.name != previous_stage:
            LOG.info('Этап: %s', player.name)
            previous_stage = player.name
        pose, base = player.advance(now-last)
        last = now
        link.command(pose, base)
        time.sleep(0.02)
    link.command(player.pose, ROT_STOP)
    # Allow the independent serial loop to actually send the last pose and STOP.
    end = time.monotonic() + 0.15
    while time.monotonic() < end:
        link.command(player.pose, ROT_STOP)
        time.sleep(0.02)


def run_teaching(args, cfg, path):
    from teaching import HELP, Keyboard, TeachingSession
    print(HELP, flush=True)
    if not args.execute:
        LOG.info('DRY-RUN: для обучения на роботе добавьте --execute. Файл не изменён.')
        return 0
    session = TeachingSession(cfg)
    # Check the terminal before opening a port that resets the Uno.
    with Keyboard() as keys:
        link = UnoLink(cfg['serial'], cfg['arm'], args.port)
        last = time.monotonic()
        try:
            while not session.saved:
                now = time.monotonic()
                pose, base = session.tick(now-last, now)
                last = now
                link.command(pose, base)
                key = keys.read()
                if key is not None:
                    try:
                        message = session.handle(key, now)
                    except ValueError as exc:
                        LOG.info('%s', exc)
                    else:
                        if message:
                            LOG.info('%s', message)
                    # Space stops the base immediately rather than on the next tick.
                    link.command(session.pose, session.base)
                time.sleep(0.02)
        finally:
            link.close()
    if session.saved:
        backup = path.with_suffix('.json.bak')
        backup.write_bytes(path.read_bytes())
        cfg['test2'] = session.profile
        save_settings(path, cfg)
        LOG.info('Сохранено: %s; предыдущие настройки: %s.', path, backup)
    return 0


def run_aim(args, cfg, path):
    if args.target is not None:
        steps = aim_steps(cfg, dict(u=args.target[0], v=args.target[1]))
        describe(steps)
        return 0
    from color_vision import VisionWorker
    t = cfg['test3']
    vision = link = None
    try:
        vision = VisionWorker(t, path.parent/t['color_settings'], args.color or t['color'])
        started = time.monotonic()
        while vision.get() is None:
            if time.monotonic()-started > 5:
                raise RuntimeError('Камера не дала кадр за 5 секунд; USB не открывался')
            time.sleep(0.02)
        fresh_frame(vision, t['max_frame_age_s'])
        if args.execute:
            link = UnoLink(cfg['serial'], cfg['arm'], args.port)
        gate = TargetGate(t)
        last_seq, last_log = -1, -1e10
        started = time.monotonic()
        LOG.info('Жду устойчивую цель %s. Это демонстрация направления, без захвата и измерения дальности.', vision.color)
        while True:
            now = time.monotonic()
            if link is not None:
                link.command(HOME)
            item = fresh_frame(vision, t['max_frame_age_s'])
            seq, captured, frame, target = item
            confirmed = None
            if seq != last_seq:
                confirmed = gate.update(target, captured, now)
                last_seq = seq
                if now-last_log >= 2:
                    if target:
                        dx = target['u']-t['center_x']
                        direction = 'по центру' if abs(dx) <= t['deadband_x'] else 'справа' if dx > 0 else 'слева'
                        LOG.info('Цель %s; U=%.3f V=%.3f.', direction, target['u'], target['v'])
                    else:
                        LOG.info('Цветная цель не обнаружена.')
                    last_log = now
            if args.show:
                from color_vision import show
                if show(frame, target, 'TEST 3 / ' + ('EXECUTE' if args.execute else 'DRY-RUN') + ' / Q: STOP', t['center_x']):
                    raise KeyboardInterrupt
            if confirmed:
                steps = aim_steps(cfg, confirmed)
                describe(steps)
                if args.execute:
                    play(steps, cfg, link, vision, args.show)
                    LOG.info('Направление показано. Суставы возвращены в 90/90/90; основание остановлено в новом направлении.')
                return 0
            if args.timeout and now-started >= args.timeout:
                LOG.info('Время ожидания закончилось; устойчивой цели нет.')
                return 2
            time.sleep(0.02)
    finally:
        if link is not None:
            link.close()
        if vision is not None:
            vision.close()
        if args.show:
            import cv2
            cv2.destroyAllWindows()


def run(args):
    if args.list_ports:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f'{p.device}: {p.description} [{p.hwid}]')
        return 0
    cfg, path = load_settings(args.config)
    LOG.info('Режим: %s. Колёса отключены в протоколе команд.', 'EXECUTE' if args.execute else 'DRY-RUN (без USB)')
    if args.check:
        LOG.info('Настройки читаются. Тест 1 готов; тест 2 %s; тест 3 — цвет %s.',
                 'обучен' if cfg['test2']['calibrated'] else 'требует обучения', cfg['test3']['color'])
        if cfg['test2']['calibrated']:
            pick_place_steps(cfg)
        return 0
    if args.teach:
        return run_teaching(args, cfg, path)
    if args.test == 3:
        return run_aim(args, cfg, path)
    steps = wave_steps(cfg) if args.test == 1 else pick_place_steps(cfg)
    describe(steps)
    if not args.execute:
        return 0
    LOG.info('Открытие Uno устанавливает транспортную позу 13/13/120 (прошивка ver_9). Ctrl+C — остановка.')
    link = UnoLink(cfg['serial'], cfg['arm'], args.port)
    try:
        play(steps, cfg, link)
        LOG.info('Тест %d завершён. Фактическое удержание предмета датчиком не проверялось.', args.test)
    finally:
        link.close()
    return 0


def main(argv=None):
    args = arguments(argv)
    handlers = [logging.StreamHandler()]
    if args.log:
        args.log.parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(args.log, encoding='utf-8'))
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s',
                        datefmt='%H:%M:%S', handlers=handlers)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        return run(args)
    except KeyboardInterrupt:
        LOG.info('Остановлено: основание STOP, суставы удерживают последние команды; автоматического возврата нет.')
        return 130
    except ImportError as exc:
        LOG.error('%s. Установите зависимости из README_RU.md.', exc)
        return 1
    except (OSError, ValueError, RuntimeError, KeyError, TypeError, AttributeError) as exc:
        LOG.error('%s', exc)
        return 1


if __name__ == '__main__':
    sys.exit(main())
