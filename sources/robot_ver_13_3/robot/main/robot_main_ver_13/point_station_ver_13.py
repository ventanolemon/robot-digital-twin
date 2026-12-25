"""Станция контрольных точек комплекса 13.3. Только run передаёт команды 0xA5."""
from contextlib import ExitStack
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace

from arm_feedback_ver_13 import ArmFeedback, CHANNELS
from control_points_ver_13 import ControlPoints
from journal_ver_13 import Journal
from auto_mode_ver_13 import AutoMode
from point_grasp_ver_13 import (CameraLock, CameraPoint, PHASES, POINT_FW, PointCycle,
                                RADIUS_PX, Route, StablePose, camera_point, check_start,
                                select_route, MAX_FRAME_AGE)
from robot_common_ver_13 import Link, LOOP_HZ
from vision_color_floor_ver_13 import COLOR_NAMES, DETECTOR_DIR, create_vision

DEFAULT_CAMERA = Path(DETECTOR_DIR) / 'detector_config_points.yaml'
PERIOD = 1 / LOOP_HZ
LABELS = dict(start='Исходная поза, губки открыты, цель видна',
              hover='Над целью, пока камера её видит',
              pick='Захват вокруг предмета, губки открыты',
              grip='Та же поза, губки сомкнуты на предмете',
              lift='Предмет приподнят, раскрытие без изменений')


def draw_points(img, state):
    import cv2
    for key, color in [('reference', (0, 180, 255)), ('observed', (40, 230, 70))]:
        p = state.get(key)
        if p:
            xy = (p['u'], p['v'])
            if key == 'reference':
                cv2.circle(img, xy, RADIUS_PX, color, 3)
            else:
                cv2.drawMarker(img, xy, color, cv2.MARKER_CROSS, 32, 3)
    text = f"{state['phase']}  CH4 / CH8 / CH6   measured {state.get('angles')}   goal {state.get('goal')}"
    if state['phase'] == 'monitor':
        arm = state.get('arm') or {}
        pt = state.get('observed')
        target = (pt['u'], pt['v']) if pt else '-'
        text = f"T {target} px   M {arm.get('mv')} mV   paired {bool(state.get('paired'))}"
    cv2.rectangle(img, (0,0), (img.shape[1], 40), (30,30,30), -1)
    cv2.putText(img, text, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, .66, (240,240,240), 1, cv2.LINE_AA)


def signature(config, vision, feedback):
    """При смене геометрии камеры или калибровки заново измерить пары точек."""
    folder = feedback.path.parent
    paths = [config, *(Path(vision.cfg['calibration'][k]) for k in ('floor_file', 'intrinsics_file')),
             Path(DETECTOR_DIR)/'color_settings.json', feedback.path]
    paths.extend(p for p in (folder/'frames.json', folder/'arm_geometry.json', folder/'detector_config.yaml') if p.is_file())
    return [sha256(path.read_bytes().replace(b'\r\n', b'\n')).hexdigest() for path in paths]


def load_routes(path, tag, size, fb):
    if not path.exists():
        return []
    data = json.loads(path.read_text(encoding='utf-8'))
    if (data.get('calibration') != tag or data.get('source') != 'ArmFeedback/13.3'
            or data.get('channels') != list(CHANNELS)):
        raise ValueError('Калибровка изменилась. Сохраните старые точки отдельно и обучите заново.')
    return [Route(row['name'], CameraPoint(**row['camera']), row['arm']).validate(size, fb)
            for row in data['routes']]


def save_routes(path, tag, routes):
    payload = {'source': 'ArmFeedback/13.3', 'calibration': tag,
               'channels': list(CHANNELS), 'routes': [asdict(r) for r in routes]}
    text = json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, encoding='utf-8', delete=False) as stream:
        stream.write(text + '\n')
    Path(stream.name).replace(path)


def scan(link, fb):
    link.poll()
    fb.poll(link)


def calibrate(link, fb):
    print('Без ШИМ. Введите канал и измеренный угол, например CH4 60. Команды «сброс CH4», «сохранить», «выход».')
    while True:
        words = input('ОС > ').strip().upper().split()
        if words == ['ВЫХОД']:
            return
        if words == ['СОХРАНИТЬ']:
            try:
                fb.save()
            except ValueError as exc:
                print(exc)
                continue
            print('Сохранено', fb.path)
            return
        if len(words) == 2 and words[0] == 'СБРОС' and words[1] in fb.points:
            fb.points[words[1]] = []
            continue
        if len(words) != 2 or words[0] not in fb.points:
            print('Ожидается CH4, CH8 или CH6 и угол')
            continue
        name, value = words
        since = fb.clock()
        scan(link, fb)  # отбросить накопленные за время ввода данные
        fb.samples.clear()
        fb.confirmed_at = None
        values = []
        ch = int(name[2:])
        while fb.clock()-since < 4:
            time.sleep(PERIOD)
            scan(link, fb)
            if ch not in fb.raw():
                values.clear()
                continue
            t, v = fb.samples[ch]
            if not values or t > values[-1][0]:
                values.append((t, v))
            if len(values) >= 3:
                volts = [v for _, v in values[-3:]]
                if max(volts)-min(volts) <= .012:
                    try:
                        print(fb.record(name, float(value.replace(',', '.')), since))
                    except ValueError as exc:
                        print(exc)
                    break
        else:
            print('Нет устойчивых измерений, точка не записана')


def update_display(station, phase, angles=None, goal=None, reference=None):
    perc = station.auto.perception()
    point = camera_point(perc, station.vision.size) if 0 <= time.monotonic()-perc.t <= MAX_FRAME_AGE else None
    arm, offsets = station.controls.update(perc.t if point else None) if hasattr(station, 'controls') else (None, None)
    station.point_status = dict(phase=phase, observed=asdict(point) if point else None,
                                arm=arm, offset_ms=offsets, paired=offsets is not None,
                                reference=asdict(reference) if reference else None,
                                angles=[round(x, 1) for x in angles] if angles else None, goal=goal)
    return perc


def watch(station, seconds):
    lock = CameraLock()
    end, last, seen = time.monotonic()+seconds, -1, False
    while time.monotonic() < end:
        perc = update_display(station, 'watch')
        if perc.t > last:
            last = perc.t
            seen |= perc.near_ok
            p = lock.observe(perc, station.vision.size, time.monotonic())
            print(f'{perc.t:.2f}', station.point_status['observed'], 'LOCK' if p else '', flush=True)
        time.sleep(PERIOD)
    if not seen:
        raise RuntimeError('Нет кадров. ' + station.vision.status() + ' ' + station.auto.worker.error)


def monitor(station, link, fb, seconds):
    """Опрос 1010 и камеры до калибровки, без кадров управления."""
    station.controls = ControlPoints(fb, station.base_mark)
    start = next_print = fb.clock()
    while seconds is None or fb.clock()-start < seconds:
        scan(link, fb)
        update_display(station, 'monitor', fb.pose()[0])
        if fb.clock() >= next_print:
            state = station.point_status
            point = state['observed']
            print('T', (point['u'], point['v']) if point else '—', 'px',
                  'M AIN0/1/2', state['arm']['mv'], 'мВ',
                  'углы', state['angles'] or '—',
                  'пара' if state['paired'] else 'нет пары',
                  'ошибки АЦП', link.ads_errors, flush=True)
            next_print = fb.clock() + .5
        time.sleep(PERIOD)


def acquire(station, link, fb, phase, need_target=True):
    scan(link, fb)
    fb.samples.clear()
    fb.confirmed_at = None
    station.controls = ControlPoints(fb, getattr(station, 'base_mark', False))
    now = fb.clock()
    stable, lock = StablePose(now), CameraLock(now)
    point = None
    while fb.clock()-now < 10:
        time.sleep(PERIOD)
        scan(link, fb)
        angles, error = fb.pose()
        perc = update_display(station, phase, angles)
        # Частоты камеры и ADS различаются. Храним подтверждение только
        # пока тот же самый кадр свеж и следующий ещё не получен.
        if perc.t != lock.last or not 0 <= fb.clock()-perc.t <= MAX_FRAME_AGE:
            point = lock.observe(perc, station.vision.size, fb.clock())
        pose = stable.observe(fb)
        if pose is not None:
            if not need_target:
                return pose, None
            state = station.point_status
            aligned = state['arm']['deg']
            if (point and state['paired'] and aligned
                    and all(abs(a-b) <= 2 for a,b in zip(aligned, pose))):
                return pose, point
    raise RuntimeError(error or 'Нет одновременного подтверждения позы и цели. Проверьте камеру и ADS.')


def teach(station, link, fb, name):
    measured = {}
    for phase in PHASES:
        input(LABELS[phase] + '. Установите вручную на опоре и нажмите Enter > ')
        measured[phase], p = acquire(station, link, fb, phase, phase in ('start', 'hover'))
        if phase == 'start':
            camera = p
        if phase == 'hover' and not camera.matches(p):
            raise ValueError('При подводе контрольная точка пропала или сместилась')
        print(phase, measured[phase], p or '')
    return Route.taught(name, camera, measured, station.vision.size, fb)


def execute(station, link, fb, route, pose, journal=None):
    cycle = PointCycle(link, fb, route, station.vision.size, pose)
    previous = None
    while not cycle.finished:
        start = fb.clock()
        scan(link, fb)
        perc = update_display(station, cycle.phase, fb.pose()[0], list(cycle.command), route.camera)
        cycle.tick(perc)
        key = (cycle.phase, tuple(cycle.command))
        if journal:
            journal.write({'режим': 'ТОЧКИ', 'подрежим': route.name, 'этап': cycle.phase,
                           'рука': str(cycle.command), 'рука_измерено': str(station.point_status['angles']),
                           'рука_вольты': str(fb.raw()), 'статус_uno': str(link.status),
                           'цели_вблизи': str(station.point_status['observed']),
                           'сообщение': cycle.message}, force=key != previous)
        if previous != key:
            print(cycle.phase, 'CH4/8/6', cycle.command, 'ОС', station.point_status['angles'], flush=True)
            previous = key
        time.sleep(max(0, PERIOD - (fb.clock()-start)))
    if cycle.phase == 'stop':
        raise RuntimeError(cycle.message)
    print(cycle.message)


def session(args, start_stream, stack):
    folder = Path(args.calib)
    mode = args.points
    if mode == 'observe':
        from point_observer_ver_13 import observe
        if args.point_name and not args.elbow_mounted:
            raise ValueError('Для записи M подтвердите установку CH8 и схему измерений')
        return observe(args.point_url, args.seconds if args.seconds is not None else 20, folder, args.point_name)
    if mode != 'watch' and not getattr(args, 'elbow_mounted', False):
        raise ValueError('Локоть свободен или схема не проверена. USB не открыт. Доступны watch и observe.')
    fb = ArmFeedback(folder)
    if mode not in ('watch', 'monitor', 'calibrate') and fb.config_error:
        raise ValueError(fb.config_error)
    if mode != 'calibrate':
        config = Path(args.point_config or DEFAULT_CAMERA)
        colors = [COLOR_NAMES.get(c.upper(), c.lower()) for c in args.color or []]
        vision = create_vision(str(folder), colors=colors, config=str(config))
        auto = AutoMode(vision, None, None)  # только поток PerceptionWorker, без шагов навигации
        station = SimpleNamespace(vision=vision, auto=auto, point_status={'phase': mode}, base_mark=args.base_mark)
        if args.base_mark and not ControlPoints(fb, True).mount:
            raise ValueError('Для координат в системе робота нужны измеренные arm_geometry.json и frames.json')
        if mode not in ('watch', 'monitor'):
            tag = signature(config, vision, fb)
            path = folder/'point_grasps.json'
            routes = load_routes(path, tag, vision.size, fb)
            if mode == 'teach':
                if any(r.name == args.point_name for r in routes):
                    raise ValueError('Это имя уже занято. Выберите новое.')
            else:
                if args.point_name:
                    routes = [r for r in routes if r.name == args.point_name]
                if not routes:
                    raise ValueError('Нет обученных точек. Используйте --points teach.')
        vision.start()
        stack.callback(vision.stop)
        auto.start()
        stack.callback(auto.stop)
        if args.stream:
            server = start_stream(station)
            stack.callback(server.server_close)
            stack.callback(server.shutdown)
            print('http://robot.local:8000/')
        if mode == 'watch':
            return watch(station, args.seconds if args.seconds is not None else 20)

    # Открытие последовательного порта может сбросить плату даже без 0xA5.
    busy = subprocess.run(['fuser', args.port], capture_output=True)
    if busy.returncode == 0:
        raise RuntimeError('Порт занят, освободите его перед запуском.')
    if busy.returncode != 1 or busy.stderr:
        raise RuntimeError('Не удалось проверить порт Uno')
    link = Link.open_real(args.port, exclusive=True)
    stack.callback(link.ser.close)
    if (link.request_config() or {}).get('fw') != POINT_FW:
        raise RuntimeError('Нет подтверждения POINT_GRASP 1010. Проверьте прошивку и PCA.')
    if mode == 'monitor':
        return monitor(station, link, fb, args.seconds)
    if mode == 'calibrate':
        return calibrate(link, fb)
    if mode == 'teach':
        routes.append(teach(station, link, fb, args.point_name))
        save_routes(path, tag, routes)
        print('Точка записана', path)
        return
    pose, point = acquire(station, link, fb, mode)
    route = select_route(routes, point)
    check_start(route, fb, vision.size, pose)
    print('Маршрут', route.name, point, 'CH4/8/6', pose, flush=True)
    if mode == 'run':
        journal = None
        if not args.no_journal:
            journal = Journal(str(Path(__file__).resolve().parents[1]/'logs/points'))
            stack.callback(journal.close)
            print('Журнал', journal.path)
        execute(station, link, fb, route, pose, journal)
    else:
        print('Проверка пройдена. Команды приводам не передавались.')


def run_points(args, start_stream):
    try:
        with ExitStack() as stack:
            session(args, start_stream, stack)
        return 0
    except (KeyboardInterrupt, EOFError):
        print('Остановлено оператором.')
        return 130
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        print('СТОП', exc)
        return 1
    finally:
        if args.points == 'run':
            print('Автовозврата нет. Если ШИМ включён, Uno сохраняет последнее задание.')
