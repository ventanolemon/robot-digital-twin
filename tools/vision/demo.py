"""Офлайн-проверка распознавания по кадрам двух камер. Команды на робота не посылаются."""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

BASE = Path(__file__).resolve().parent
EXAMPLES = BASE / 'examples'
CALIB = BASE / 'model/sim13'
MAIN = BASE / 'sources/robot_ver_13_3/robot/main'
sys.path[:0] = [str(BASE)] + [str(MAIN / d) for d in ('common', 'vision', 'manipulator', 'robot_main_ver_13')]

from lab_near.near_pick import describe, load_table, mark, preview_images, vision_at
from lab_near.pick_control import from_vision, Lock, Point
from twin.camera_views import annotate
from twin.corrugation import rim_offset
from twin.cube_vision import cube_observations
from twin.object_vision import object_observations, stand_overlay
from twin.ring_navigation import RingDetector
from twin.spatial import SpatialMemory
from twin.stack13 import Camera


def image(path):
    raw = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    if raw is None:
        raise ValueError(f'Не удалось прочитать изображение {path}')
    return raw


def save(path, pixels):
    ok, buf = cv2.imencode(path.suffix, pixels)
    if not ok:
        raise ValueError(path)
    path.write_bytes(buf.tobytes())


def stand(name, near, far, out):
    observations = object_observations(far, near)
    points = {}
    for camera, bgr in [('near', near), ('far', far)]:
        if bgr is None:
            continue
        overlay, mask, point = stand_overlay(bgr, camera)
        save(out / f'{name}_{camera}_overlay.jpg', overlay)
        save(out / f'{name}_{camera}_mask.png', mask)
        points[camera] = point
    print(f'{name}: {len(observations)} ЦО. Точка в ближнем кадре, пиксели — {points.get("near")}')
    for bearing, distance, kind in observations:
        print(f'  {kind:5}   {100*distance:5.1f} см   {math.degrees(bearing):+5.1f}°')
    return observations, points


def ring_lab(out):
    cameras = json.loads((CALIB / 'cameras.json').read_text(encoding='utf8'))['cameras']
    detector = RingDetector(cameras, oval=True, flex=True)
    raw = image(EXAMPLES / 'lab_near.jpg')
    obs = detector.near(raw)
    if obs is None or obs.clipped:
        raise ValueError('В лабораторном кадре обод не определён')
    # Equivalent to Collection.oval_point before the arm moves.
    side = 1 if obs.left >= 0 else -1
    candidate = Point(1000*(rim_offset(side) - obs.left), 1000*obs.forward - 131)
    table = load_table(CALIB / 'near_pick.json', 'simulation_only')
    if not table.accepts(candidate):
        raise ValueError('Точка обода вне таблицы захвата')
    overlay, mask = annotate(detector, raw, 'near', obs, candidate)
    save(out / 'lab_overlay.jpg', overlay)
    save(out / 'lab_mask.png', mask)
    print('Гофра в лаборатории. Кандидат относительно плеча', describe(candidate))
    return describe(candidate)


def legacy(out):
    # Different optics and colour conventions in the 13_3 ring experiment.
    color = 'зелёный'
    near = vision_at(CALIB / 'detector_config_sim.yaml', CALIB, color, simulated=True)
    far = vision_at(CALIB / 'far/detector_config_far_sim.yaml', CALIB / 'far', color, simulated=True)
    distant, _ = next(preview_images(far, [EXAMPLES / 'sim13_far_0.png']))
    if not distant.near_ok:
        raise ValueError(far.error)
    gate = Lock(load_table(CALIB / 'near_pick.json', 'simulation_only'))
    confirmed = []
    for index, (frame, t) in enumerate(preview_images(near, sorted(EXAMPLES.glob('sim13_near_*.png')))):
        if not frame.near_ok:
            raise ValueError(near.error)
        candidates = from_vision(frame, near.frames, color)
        point = gate.observe(frame.t, t, candidates)
        confirmed.append(bool(point))
        if index == 0 and not Camera(far).merge(frame, distant).tubes:
            raise ValueError('Пустой результат слияния камер 13_3')
    if confirmed != [False, False, True]:
        raise ValueError(f'Кандидат не подтверждён по трём кадрам ({gate.reason})')
    mark(near, point, out / 'sim13_grip.jpg')
    print('13_3. Обод зелёного кольца, подтверждение на третьем кадре', describe(point))
    return describe(point)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--near', type=Path, help='Изображение ближней камеры стенда')
    parser.add_argument('--far', type=Path, help='Изображение дальней камеры стенда')
    parser.add_argument('--out', type=Path, default=BASE / 'results')
    parser.add_argument('--check', action='store_true', help='Проверить ответы на контрольных кадрах')
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    if args.near or args.far:
        if args.check:
            parser.error('--check требует контрольные кадры из examples')
        shots = {'custom': (args.near, args.far)}
    else:
        shots = {name: (EXAMPLES / f'{name}_near.jpg', EXAMPLES / f'{name}_far.jpg')
                 for name in ('objects', 'blocks', 'pair', 'pair_next')}

    report = {}
    memory = SpatialMemory()
    for name, files in shots.items():
        near, far = (image(f) if f else None for f in files)
        observations, points = stand(name, near, far, out)
        report[name] = dict(detections=[dict(kind=k, bearing_rad=b, range_m=d) for b,d,k in observations],
                            grip_px=points)
        if name in ('pair', 'pair_next'):
            # Both images come from a stationary robot at the origin.
            memory.update(.05 if name == 'pair_next' else 0., (0., 0., 0.), observations)
            report[name]['memory'] = [track.public() for track in memory.items]
        if name == 'blocks':
            report[name]['yellow_obstacles'] = len(cube_observations(far))
    if 'custom' not in shots:
        report['lab'] = ring_lab(out)
        report['sim13'] = legacy(out)
    if args.check:
        # Also smoke-test the supplementary modules without opening devices.
        import near_camera_ver_13, vision_default_ver_13, vision_object_ver_13, vision_cube_ver_13
        from twin.sonar13_vision import SonarVision
        assert SonarVision and near_camera_ver_13 and vision_default_ver_13
        assert vision_object_ver_13 and vision_cube_ver_13
        assert [o['kind'] for o in report['objects']['detections']] == ['flex', 'oval', 'cube', 'ring']
        assert report['objects']['grip_px']['near'] and report['objects']['grip_px']['far'] is None
        assert not report['blocks']['detections'] and report['blocks']['yellow_obstacles'] > 0
        assert len(report['pair']['detections']) == 2 and not report['pair']['memory']
        assert len(memory.items) == 2 and all(p.hits == 2 and p.kind == 'flex' for p in memory.items)
        print('Проверки пройдены.')
    (out / 'detections.json').write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n',
                                         encoding='utf8')


if __name__ == '__main__':
    main()
