"""Near camera to arm-space point and preview. No serial port, motor or servo writes."""
import argparse
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace

if __package__:
    from .pick_control import Lock, Point, Table, from_vision, preferred
else:
    from pick_control import Lock, Point, Table, from_vision, preferred


def load_table(path, source):
    data = json.loads(Path(path).read_text(encoding='utf8'))
    if data.pop('source') != source:
        raise ValueError(f'Нужен профиль {source}. Калибровку модели на роботе применять нельзя.')
    return Table(**data)


def vision_at(config, calib, color, simulated=False):
    """Resolve the two camera files next to the profile, even after moving the checkout."""
    import yaml
    import vision_color_floor_ver_13 as vision
    config, calib = Path(config).resolve(), Path(calib).resolve()
    cfg = vision.cfd.load_config(str(config))
    for key in ('floor_file', 'intrinsics_file'):
        name = cfg['calibration'][key]
        if simulated:
            name = name.replace('\\', '/').split('/')[-1]
        cfg['calibration'][key] = str(config.parent / name)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'detector_config.yaml'
        path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding='utf8')
        if simulated:
            # Frames.load reads the mount from detector_config.yaml.
            (Path(tmp) / 'frames.json').write_bytes((calib / 'frames.json').read_bytes())
            calib = Path(tmp)
        return vision.create_vision(str(calib), config=str(path), colors=[color])


def preview_images(vis, paths):
    import cv2
    import numpy as np
    from vision_color_floor_ver_13 import cfd
    cfg = vis.cfg['camera']
    orient = SimpleNamespace(rotate=cfg.get('rotate_180'), flip_h=cfg.get('flip_horizontal'),
                             flip_v=cfg.get('flip_vertical'))
    for i, path in enumerate(paths):
        raw = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
        if raw is None or raw.shape[1::-1] != vis.size:
            raise ValueError(f'Нужен исходный кадр {vis.size} без поворота, проверьте {path}')
        image = cfd.CameraSource.orient(orient, raw)
        stamp = 1.0 + .25 * i
        vis.cam = SimpleNamespace(latest=lambda: (stamp, image, raw), error='')
        yield vis.process(), stamp


def preview_live(vis):
    vis.start()
    try:
        end = time.monotonic() + 20
        while time.monotonic() < end:
            frame = vis.process()
            if vis.cam.error:
                raise RuntimeError(vis.cam.error)
            if frame is not None:
                yield frame, time.monotonic()
            time.sleep(.02)
    finally:
        vis.stop()


def describe(p):
    return dict(x_right_mm=round(p.x, 2), y_forward_mm=round(p.y, 2),
                tangent_deg=round(p.phi, 2))


def mark(vis, p, path):
    """Show the selected candidate, which can differ from the detector's default."""
    import cv2
    if vis.frames.calibrated:
        x, z = vis.frames.arm_to_robot(p.y/10, p.x/10)
    else:
        x, z = p.x/1000, p.y/1000
    pixel = vis._pixel_of(x, z, 1.)
    # Same rectified frame as the detector. Raw pixels have different distortion.
    image = vis._snapshot[1].copy()
    cv2.circle(image, pixel, 31, (5, 19, 32), 6, cv2.LINE_AA)
    cv2.drawMarker(image, pixel, (0, 231, 255), cv2.MARKER_CROSS, 84, 6, cv2.LINE_AA)
    label = f'PREVIEW    X {p.x:+.1f} mm     Y {p.y:.1f} mm     {p.phi:+.1f} deg'
    cv2.rectangle(image, (0, 0), (image.shape[1], 58), (35, 28, 18), -1)
    cv2.putText(image, label, (20, 39), cv2.FONT_HERSHEY_SIMPLEX, .89,
                (230, 243, 254), 2, cv2.LINE_AA)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 94])[1].tobytes())


def main():
    from dataclasses import asdict
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--camera', action='store_true', help='Pi Camera, просмотр без приводов')
    modes.add_argument('--images', type=Path, nargs='+', help='исходные кадры Pi по порядку')
    modes.add_argument('--xy', type=float, nargs=2, metavar=('X_MM', 'Y_MM'))
    parser.add_argument('--color', default='PINK')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--calib', type=Path)
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument('--table', type=Path, help='измеренная таблица стенда')
    profiles.add_argument('--paired-profile', type=Path, help='профиль CH4 и CH8 либо CH9 с измерениями зазора')
    parser.add_argument('--route', type=Path, help='сохранить парную траекторию без открытия USB')
    parser.add_argument('--preview', type=Path, help='JPEG с выбранной точкой')
    args = parser.parse_args()
    table = load_table(args.table, 'measured') if args.table else None
    pair = None
    if args.paired_profile:
        if not __package__:
            sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from lab_near.direct_arm.paired_pick import BenchPlan
        pair = BenchPlan.load(args.paired_profile)
        table = pair.table
    elif args.route:
        parser.error('--route требует --paired-profile')

    def show_plan(point):
        if pair is None:
            print('План без движения, CH4/CH8/CH6', table.plan(point))
            return
        route = [asdict(frame) for frame in pair.compile(point)]
        print('Парная траектория без движения. Число точек', len(route))
        if args.route:
            payload = dict(point=describe(point), channels=[4, pair.elbow_channel], pulse_unit='us',
                           feedback_unit='mV', preview_only=True, route=route)
            args.route.parent.mkdir(parents=True, exist_ok=True)
            with args.route.open('x', encoding='utf8') as out:
                json.dump(payload, out, indent=2)

    if args.xy:
        if table is None:
            parser.error('--xy требует --table или --paired-profile с измеренными точками')
        show_plan(Point(*args.xy))
        return
    root = Path(__file__).resolve().parents[1] / 'sources/robot_ver_13_3'
    if (Path.cwd() / 'robot/main').is_dir():
        root = Path.cwd()
    main_dir = root / 'robot/main'
    sys.path[:0] = [str(main_dir / d) for d in ('common', 'vision', 'manipulator')]
    from vision_color_floor_ver_13 import COLOR_NAMES
    color = COLOR_NAMES.get(args.color.upper(), args.color.lower())
    if color not in COLOR_NAMES.values():
        parser.error('Неизвестный цвет. Доступны ' + ', '.join(COLOR_NAMES))
    config = args.config or root / 'color_floor_robot_v2/detector_config_raspberry_pi.yaml'
    vis = vision_at(config, args.calib or main_dir / 'calib/data', color)
    if not vis.frames.calibrated:
        print('Нет измеренного frames.json. Координаты от начала листа предварительные.')
    if table is None:
        print('Нет таблицы поз. Доступно измерение точки и смещения.')
    print('Только просмотр. USB не открывается.')
    # Never import or substitute simulation angles when using a physical camera.
    gate = Lock(table) if table and vis.frames.calibrated else None
    stream = preview_images(vis, args.images) if args.images else preview_live(vis)
    marked = False
    try:
        for frame, now in stream:
            if vis.error:
                raise RuntimeError(vis.error)
            points = from_vision(frame, vis.frames, color)
            target = gate.observe(frame.t, now, points) if gate else None
            p = target or preferred([p for p in points if gate and table.accepts(p)]) or preferred(points)
            if args.preview and p and (target or not marked):
                mark(vis, p, args.preview)
                marked = True
            if target:
                print('Точка подтверждена', describe(target))
                show_plan(target)
                return
            if p is None:
                print('Нет подходящего обода', flush=True)
                continue
            note = 'Наблюдение'
            if abs(p.phi) > 12:
                note = 'Нужен участок вдоль губок'
            elif abs(p.x) > 4:
                side = 'влево' if p.x > 0 else 'вправо'
                note = f'Сместить предмет {side} примерно на {abs(p.x):.0f} мм'
            elif gate and not table.accepts(p):
                note = 'Вне измеренного диапазона Y'
            print(note, describe(p), flush=True)
    finally:
        stream.close()
    if args.route:
        raise RuntimeError('Нет подтверждённой точки в системе руки, маршрут не записан')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, TypeError, RuntimeError, OSError, ImportError) as exc:
        sys.exit(str(exc))
