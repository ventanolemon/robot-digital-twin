"""Render a recorded flex experiment in the current MuJoCo scene.

    python tools/review_run.py --source test --stiffness medium --check
    python tools/review_run.py --source current --stiffness firm --video

Only forward kinematics is evaluated. Neither control nor dynamics is replayed.
The Test archive is read from local Git objects, without fetching or checkout.
"""

import argparse
from contextlib import closing
import gzip
import hashlib
from io import BytesIO
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import cv2
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from twin.collection import Replay, build_scene
from twin.oval import in_bin

TEST = '581b8ee9b6bf486b192133d9ccd7ca35b3bf3a6c'
ARCHIVE = {
    'soft': '68424b3ac107770265bfc9f72bfb99e688c7e3967453bd6f7c021db480996f69',
    'medium': '38ba701f90495ce8bda5c545fc835007a552f5e6efc5e7e7e9d0ee2d3f2f18c0',
    'firm': 'd9f6cfe019fb6aded2af4bcc600a8733660cb98ec9c28844784f4e34abd22306',
}
LABEL = {'soft': 'Мягкая', 'medium': 'Средняя', 'firm': 'Жёсткая'}


def read_recording(source, stiffness):
    if source not in ('test', 'current') or stiffness not in ARCHIVE:
        raise ValueError('Неизвестный источник или жёсткость')
    path = f'viewer/replays/flex-{stiffness}.json.gz'
    if source == 'test':
        try:
            raw = subprocess.run(
                ['git', '--no-lazy-fetch', '--no-replace-objects', 'cat-file', 'blob',
                 f'{TEST}:experiments/{path}'],
                cwd=ROOT, capture_output=True, stdin=subprocess.DEVNULL, timeout=10, check=True,
            ).stdout
        except (OSError, subprocess.SubprocessError) as exc:
            raise RuntimeError(f'Для --source test нужен локальный Git с коммитом {TEST}') from exc
        if hashlib.sha256(raw).hexdigest() != ARCHIVE[stiffness]:
            raise ValueError('Контрольная сумма повтора Test не совпала')
    else:
        raw = (ROOT / path).read_bytes()
    with gzip.GzipFile(fileobj=BytesIO(raw)) as stream:
        payload = stream.read(2_000_001)
    if len(payload) > 2_000_000:
        raise ValueError('Неожиданно большой повтор')
    data = json.loads(payload)
    if data['result']['stiffness'] != stiffness or not 0.001 <= data['dt'] <= 1:
        raise ValueError('Неверные параметры повтора')
    return data


def open_replay(source, stiffness):
    data = read_recording(source, stiffness)
    br = build_scene(flex=True, stiffness=stiffness)
    frames = data['frames']
    if len(frames) < 2 or any(len(frame) != 6 for frame in frames):
        raise ValueError('Повреждённая последовательность кадров')
    qpos = np.asarray([frame[2] for frame in frames], dtype=float)
    if qpos.shape != (len(frames), br.m.nq) or not np.isfinite(qpos).all():
        raise ValueError('Координаты повтора несовместимы со сценой')
    # Replay's in-memory path lets both sources share the exact viewer seek code.
    capture = SimpleNamespace(frames=frames, dt=data['dt'], delivered=data['result']['delivered'])
    return Replay('last', br, capture)


def font(size, bold=False):
    from matplotlib.font_manager import FontProperties, findfont
    return ImageFont.truetype(findfont(FontProperties(family='DejaVu Sans',
                                                     weight='bold' if bold else 'normal')), size)


def keyframes(rep):
    """Follow phase transitions instead of assuming a fixed frame count."""
    for phase, fraction in [('Сжатие', .78), ('Проверка удержания', .6),
                            ('Разжим над контейнером', .15)]:
        ids = [i for i, row in enumerate(rep.frames) if row[0] == phase]
        if not ids:
            raise ValueError(f'В повторе отсутствует фаза «{phase}»')
        yield ids[round((len(ids) - 1) * fraction)]
    yield len(rep.frames) - 1


def render(rep, label, out, video):
    m, d = rep.br.m, rep.br.d
    m.vis.headlight.ambient[:] = .51
    m.vis.headlight.diffuse[:] = .39
    m.vis.headlight.specular[:] = .12
    m.geom('floor').rgba[:] = [.63, .69, .74, 1]
    m.site_rgba[:, 3] = 0
    m.light_castshadow[:] = 0
    cam = mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    angles = [((.201, .018, .055), .208, -18, 145),
              ((.159, 0, .172), .408, -18, 140),
              ((.096, 0, .232), .398, -25, 68),
              ((.018, 0, .195), .232, -65, 108)]
    overview = ((.048, 0, .146), .529, -22, 117)
    picks = list(keyframes(rep))

    def frame(i, view):
        rep.seek(i * rep.dt)
        cam.lookat[:], cam.distance, cam.elevation, cam.azimuth = view
        renderer.update_scene(d, camera=cam)
        return Image.fromarray(renderer.render())

    with mj.Renderer(m, height=480, width=832) as renderer:
        sheet = Image.new('RGB', (1744, 1226), '#f4f7fa')
        draw = ImageDraw.Draw(sheet)
        draw.text((28, 16), '4WD   /   Укладка гибкого кольца', font=font(41, True), fill='#142f49')
        draw.text((30, 78), label, font=font(25), fill='#36576d')
        title = font(25, True)
        for n, i in enumerate(picks):
            x, y = 28 + 856 * (n % 2), 142 + 540 * (n // 2)
            sheet.paste(frame(i, angles[n]), (x, y))
            caption = f'{rep.position:05.2f} с    /    {rep.phase}'.replace('.', ',')
            draw.text((x + 3, y + 486), caption, font=title, fill='#15344b')
        sheet.save(out.with_suffix('.png'))
        if video:
            save_video(rep, lambda i: frame(i, angles[-1] if i > picks[2] + 45 else overview),
                       out.with_suffix('.mp4'), label)


def save_video(rep, frame, path, label):
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), 1 / rep.dt, (832, 544))
    if not writer.isOpened():
        raise RuntimeError('OpenCV не открыл кодировщик MP4')
    title, number = font(18, True), font(15)
    try:
        for i in range(len(rep.frames)):
            img = Image.new('RGB', (832, 544), '#112338')
            img.paste(frame(i), (0, 0))
            panel = ImageDraw.Draw(img)
            panel.text((18, 484), rep.phase, font=title, fill='white')
            panel.text((18, 511), label, font=number, fill='#b9dceb')
            panel.text((814, 488), f'{rep.position:.2f} с'.replace('.', ','), anchor='ra',
                       font=number, fill='#83e5cf')
            panel.rectangle((0, 540, 832 * i / (len(rep.frames) - 1), 543), fill='#83e5cf')
            writer.write(cv2.cvtColor(np.asarray(img), cv2.COLOR_RGB2BGR))
    finally:
        writer.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=('current', 'test'), default='current')
    parser.add_argument('--stiffness', choices=ARCHIVE, default='medium')
    parser.add_argument('--out', type=Path, default=ROOT / 'out' / 'review')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Сверить запись без рендера')
    mode.add_argument('--video', action='store_true', help='Сохранить также MP4')
    args = parser.parse_args()
    with closing(open_replay(args.source, args.stiffness)) as rep:
        rep.seek(rep.duration)
        result = dict(source=args.source, stiffness=args.stiffness, frames=len(rep.frames),
                      duration_s=rep.duration, recorded_delivered=rep.delivered,
                      final_pose_in_bin=bool(in_bin(rep.br)))
        if not args.check:
            args.out.mkdir(parents=True, exist_ok=True)
            out = args.out / f'{args.source}-flex-{args.stiffness}'
            source = 'Test 581b8ee' if args.source == 'test' else 'Текущая версия'
            outcome = 'Укладка подтверждена' if rep.delivered else 'Укладка не подтверждена'
            label = f'Повтор  •  {source}  •  {LABEL[args.stiffness]} гофра  •  {outcome} в записи'
            render(rep, label, out, args.video)
            result['sheet'] = str(out.with_suffix('.png'))
            if args.video:
                result['video'] = str(out.with_suffix('.mp4'))
        print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
