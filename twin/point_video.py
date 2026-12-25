"""Запись опыта 13.3 из поз MuJoCo. Метка T относится к позе в момент съёмки."""
from contextlib import contextmanager
from functools import lru_cache
from pathlib import Path
import shutil
import subprocess

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont


BG, PANEL, RULE = '#0d1620', '#162331', '#34485a'
INK, MUTED, MINT, GOLD = '#f0f6fc', '#a8bccd', '#59e1c3', '#ffce6a'
STAGES = {'start': 'Старт', 'hover': 'Подвод', 'confirm': 'Проверка',
          'pick': 'Спуск', 'grip': 'Сжатие', 'lift': 'Подъём', 'check_hold': 'Контроль'}
SIZE = (1600, 900)
FPS = 10


@lru_cache(None)
def _font(size, bold=False):
    try:
        return ImageFont.truetype('segoeuib.ttf' if bold else 'segoeui.ttf', size)
    except OSError:
        from matplotlib import get_data_path
        path = Path(get_data_path()) / 'fonts/ttf' / ('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf')
        return ImageFont.truetype(str(path), size)


def _view(pos, zoom):
    # Координаты объекта нужны только для выбора ракурса после опыта.
    x, y, _ = pos
    cam = mujoco.MjvCamera()
    side = 1 if y >= 0 else -1
    cam.azimuth = 180 - side * (43 - 30 * zoom)
    cam.elevation = -23 + zoom * 10
    cam.distance = .36 - .18 * zoom
    cam.lookat[:] = (.16 + zoom*(x-.16), y*(.27+.20*zoom), .096 - .054*zoom)
    return cam


def _annotate(main, near, row, trace, progress):
    im = Image.new('RGB', SIZE, BG)
    d = ImageDraw.Draw(im)

    def text(x, y, title, size=22, color=INK, bold=False, anchor='lm'):
        d.text((x, y), title, fill=color, font=_font(size, bold), anchor=anchor)

    def number(value):
        return f'{value:.1f}'.replace('.', ',')

    text(32, 46, 'Захват по контрольным точкам', 36, bold=True)
    text(642, 48, 'Цифровой двойник   /   MuJoCo   /   13.3', 23, MUTED)
    text(1568, 46, number(row['t']) + ' с', 30, MINT, True, 'rm')
    d.rectangle((0, 90, SIZE[0], 93), RULE)
    d.rectangle((0, 90, round(progress*SIZE[0]), 93), MINT)

    im.paste(Image.fromarray(main), (32, 120))
    phase = row['phase']
    stage = list(STAGES).index(phase) if phase in STAGES else -1
    if stage == -1:
        text(32, 752, 'Остановка', 25, '#ff907b', True)
    else:
        for i, label in enumerate(STAGES.values()):
            x = 32 + 148*i
            color = MINT if i == stage else INK if i < stage else MUTED
            d.rectangle((x, 722, x+136, 725), MINT if i <= stage else RULE)
            text(x, 752, label, 21, color, i == stage)
    d.rectangle((32, 794, 1055, 869), PANEL)
    text(50, 832, 'Высота центра кольца', 22, MUTED)
    text(414, 831, number(row['height']*1000)+' мм', 26, INK, True, 'rm')
    # На графике ноль совпадает с полом. Масштаб не меняется между кадрами.
    d.line((444, 855, 733, 855), RULE, 2)
    if len(trace) > 1:
        d.line(trace, MINT, 3)
    x, y = trace[-1]
    d.ellipse((x-4, y-4, x+4, y+4), MINT)
    text(770, 832, 'Контакт губок', 22, MUTED)
    text(1034, 831, f"{row['contact']} / 2", 27, MINT if row['contact'] == 2 else INK, True, 'rm')

    text(1088, 136, 'T', 27, GOLD, True)
    text(1126, 136, 'Цель в кадре', 26, bold=True)
    point = row['target']
    xy = f'{round(point[0])}, {round(point[1])} px' if point is not None else 'Нет точки'
    text(1568, 136, xy, 22, GOLD, anchor='rm')
    # Крест измерения и окружность допуска в координатах камеры 1280 × 960.
    layer = Image.fromarray(near)
    marks = ImageDraw.Draw(layer)
    for key in ('reference', 'target'):
        px = row[key]
        if px is None:
            continue
        u, v = [round(z * 480 / 1280) for z in px]
        if key == 'reference':
            r = round(row.get('radius', 12)*480/1280)
            marks.ellipse((u-r, v-r, u+r, v+r), outline=BG, width=3)
            marks.ellipse((u-r+1, v-r+1, u+r-1, v+r-1), outline=MINT)
        else:
            for dx, dy in ((0, 1), (0, -1), (1, 0), (-1, 0)):
                line = (u+dx*7, v+dy*7, u+dx*21, v+dy*21)
                marks.line(line, BG, width=6)
                marks.line(line, GOLD, width=3)
            marks.ellipse((u-2, v-2, u+2, v+2), GOLD, BG)
    im.paste(layer, (1088, 168))
    if point is not None:
        d.line((1088, 555, 1104, 555), GOLD, 2)
        d.line((1096, 547, 1096, 563), GOLD, 2)
        text(1116, 554, 'Замер', 21, GOLD)
    if row['reference'] is not None:
        d.ellipse((1258, 547, 1274, 563), outline=MINT, width=2)
        text(1285, 554, 'Допуск', 21, MINT)
    if 'camera_t' in row and 'camera_qpos' in row:
        text(1568, 554, 'Кадр ' + number(row['camera_t']) + ' с', 20, MUTED, anchor='rm')

    text(1088, 607, 'M', 27, MINT, True)
    text(1126, 607, 'Захват относительно корпуса', 24, bold=True)
    for i, (x, label) in enumerate(zip((1088, 1270, 1417), ('Вперёд', 'Влево', 'Вверх'))):
        value = '—' if row.get('tip_mm') is None else str(round(row['tip_mm'][i]))
        text(x, 646, f'{label} {value} мм', 19, MINT)
    text(1088, 697, 'Привод', 21, MUTED)
    text(1434, 697, 'Задание', 21, MUTED, anchor='rm')
    text(1568, 697, 'Датчик', 21, MINT, anchor='rm')
    for i, (ch, name) in enumerate(zip((4, 8, 6), ('Плечо', 'Локоть', 'Губки'))):
        y = 743 + 52*i
        d.line((1088, y-24, 1568, y-24), RULE, 1)
        text(1088, y, f'CH{ch}', 21, MUTED)
        text(1160, y, name, 23, INK)
        for key, x, color in [('goal', 1434, INK), ('angles', 1568, MINT)]:
            a = row[key][i] if row[key] is not None else None
            text(x, y, '—' if a is None else number(a)+'°', 24, color, True, 'rm')
    return np.asarray(im)


@contextmanager
def _writer(path):
    # В проекте может уже лежать FFmpeg от генератора предыдущих роликов.
    local = Path(__file__).resolve().parents[1] / 'build/movie-deps/imageio_ffmpeg/binaries'
    exe = shutil.which('ffmpeg') or next(local.glob('ffmpeg-*.exe'), None)
    if exe is None:
        try:
            from imageio_ffmpeg import get_ffmpeg_exe
            exe = get_ffmpeg_exe()
        except (ImportError, RuntimeError):
            writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), FPS, SIZE)
            if not writer.isOpened():
                raise RuntimeError('Не удалось создать MP4. Проверьте FFmpeg.')
            try:
                yield lambda rgb: writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            finally:
                writer.release()
            return
    cmd = [str(exe), '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo',
           '-pix_fmt', 'rgb24', '-s', f'{SIZE[0]}x{SIZE[1]}', '-r', str(FPS), '-i', 'pipe:0',
           '-an', '-c:v', 'libx264', '-crf', '17', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        yield lambda rgb: proc.stdin.write(rgb.tobytes())
    if proc.returncode:
        raise subprocess.CalledProcessError(proc.returncode, cmd)


def render_video(bridge, frames, output):
    """Пишет 10 кадров/с. Рендер работает на своих данных, без шагов симуляции."""
    if not len(frames):
        raise ValueError('Нет кадров для записи')
    path = Path(output)
    path.parent.mkdir(exist_ok=True, parents=True)
    m = bridge.m
    data = mujoco.MjData(m)
    data.qpos[:] = frames[0]['qpos']
    mujoco.mj_forward(m, data)
    target = data.body('target_0').xpos.copy()
    grip = next((f['t'] for f in frames if f['phase'] == 'grip'), float('inf'))
    lift = next((f['t'] for f in frames if f['phase'] == 'lift'), float('inf'))
    top = max(.02, max(f['height'] for f in frames))
    trace = []
    last_camera = None

    def smooth(x):
        a = max(0., min(1., x))
        return a*a*(3-2*a)

    with mujoco.Renderer(m, height=584, width=1024) as main, \
            mujoco.Renderer(m, height=360, width=480) as near, _writer(path) as write:
        for i, row in enumerate(frames):
            data.qpos[:] = row['qpos']
            mujoco.mj_forward(m, data)
            t = row['t']
            zoom = smooth((t-grip+2)/2) * (1-smooth((t-lift)/2))
            main.update_scene(data, camera=_view(target, zoom))
            # Экспозиция только обзорного ракурса. Не менять свет камеры робота.
            if main.scene.nlight >= 2:
                main.scene.lights[0].ambient[:] = (.36, .38, .41)
                main.scene.lights[1].diffuse[:] = (.59, .62, .68)
            camera_pose = row.get('camera_qpos', row['qpos'])
            if camera_pose is not last_camera:
                data.qpos[:] = camera_pose
                mujoco.mj_forward(m, data)
                near.update_scene(data, camera='cam_near')
                near_rgb = near.render()
                last_camera = camera_pose
            progress = i / max(1, len(frames)-1)
            trace.append((444+round(289*progress), 855-round(48*row['height']/top)))
            write(_annotate(main.render(), near_rgb, row, trace, progress))
    return path
