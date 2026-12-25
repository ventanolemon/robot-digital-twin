"""Replay a recorded demo18 trial as a silent movie, without running the controller."""
import argparse
from functools import lru_cache
import json
from pathlib import Path
import shutil
import subprocess
import sys

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from twin.collection import build_scene

STAGES = {
    "home": (1, "Исходное положение"),
    "drive": (2, "Поиск по прямой"),
    "stop": (2, "Проверка положения кольца"),
    "hover": (3, "Подвод над ободом"),
    "descend": (3, "Опускание захвата"),
    "close": (3, "Сжатие губок"),
    "lift": (4, "Подъём кольца"),
    "carry": (4, "Подъём над бортом"),
    "turn": (5, "Поворот по таймеру"),
    "neutral": (5, "Остановка поворота"),
    "centre": (5, "Подвод к контейнеру"),
    "release": (6, "Раскрытие губок"),
    "settle": (6, "Проверка укладки"),
    "abort": (3, "Захват не подтверждён"),
}
ACCENT, PAPER, MUTED, BG = "#5FE4C8", "#FFFFFF", "#ABC1D0", "#102435"


@lru_cache(None)
def font(size, bold=False):
    for name in (Path("C:/Windows/Fonts") / ("segoeuib.ttf" if bold else "segoeui.ttf"),
                 "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(str(name), size)
        except OSError:
            pass
    raise RuntimeError("Install DejaVu Sans")


def txt(draw, x, y, value, size, colour=PAPER, strong=False, anchor="lm"):
    draw.text((x, y), value, font=font(size, strong), fill=colour, anchor=anchor)


def position(x, z, distance, az, el, y=0):
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    camera.lookat[:] = [x, y, z]
    camera.distance, camera.azimuth, camera.elevation = distance, az, el
    return camera


def smooth(t, start, end):
    u = max(0, min(1, (t - start) / (end - start)))
    return u * u * (3 - 2 * u)


def exterior(t, x):
    approach = smooth(t, 3.5, 6.8)
    lift = smooth(t, 7.7, 9.3)
    turn = smooth(t, 9.7, 15.3)
    finish = smooth(t, 14.9, 16.8)
    return position(
        .172 + .72 * x + .055 * approach - .038 * lift - .055 * turn - .04 * finish,
        .122 - .063 * approach + .105 * lift + .069 * turn - .007 * finish,
        1.58 * (.61 - .28 * approach + .245 * lift - .255 * finish),
        118 + 12 * approach - 58 * turn - 20 * finish,
        -26 + 5 * approach - 20 * turn + 9 * finish,
    )


def frame(br, full, inset, qpos, row, total, success):
    # Playback only. qpos includes every body, including the free ring.
    br.d.qpos[:] = qpos
    mj.mj_forward(br.m, br.d)
    t, phase = row["t"], row["phase"]
    stage, title = STAGES[phase]
    full.update_scene(br.d, camera=exterior(t, qpos[0]))
    canvas = Image.new("RGB", (1280, 720), BG)
    canvas.paste(Image.fromarray(full.render()), (0, 74))
    draw = ImageDraw.Draw(canvas)
    txt(draw, 28, 34, "РОБОТ-СБОРЩИК", 21, ACCENT, True)
    txt(draw, 252, 34, "Цифровой двойник   /   MuJoCo", 21, MUTED)
    txt(draw, 1246, 34, f"{t:.2f} с".replace(".", ","), 24, PAPER, True, "rm")
    txt(draw, 965, 101, "Ближняя камера" if t <= 7.7 else "Обод крупным планом", 20, PAPER, True)
    if t <= 7.7:
        camera = "cam_near"
    else:
        x, y, z = np.array(row["ring_world_mm"]) / 1000
        camera = position(x, z, .295, 175 - 95 * smooth(t, 9, 15), -56, y)
    inset.update_scene(br.d, camera=camera)
    canvas.paste(Image.fromarray(inset.render()), (964, 128))
    values = (
        ("Путь по прямой", "%.1f см" % (max(0., row["xy_mm"][0]) / 10)),
        ("Центр над полом", "%.1f см" % (row["ring_world_mm"][2] / 10)),
        ("Контакт губок", f"{row['jaws']} из 2"),
        ("Угол основания", "%.1f°" % max(0., row["yaw_deg"])),
    )
    for j, (label, value) in enumerate(values):
        y = 389 + 59 * j
        txt(draw, 965, y, label, 19, MUTED)
        txt(draw, 1252, y, value.replace(".", ","), 22, PAPER, True, "rm")
        draw.line((965, y + 30, 1252, y + 30), fill="#30495B", width=1)
    if phase == "settle" and t >= total - .55:
        title = "Кольцо лежит в контейнере" if success else "Укладка не подтверждена"
    txt(draw, 27, 662, f"0{stage} / 06", 25, ACCENT, True)
    txt(draw, 164, 662, title, 31, PAPER, True)
    txt(draw, 1252, 662, "Показания модели", 20, MUTED, False, "rm")
    draw.rectangle((0, 712, int(1279 * t / total), 719), fill=ACCENT)
    return canvas


def render(folder, check=False):
    data = json.loads((folder / "result.json").read_text(encoding="utf8"))
    trace = json.loads((folder / "trace.json").read_text(encoding="utf8"))
    positions = np.load(folder / "replay.npz")["qpos"]
    assert data["simulation_only"] and len(trace) == len(positions)
    br = build_scene(pos=np.array(data["start_mm"]) / 1000, oval=data["object"] == "oval")
    br.m.vis.global_.fovy = 29.
    br.m.geom("floor").size[:2] = [10, 10]
    br.m.vis.headlight.ambient[:] = [.52, .54, .58]
    br.m.vis.headlight.diffuse[:] = .3
    br.m.vis.headlight.specular[:] = .16
    br.m.light_diffuse[:] = .56
    br.m.light_specular[:] = .15
    br.m.geom("floor").rgba[:3] = [.69, .74, .79]
    writer = None
    if not check:
        ff = shutil.which("ffmpeg") or next(
            (ROOT / "build/movie-deps/imageio_ffmpeg/binaries").glob("ffmpeg-*.exe"), None)
        if not ff:
            raise RuntimeError("Install ffmpeg and add it to PATH")
        writer = subprocess.Popen([str(ff), "-hide_banner", "-loglevel", "error", "-y",
                                   "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720",
                                   "-r", "20", "-i", "-", "-an", "-vcodec", "libx264",
                                   "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                                   str(folder / "demo18.mp4")], stdin=subprocess.PIPE)
    try:
        with mj.Renderer(br.m, 540, 934) as full, mj.Renderer(br.m, 216, 288) as inset:
            for i, (qpos, row) in enumerate(zip(positions, trace)):
                if check and i not in (22, 82, 150, 179, 238, 269, 283, 319):
                    continue
                picture = frame(br, full, inset, qpos, row, data["duration_s"], data["success"])
                if writer:
                    writer.stdin.write(picture.tobytes())
                else:
                    picture.save(folder / f"preview_{i}.jpg", quality=94)
    finally:
        if writer:
            writer.stdin.close()
            if writer.wait():
                raise RuntimeError("ffmpeg")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--check", action="store_true")
    args = p.parse_args()
    render(args.folder, args.check)
