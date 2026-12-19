"""Проверка одной Pi Camera и калибровочного листа. Не открывает USB и не командует приводами.
Запускайте из каталога robot_ver_13_3 с папками robot и color_floor_robot_v2.
"""
import argparse
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace

import cv2
import numpy as np
import yaml

ROOT = Path.cwd()
MAIN = ROOT / "robot/main"
DET = ROOT / "color_floor_robot_v2"
if not (MAIN/"vision/vision_color_floor_ver_13.py").is_file():
    sys.exit("Перейдите в папку robot_ver_13_3 и повторите запуск.")
sys.path[:0] = [str(MAIN/name) for name in ("common", "vision", "manipulator")]
from vision_color_floor_ver_13 import COLOR_NAMES, cfd, create_vision

DATA = MAIN/"calib/data"
CAL = [(x, y) for y in (2.5, 7., 11.5) for x in (-5., -2., 2., 5.)]
TEST = [(-3., 4.5), (3., 4.5), (0., 7.), (-3., 9.5), (3., 9.5)]
NAMES = list(map(str, range(1, 13))) + list("ABCDE")


def fit_floor(pts, width, height):
    points = np.array(pts, np.float64).reshape(17, 2)
    if not np.isfinite(points).all() or (points < 0).any() or (points >= [width, height]).any():
        raise ValueError("Проверьте координаты щелчков.")
    H, _ = cv2.findHomography(points[:12], np.array(CAL), 0)
    if H is None or np.linalg.matrix_rank(H) < 3:
        raise ValueError("Переснимите метки.")
    mapped = cv2.perspectiveTransform(points[:, None, :], H)[:, 0, :]
    err = np.linalg.norm(mapped - np.asarray(CAL+TEST), axis=1)
    if not np.isfinite(err).all():
        raise ValueError("Некорректная проекция.")
    print("Макс. ошибка 1-12, мм", round(10*max(err[:12]), 2))
    print("Контроль A-E, мм", np.round(10*err[12:], 2))
    if max(err) > .20:
        raise ValueError("Есть ошибка более 2 мм. Проверьте порядок, оптику и масштаб листа. Файл не записан.")
    return dict(image_width=width, image_height=height, homography_image_to_floor=H.tolist(),
                undistorted=True, image_points_px=points[:12].tolist(), floor_points_cm=CAL,
                points_count=12, inliers=12, reprojection_rms_cm=float(np.sqrt(np.mean(err[:12]**2))),
                max_reprojection_error_cm=float(max(err[:12])), check_errors_mm=(10*err[12:]).tolist())


def sheet(cfg, frame):
    h, w = frame.shape[:2]
    intr = DET/cfg["calibration"]["intrinsics_file"]
    K, dist = cfd.scaled_camera_matrix(json.loads(intr.read_text(encoding="utf8")), w, h)
    work = cv2.undistort(frame, K, dist)
    pts = []
    win = "1-12 then A-E | Backspace: undo | S: save | Q: exit"

    def click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < len(NAMES):
            pts.append((x, y))

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 960, 720)
    cv2.setMouseCallback(win, click)
    try:
        while True:
            img = work.copy()
            for label, point in zip(NAMES, pts):
                cv2.drawMarker(img, point, (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
            nxt = "Click " + NAMES[len(pts)] if len(pts) < 17 else "S to check and save"
            cv2.putText(img, nxt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 255), 2)
            cv2.imshow(win, img)
            k = cv2.waitKey(40) & 255
            if k in (27, 81, 113) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                return
            if k in (8, 127) and pts:
                pts.pop()
            if k in (83, 115) and len(pts) == 17:
                data = fit_floor(pts, w, h)
                out = Path("floor_near_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
                with out.open("x", encoding="utf8") as f:
                    json.dump(data, f, indent=2)
                print("Кандидат калибровки", out, "Штатный профиль не изменён.")
                return
    finally:
        cv2.destroyAllWindows()


def input_frame(args, cfg):
    if args.image:
        raw = cv2.imdecode(np.frombuffer(args.image.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
    else:
        source = cfd.CameraSource(cfg)
        try:
            raw = source.read_raw()
        finally:
            source.close()
    cc = cfg["camera"]
    if raw is None or raw.shape[1::-1] != (cc["width"], cc["height"]):
        raise ValueError("Проверьте камеру и размер исходного кадра.")
    if args.snap:
        ok, encoded = cv2.imencode(".png", raw)
        if not ok:
            raise ValueError("Нет PNG.")
        with args.snap.open("xb") as f:
            f.write(encoded.tobytes())
        print("Исходный кадр без поворота", args.snap)
        return
    orient = SimpleNamespace(rotate=cc.get("rotate_180"), flip_h=cc.get("flip_horizontal"),
                             flip_v=cc.get("flip_vertical"))
    return cfd.CameraSource.orient(orient, raw)


def observe(args, cfg, folder):
    if args.floor:
        cfg["calibration"]["floor_file"] = str(args.floor.resolve())
    floor = DET / cfg["calibration"]["floor_file"]
    marks = json.loads(floor.read_text(encoding="utf8"))["floor_points_cm"]
    print("Метки от плеча, см по Y", sorted(set(p[1] for p in marks)))
    if min(p[1] for p in marks) > 10:
        print("ВНИМАНИЕ. Метки далеко от плеча. Проверьте калибровку ближней зоны.")
    tmp = Path(folder)/"check.yaml"
    tmp.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf8")
    selected = None if args.color == "ALL" else [COLOR_NAMES[args.color]]
    v = create_vision(str(DATA), config=str(tmp), colors=selected)
    if not v.frames.calibrated:
        print("Нет измеренного frames.json. Координаты и выбор точки предварительные.")
    print("Гомография", floor.name)
    if v.sheet_pose is not None:
        print(f"Оценка высоты по листу для поправки на толщину трубки {v.axis_height:.1f} см.")
    else:
        print("Высота и наклон из Frames", v.frames.cam_height_cm, v.frames.cam_pitch_deg)
    if args.image:
        img = input_frame(args, cfg)
        v.cam = SimpleNamespace(latest=lambda: (time.monotonic(), img, img), error="")
    else:
        v.start()
    count = hits = 0
    preview = None
    started = time.monotonic()
    try:
        while time.monotonic() - started < 30 and count < (1 if args.image else 20):
            vf = v.process()
            if v.error or v.cam.error:
                raise RuntimeError(v.error or v.cam.error)
            if vf and vf.near_ok:
                count += 1
                if vf.near:
                    hits += 1
                    for q in vf.near:
                        r, x = v.frames.robot_to_arm(q.x, q.z) if v.frames.calibrated else (100*q.z, 100*q.x)
                        kind = "кольцо" if getattr(q, "closed", False) else (
                            "дуга" if getattr(q, "curved", False) else "пятно")
                        print(f"{count:2d}  {q.color}  {kind}  вправо {10*x:+.1f} мм, вперёд {10*r:.1f} мм,"
                              f" ось {q.phi:+.1f}°, пиксель {q.px}", flush=True)
                else:
                    print(count, "цели нет", flush=True)
                if args.preview and (count == 1 or hits == 1 and vf.near):
                    preview = v.images().get("near")
            if not args.image:
                time.sleep(.1)
    finally:
        if not args.image:
            v.stop()
    print(f"Кадров с целью {hits}/{count}. Координаты относятся к выбранной точке захвата.")
    if not count:
        raise RuntimeError("Нет свежих кадров.")
    if args.preview:
        if preview is None:
            raise RuntimeError("Кадр для разметки устарел.")
        ok, data = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 94])
        if not ok:
            raise RuntimeError("Не удалось сохранить разметку.")
        with args.preview.open("xb") as out:
            out.write(data.tobytes())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    action = p.add_mutually_exclusive_group()
    action.add_argument("--sheet", action="store_true", help="отметить 1-12 и A-E в окне OpenCV")
    action.add_argument("--snap", type=Path, help="снять исходный кадр PNG")
    action.add_argument("--floor", type=Path, help="подставить файл калибровки только для этой проверки")
    p.add_argument("--image", type=Path, help="исходный кадр из --snap вместо камеры")
    p.add_argument("--color", default="ALL", choices=["ALL", *sorted(COLOR_NAMES)])
    p.add_argument("--preview", type=Path, help="сохранить разметку в новый файл JPEG")
    args = p.parse_args()
    cfg = cfd.load_config(str(DET/"detector_config_raspberry_pi.yaml"))
    if args.snap or args.sheet:
        frame = input_frame(args, cfg)
        if args.sheet:
            sheet(cfg, frame)
    else:
        with tempfile.TemporaryDirectory() as folder:
            observe(args, cfg, folder)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError, cv2.error, KeyError, ImportError) as exc:
        sys.exit(str(exc))
