#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Два этапа калибровки для color_floor_detector.py.

intrinsics: внутренняя калибровка объектива по шахматке (10-20 разных ракурсов).
floor: гомография из undistorted-пикселей в координаты пола, заданные в YAML.
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

from color_floor_detector import CameraSource, load_config, scaled_camera_matrix

HERE = os.path.dirname(os.path.abspath(__file__))


def atomic_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def default_intrinsics_path(cfg):
    return os.path.join(HERE, cfg["calibration"]["intrinsics_file"])


def default_floor_path(cfg):
    return os.path.join(HERE, cfg["calibration"]["floor_file"])


def calibrate_intrinsics(args, cfg):
    """Снимает несколько положений шахматки и рассчитывает K и коэффициенты дисторсии."""
    cols, rows = args.board_cols, args.board_rows
    if cols < 3 or rows < 3 or args.square_cm <= 0:
        raise RuntimeError("Нужно задать board-cols/rows >= 3 и положительный square-cm")
    source = CameraSource(cfg)
    object_template = np.zeros((rows * cols, 3), np.float32)
    object_template[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    object_template[:, :2] *= float(args.square_cm)
    object_points, image_points = [], []
    image_size = None
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE
    print("Шахматка: %d x %d внутренних углов, клетка %.2f см." % (cols, rows, args.square_cm))
    print("SPACE — добавить текущий ракурс; Q — закончить (нужно минимум 8, лучше 15-20).")
    try:
        while True:
            frame = source.read()
            if frame is None:
                continue
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            image_size = (gray.shape[1], gray.shape[0])
            found, corners = cv2.findChessboardCorners(gray, (cols, rows), flags)
            display = frame.copy()
            if found:
                cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
                cv2.drawChessboardCorners(display, (cols, rows), corners, found)
                msg = "Chessboard detected - press SPACE to save view"
            else:
                msg = "Show full chessboard; move/tilt it to different positions"
            cv2.putText(display, "%s | saved: %d" % (msg, len(image_points)), (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            cv2.imshow("Camera intrinsics calibration", display)
            key = cv2.waitKey(1) & 0xFF
            if key == 32 and found:
                object_points.append(object_template.copy())
                image_points.append(corners.copy())
                print("Сохранён ракурс %d" % len(image_points))
                time.sleep(0.15)
            elif key in (ord("q"), ord("Q")):
                break
    finally:
        source.close()
        cv2.destroyAllWindows()
    if len(image_points) < 8:
        raise RuntimeError("Сохранено только %d ракурсов. Нужно минимум 8; снимите 15-20." % len(image_points))
    rms, camera_matrix, dist_coeffs, _, _ = cv2.calibrateCamera(
        object_points, image_points, image_size, None, None)
    out_path = args.output or default_intrinsics_path(cfg)
    data = {
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
        "camera_matrix": camera_matrix.tolist(),
        "dist_coeffs": dist_coeffs.reshape(-1).tolist(),
        "rms_reprojection_error_px": float(rms),
        "board_inner_corners": [int(cols), int(rows)],
        "square_size_cm": float(args.square_cm),
        "views": len(image_points),
    }
    atomic_json(out_path, data)
    print("\nКалибровка объектива сохранена: %s" % out_path)
    print("RMS reprojection error: %.4f px" % rms)
    print("Чем меньше RMS, тем лучше; важнее также равномерно снимать шахматку по всему кадру.")


def load_optional_intrinsics(cfg, width, height):
    path = default_intrinsics_path(cfg)
    if not os.path.isfile(path):
        return None, None
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return scaled_camera_matrix(data, width, height)


def calibrate_floor(args, cfg):
    """Сопоставляет щелчки по наземным маркерам с известными координатами в сантиметрах."""
    coords = cfg["floor_calibration"].get("points_cm", [])
    if len(coords) < 4:
        raise RuntimeError(
            "В floor_calibration.points_cm нужно задать не менее 4 координат [X,Y] в см. "
            "Рекомендуется 8-12 точек по всей рабочей зоне."
        )
    for p in coords:
        if len(p) != 2:
            raise RuntimeError("Каждая точка points_cm должна иметь формат [X_cm, Y_cm]")
    source = CameraSource(cfg)
    frozen = None
    clicked = []
    window = "Floor calibration - click markers in listed order"

    def on_mouse(event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN and frozen is not None and len(clicked) < len(coords):
            clicked.append((float(x), float(y)))

    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(window, on_mouse)
    print("Координаты маркеров из YAML (порядок важен):")
    for i, p in enumerate(coords, 1):
        print("  %d: X=%g см, Y=%g см" % (i, p[0], p[1]))
    print("Наведите камеру на эти маркеры вместе. C — заморозить кадр; после этого щёлкайте центры маркеров в указанном порядке.")
    print("Backspace — отменить последний щелчок; R — снять другой кадр; S — рассчитать и сохранить; Q — выйти.")
    try:
        while True:
            if frozen is None:
                frame = source.read()
                if frame is None:
                    continue
                display = frame.copy()
                cv2.putText(display, "Press C to freeze a frame containing every floor marker", (10, 25),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            else:
                display = frozen.copy()
                for i, (u, v) in enumerate(clicked):
                    cv2.circle(display, (int(u), int(v)), 7, (0, 255, 255), 2)
                    cv2.putText(display, "%d (%.1f, %.1f)" % (i + 1, coords[i][0], coords[i][1]),
                                (int(u) + 8, int(v) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
                if len(clicked) < len(coords):
                    next_idx = len(clicked)
                    prompt = "Click marker %d/%d at X=%g Y=%g cm" % (
                        next_idx + 1, len(coords), coords[next_idx][0], coords[next_idx][1])
                else:
                    prompt = "All points selected: press S to calculate homography"
                cv2.putText(display, prompt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            cv2.imshow(window, display)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), ord("Q")):
                break
            if frozen is None and key in (ord("c"), ord("C")):
                frozen = frame.copy()
                clicked.clear()
                K, dist = load_optional_intrinsics(cfg, frozen.shape[1], frozen.shape[0])
                if K is not None:
                    frozen = cv2.undistort(frozen, K, dist)
                    print("Для щелчков применена коррекция дисторсии по camera_intrinsics.json.")
                else:
                    print("Внутренняя калибровка не найдена: гомография будет построена по исходному изображению. Лучше сначала выполнить режим intrinsics.")
            elif frozen is not None and key in (8, 127):
                if clicked:
                    clicked.pop()
            elif frozen is not None and key in (ord("r"), ord("R")):
                frozen = None
                clicked.clear()
            elif frozen is not None and key in (ord("s"), ord("S")):
                if len(clicked) != len(coords):
                    print("Выбрано %d из %d точек." % (len(clicked), len(coords)))
                    continue
                src_pts = np.asarray(clicked, np.float32).reshape(-1, 1, 2)
                dst_pts = np.asarray(coords, np.float32).reshape(-1, 1, 2)
                H, inlier_mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 1.5)
                if H is None:
                    print("Не удалось рассчитать гомографию. Проверьте координаты и точки.")
                    continue
                projected = cv2.perspectiveTransform(src_pts, H).reshape(-1, 2)
                truth = dst_pts.reshape(-1, 2)
                errors = np.linalg.norm(projected - truth, axis=1)
                inliers = int(inlier_mask.sum()) if inlier_mask is not None else len(coords)
                rms = float(np.sqrt(np.mean(errors ** 2)))
                if inliers < 4:
                    print("Недостаточно inliers (%d). Переснимите калибровку." % inliers)
                    continue
                out_path = args.output or default_floor_path(cfg)
                data = {
                    "image_width": int(frozen.shape[1]),
                    "image_height": int(frozen.shape[0]),
                    "homography_image_to_floor": H.tolist(),
                    "undistorted": bool(K is not None),
                    "reprojection_rms_cm": rms,
                    "max_reprojection_error_cm": float(np.max(errors)),
                    "inliers": inliers,
                    "points_count": len(coords),
                    "image_points_px": [[float(a), float(b)] for a, b in clicked],
                    "floor_points_cm": [[float(a), float(b)] for a, b in coords],
                }
                atomic_json(out_path, data)
                print("\nГомография сохранена: %s" % out_path)
                print("RMS ошибка: %.3f см; максимальная ошибка: %.3f см; inliers: %d/%d" % (
                    rms, np.max(errors), inliers, len(coords)))
                print("Для робота желательно получить RMS около 0.5-1.0 см или меньше. При большей ошибке перепроверьте точки и измерения.")
                break
    finally:
        source.close()
        cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="Калибровка объектива и плоскости пола")
    parser.add_argument("mode", choices=("intrinsics", "floor"), help="intrinsics=шахматка; floor=точки на полу")
    parser.add_argument("--config", default=os.path.join(HERE, "detector_config_laptop.yaml"))
    parser.add_argument("--output", help="Путь выходного JSON; по умолчанию берётся из YAML")
    parser.add_argument("--board-cols", type=int, default=9, help="Число внутренних углов по ширине шахматки")
    parser.add_argument("--board-rows", type=int, default=6, help="Число внутренних углов по высоте")
    parser.add_argument("--square-cm", type=float, default=2.0, help="Реальный размер одной клетки, см")
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        if args.mode == "intrinsics":
            calibrate_intrinsics(args, cfg)
        else:
            calibrate_floor(args, cfg)
    except (RuntimeError, KeyError, ValueError, OSError) as exc:
        sys.exit("Ошибка: %s" % exc)


if __name__ == "__main__":
    main()
