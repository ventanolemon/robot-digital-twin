#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Детектор цветных объектов с измерением координат по плоскости пола.

Основной принцип:
1) Цветовая маска выделяет объект.
2) Из контура оценивается нижняя кромка (контактная точка с полом).
3) Гомография переводит пиксель этой точки в координаты пола, см.
4) Координаты переводятся в систему манипулятора и стабилизируются во времени.

Габариты/форма объекта в расчёте расстояния не используются.
"""
import argparse
import json
import os
import sys
import time
from collections import deque

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.join(HERE, "detector_config_laptop.yaml")

DRAW_COLORS = {
    "RED": (0, 0, 255),
    "BLUE": (255, 80, 0),
    "PINK": (203, 192, 255),
    "GREEN": (0, 220, 0),
}


def load_config(path):
    """Загружает YAML и проверяет наличие обязательных разделов."""
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    required = ("camera", "calibration", "floor_calibration", "detection", "stabilization", "robot_frame")
    for key in required:
        if key not in cfg:
            raise RuntimeError("В конфигурации отсутствует раздел '%s'" % key)
    return cfg


def read_json(path, description):
    if not os.path.isfile(path):
        raise RuntimeError("Не найден файл %s: %s" % (description, path))
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def scaled_camera_matrix(data, width, height):
    """Масштабирует матрицу камеры, если соотношение сторон не изменилось."""
    old_w, old_h = int(data["image_width"]), int(data["image_height"])
    if width != old_w or height != old_h:
        if abs((width / height) - (old_w / old_h)) > 1e-4:
            raise RuntimeError(
                "Разрешение кадра %dx%d не совпадает с калибровкой %dx%d по соотношению сторон. "
                "Установите разрешение из YAML или откалибруйте камеру заново." % (width, height, old_w, old_h)
            )
    sx, sy = width / old_w, height / old_h
    K = np.array(data["camera_matrix"], dtype=np.float64)
    K[0, 0] *= sx
    K[0, 2] *= sx
    K[1, 1] *= sy
    K[1, 2] *= sy
    dist = np.array(data["dist_coeffs"], dtype=np.float64).reshape(-1, 1)
    return K, dist


def load_calibration(cfg, width, height):
    """Читает калибровку объектива и гомографию плоскости пола."""
    intr_path = os.path.join(HERE, cfg["calibration"]["intrinsics_file"])
    floor_path = os.path.join(HERE, cfg["calibration"]["floor_file"])
    floor = read_json(floor_path, "калибровка пола")
    if (int(floor["image_width"]) != width or int(floor["image_height"]) != height):
        raise RuntimeError(
            "Гомография построена для %dx%d, а камера выдаёт %dx%d. "
            "Калибровка пола привязана к разрешению — откалибруйте это разрешение отдельно."
            % (floor["image_width"], floor["image_height"], width, height)
        )
    H = np.array(floor["homography_image_to_floor"], dtype=np.float64)
    if H.shape != (3, 3) or not np.isfinite(H).all() or np.linalg.matrix_rank(H) != 3:
        raise ValueError("Некорректная матрица гомографии пола")
    K = dist = None
    if floor.get("undistorted", False):
        intr = read_json(intr_path, "внутренние параметры камеры")
        K, dist = scaled_camera_matrix(intr, width, height)
    return H, K, dist, floor


# ---------------------------------------------------------------------------
# Источники видеокадров: USB/webcam на ноутбуке или Picamera2 на Raspberry Pi
# ---------------------------------------------------------------------------
class CameraSource:
    def __init__(self, cfg):
        ccfg = cfg["camera"]
        backend = str(ccfg.get("backend", "auto")).lower()
        self.cam = None
        self.kind = None
        if backend == "http":
            url = str(ccfg.get("url", "")).strip()
            if not url:
                raise RuntimeError("backend=http: укажите camera.url в YAML")
            self.cam = url
            self.kind = "http"
        if backend in ("auto", "picamera2"):
            try:
                from picamera2 import Picamera2
                self.cam = Picamera2()
                size = (int(ccfg["width"]), int(ccfg["height"]))
                video_cfg = {"main": {"size": size, "format": "RGB888"}}
                if ccfg.get("full_fov_sensor_mode", True):
                    video_cfg["sensor"] = {"output_size": (1640, 1232), "bit_depth": 10}
                controls = dict(ccfg.get("controls") or {})
                if ccfg.get("fps"):
                    controls.setdefault("FrameRate", float(ccfg["fps"]))
                if controls:
                    video_cfg["controls"] = controls
                self.cam.configure(self.cam.create_video_configuration(**video_cfg))
                self.cam.start()
                time.sleep(float(ccfg.get("warmup_s", 1.5)))
                self.kind = "picamera2"
            except Exception:
                if self.cam is not None:
                    try:
                        self.cam.close()
                    except Exception:
                        pass
                self.cam = None
                if backend == "picamera2":
                    raise
        if self.cam is None and self.kind is None:
            if backend == "picamera2":
                raise RuntimeError("Не удалось запустить Picamera2")
            self.cam = cv2.VideoCapture(int(ccfg.get("opencv_index", 0)))
            if not self.cam.isOpened():
                raise RuntimeError("Не удалось открыть камеру OpenCV, индекс %s" % ccfg.get("opencv_index", 0))
            self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, int(ccfg["width"]))
            self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, int(ccfg["height"]))
            if ccfg.get("fps"):
                self.cam.set(cv2.CAP_PROP_FPS, float(ccfg["fps"]))
            for _ in range(8):
                self.cam.read()
            self.kind = "opencv"
        self.rotate = bool(ccfg.get("rotate_180", False))
        self.flip_h = bool(ccfg.get("flip_horizontal", False))
        self.flip_v = bool(ccfg.get("flip_vertical", False))

    def read_raw(self):
        if self.kind == "http":
            frame = None
            try:
                import urllib.request
                data = urllib.request.urlopen(self.cam, timeout=5).read()
                frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            except Exception:
                frame = None
            if frame is None:
                return None
        elif self.kind == "picamera2":
            frame = self.cam.capture_array("main")
            if frame.ndim == 3 and frame.shape[2] == 4:
                frame = frame[:, :, :3]
        else:
            ok, frame = self.cam.read()
            if not ok:
                return None
        return frame

    def orient(self, frame):
        if self.rotate:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        if self.flip_h:
            frame = cv2.flip(frame, 1)
        if self.flip_v:
            frame = cv2.flip(frame, 0)
        return np.ascontiguousarray(frame)

    def read(self):
        frame = self.read_raw()
        return self.orient(frame) if frame is not None else None

    def close(self):
        if self.kind == "http":
            self.cam = None
        elif self.kind == "picamera2":
            try:
                self.cam.stop()
                self.cam.close()
            except Exception:
                pass
        elif self.cam is not None:
            self.cam.release()


class StillImageSource:
    def __init__(self, path):
        # imdecode через fromfile корректно читает пути с кириллицей на Windows.
        self.frame = cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)
        if self.frame is None:
            raise RuntimeError("Не удалось прочитать изображение: " + path)

    def read(self):
        return self.frame.copy()

    def close(self):
        pass


def load_color_settings(path):
    data = read_json(path, "цветовые настройки")
    ranges = data.get("color_ranges", {})
    if not ranges:
        raise RuntimeError("В color_settings.json отсутствует color_ranges")
    return ranges


def make_mask(frame, color_ranges, dc):
    return mask_from_hsv(prepare_hsv(frame, dc), color_ranges, dc)


def prepare_hsv(frame, dc):
    work = frame
    blur = int(dc.get("blur_ksize", 5))
    if blur >= 3:
        blur = blur | 1
        work = cv2.GaussianBlur(work, (blur, blur), 0)
    return cv2.cvtColor(work, cv2.COLOR_BGR2HSV)


def mask_from_hsv(hsv, color_ranges, dc):
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for lower, upper in color_ranges:
        lo = np.asarray(lower, dtype=np.uint8)
        hi = np.asarray(upper, dtype=np.uint8)
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, lo, hi))

    # Ограничение области поиска необязательно. Значения ROI заданы в долях кадра.
    roi = dc.get("roi")
    if roi:
        x0, y0, x1, y1 = roi
        roi_mask = np.zeros_like(mask)
        height, width = mask.shape
        xa, ya = int(x0 * width), int(y0 * height)
        xb, yb = int(x1 * width), int(y1 * height)
        roi_mask[max(0, ya):min(height, yb), max(0, xa):min(width, xb)] = 255
        mask = cv2.bitwise_and(mask, roi_mask)

    open_size = int(dc.get("morph_open", 3))
    close_size = int(dc.get("morph_close", 5))
    if open_size > 0:
        open_size |= 1
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_size, open_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k, iterations=int(dc.get("open_iterations", 1)))
    if close_size > 0:
        close_size |= 1
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_size, close_size))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k, iterations=int(dc.get("close_iterations", 1)))
    return mask


def find_target(mask, dc, calibration_hull=None):
    """Находит крупнейшее подходящее цветовое пятно; возвращает контур и нижнюю кромку."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    min_area = float(dc.get("min_area_px", 60))
    max_area = float(dc.get("max_area_px", 0) or 0)
    min_fill = float(dc.get("min_fill_ratio", 0.0))
    reject_border = bool(dc.get("reject_border_touch", False))
    h_img, w_img = mask.shape[:2]
    valid = []
    rejected = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        if area < min_area or (max_area > 0 and area > max_area):
            continue
        x, y, w, h = cv2.boundingRect(contour)
        fill = area / max(1.0, float(w * h))
        if fill < min_fill:
            rejected.append("низкое заполнение bbox")
            continue
        if reject_border and (x <= 0 or y <= 0 or x + w >= w_img - 1 or y + h >= h_img - 1):
            rejected.append("пятно касается края кадра")
            continue
        if calibration_hull is not None:
            contact = estimate_contact_pixel(contour, dc)
            if contact is None or not point_in_calibrated_region(contact, calibration_hull):
                rejected.append("пятно за границей замеренной области")
                continue
        valid.append((area, contour, (x, y, w, h)))
    if not valid:
        note = rejected[0] if rejected else "цветовое пятно не найдено"
        return None, note
    valid.sort(key=lambda item: item[0], reverse=True)
    area, contour, bbox = valid[0]
    return {"contour": contour, "bbox": bbox, "area": area, "candidate_count": len(valid)}, ""


def ring_axis(mask, hole):
    """Sample the middle of the first material band around a visible hole.

    Uses image coordinates only. Return None for a non-star-shaped hole or
    missing sectors so the caller can fall back to tracing a partial tube.
    """
    moments = cv2.moments(hole)
    if not moments['m00']:
        return None
    center = np.array([moments['m10'], moments['m01']]) / moments['m00']
    if cv2.pointPolygonTest(hole, tuple(center), False) <= 0:
        return None
    angles = np.arange(120) * (2 * np.pi / 120)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    radii = np.arange(0, np.hypot(*mask.shape), max(1, mask.shape[1] // 640))
    coords = np.float32(center + rays[:, None, :] * radii[:, None])
    bands = cv2.remap(mask, coords, None, cv2.INTER_NEAREST)
    # Small highlights and the corrugations can punch pinholes in the colour.
    bands = cv2.morphologyEx(bands, cv2.MORPH_CLOSE, np.ones((1, 5), np.uint8))
    first = (bands > 0).argmax(axis=1)
    end = ((bands == 0) & (np.arange(len(radii)) > first[:, None])).argmax(axis=1)
    if np.any(first == 0) or np.any(end <= first + 1):
        return None
    mid = center + rays * ((radii[first] + radii[end - 1]) / 2)[:, None]
    # Smooth periodically, including the seam between the last and first ray.
    return sum(np.roll(mid, i, axis=0) for i in range(-3, 4)) / 7


def estimate_contact_pixel(contour, dc):
    """Ищет нижнюю контактную кромку контура, а не нижний угол прямоугольника.

    Берём точки контура в узкой полосе около максимального v (низ изображения).
    Медиана подавляет одиночные выбросы контура и не зависит от формы bbox.
    Для сильно наклонённых/ориентированных трубочек ширину полосы можно увеличить.
    """
    pts = contour.reshape(-1, 2).astype(np.float32)
    if len(pts) == 0:
        return None
    max_v = float(np.max(pts[:, 1]))
    _, _, _, bbox_h = cv2.boundingRect(contour)
    band_px = max(float(dc.get("contact_band_min_px", 2)),
                  float(dc.get("contact_band_ratio", 0.04)) * bbox_h)
    bottom = pts[pts[:, 1] >= max_v - band_px]
    if len(bottom) < 2:
        bottom = pts[pts[:, 1] >= max_v - max(2.0, band_px * 2.0)]
    # The median can be in the gap between two ends of a bent tube.
    center = np.median(bottom, axis=0)
    return bottom[np.argmin(np.sum((bottom - center)**2, axis=1))].tolist()


def point_in_calibrated_region(pixel, hull):
    """Запрещает экстраполяцию гомографии за выпуклую область калибровочных точек."""
    if hull is None:
        return True
    return cv2.pointPolygonTest(hull, (float(pixel[0]), float(pixel[1])), False) >= 0


def image_to_floor(pixel, H):
    p = np.array([[[float(pixel[0]), float(pixel[1])]]], dtype=np.float64)
    out = cv2.perspectiveTransform(p, H)
    x, y = out[0, 0]
    if not np.isfinite(x) or not np.isfinite(y):
        return None
    return float(x), float(y)


def to_robot_frame(x_floor, y_floor, rcfg):
    """Поворот осей пола и перенос начала координат к оси манипулятора."""
    import math
    angle = math.radians(float(rcfg.get("yaw_deg", 0.0)))
    c, s = math.cos(angle), math.sin(angle)
    x_rot = c * x_floor - s * y_floor
    y_rot = s * x_floor + c * y_floor
    return (x_rot + float(rcfg.get("offset_x_cm", 0.0)),
            y_rot + float(rcfg.get("offset_y_cm", 0.0)))


class CoordinateStabilizer:
    """Медиана + EMA с ограничением неправдоподобного скачка между кадрами."""
    def __init__(self, cfg):
        self.window = deque(maxlen=max(1, int(cfg.get("median_window", 5))))
        self.alpha = float(cfg.get("ema_alpha", 0.45))
        self.max_speed = float(cfg.get("max_jump_cm_per_s", 350.0))
        self.margin = float(cfg.get("jump_margin_cm", 4.0))
        self.max_rejects = int(cfg.get("max_consecutive_rejects", 2))
        self.reset_after = int(cfg.get("reset_after_lost_frames", 5))
        self.ema = None
        self.last_raw = None
        self.last_time = None
        self.rejects = 0
        self.misses = 0

    def update(self, point, now):
        self.misses = 0
        accepted = True
        if self.last_raw is not None and self.last_time is not None:
            dt = max(1.0 / 120.0, now - self.last_time)
            jump = float(np.linalg.norm(np.asarray(point) - np.asarray(self.last_raw)))
            limit = self.max_speed * dt + self.margin
            if jump > limit:
                self.rejects += 1
                accepted = False
                if self.rejects <= self.max_rejects:
                    return {
                        "x_cm": float(self.ema[0]), "y_cm": float(self.ema[1]),
                        "accepted": False, "stable": False, "sample_count": len(self.window)
                    }
                # Если новый уровень координат держится несколько кадров,
                # не зависаем навсегда на устаревшем значении: начинаем фильтр заново.
                self.window.clear()
                self.ema = None
                self.rejects = 0
        if accepted:
            self.rejects = 0
        self.last_raw = (float(point[0]), float(point[1]))
        self.last_time = now
        self.window.append(np.asarray(point, dtype=np.float64))
        med = np.median(np.stack(list(self.window)), axis=0)
        if self.ema is None:
            self.ema = med
        else:
            self.ema = self.alpha * med + (1.0 - self.alpha) * self.ema
        return {
            "x_cm": float(self.ema[0]), "y_cm": float(self.ema[1]),
            "accepted": True, "stable": len(self.window) >= min(3, self.window.maxlen),
            "sample_count": len(self.window)
        }

    def miss(self):
        self.misses += 1
        if self.misses >= self.reset_after:
            self.window.clear()
            self.ema = None
            self.last_raw = None
            self.last_time = None
            self.rejects = 0


def build_result(target, frame_shape, H, calibration_hull, dc, rcfg, stabilizer, now):
    contact_px = estimate_contact_pixel(target["contour"], dc)
    if contact_px is None or not point_in_calibrated_region(contact_px, calibration_hull):
        return None
    floor_xy = image_to_floor(contact_px, H)
    if floor_xy is None:
        return None
    robot_xy = to_robot_frame(floor_xy[0], floor_xy[1], rcfg)
    filtered = stabilizer.update(robot_xy, now)
    x, y = filtered["x_cm"], filtered["y_cm"]
    return {
        "found": True,
        "x_cm": round(x, 2),                         # вправо от оси манипулятора
        "y_cm": round(y, 2),                         # вперёд от оси манипулятора
        "lateral_cm": round(x, 2),
        "forward_cm": round(y, 2),
        "range_cm": round(float(np.hypot(x, y)), 2),
        "bearing_deg": round(float(np.degrees(np.arctan2(x, y))), 2),
        "raw_x_cm": round(robot_xy[0], 2),
        "raw_y_cm": round(robot_xy[1], 2),
        "contact_px": [round(contact_px[0], 1), round(contact_px[1], 1)],
        "bbox_px": [int(v) for v in target["bbox"]],
        "area_px": round(float(target["area"]), 1),
        "candidate_count": int(target["candidate_count"]),
        "filter_accepted": bool(filtered["accepted"]),
        "stable": bool(filtered["stable"]),
        "filter_samples": int(filtered["sample_count"]),
    }


def draw_overlay(frame, items, dc):
    """Рисует полупрозрачное пятно, контур и контактную точку; bbox не является целью."""
    base = frame.copy()
    overlay = frame.copy()
    for name, mask, target, result, note in items:
        if target is None:
            continue
        color = DRAW_COLORS.get(name, (255, 255, 255))
        if mask is not None:
            selection = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(selection, [target["contour"]], -1, 255, cv2.FILLED)
            overlay[cv2.bitwise_and(selection, mask) != 0] = color
    # Прозрачная заливка маски показывает реальную форму сегментации, а не только прямоугольник.
    base = cv2.addWeighted(overlay, 0.22, base, 0.78, 0)
    for name, mask, target, result, note in items:
        if target is None:
            continue
        color = DRAW_COLORS.get(name, (255, 255, 255))
        cv2.drawContours(base, [target["contour"]], -1, color, 2, cv2.LINE_AA)
        if "axis" in target:
            cv2.polylines(base, [target["axis"]], target.get("closed", False),
                          (255, 255, 255), 2, cv2.LINE_AA)
        if result:
            u, v = [int(round(z)) for z in result["contact_px"]]
            cv2.circle(base, (u, v), 13, (20, 30, 35), 4, cv2.LINE_AA)
            cv2.drawMarker(base, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 34, 3)
            label = "%s X:%+.1f Y:%+.1f cm" % (name, result["x_cm"], result["y_cm"])
        else:
            label = name + " (point outside calibrated area)"
        x, y, _, _ = target["bbox"]
        pos = (max(5, min(x, base.shape[1]-360)), max(28, y - 9))
        for ink, weight in [((20, 30, 35), 5), ((255, 255, 255), 2)]:
            cv2.putText(base, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .7, ink, weight, cv2.LINE_AA)
    return base


def process(cfg, args):
    color_ranges = load_color_settings(args.colors)
    source = StillImageSource(args.image) if args.image else CameraSource(cfg)
    stabilizers = {name: CoordinateStabilizer(cfg["stabilization"]) for name in color_ranges}
    H = K = dist = floor_meta = None
    frame_id = 0
    try:
        while True:
            frame = source.read()
            if frame is None:
                time.sleep(0.02)
                continue
            frame_id += 1
            h, w = frame.shape[:2]
            if H is None:
                H, K, dist, floor_meta = load_calibration(cfg, w, h)
                calibration_points = floor_meta.get("image_points_px", [])
                calibration_hull = None
                if len(calibration_points) >= 3:
                    calibration_hull = cv2.convexHull(np.asarray(calibration_points, dtype=np.float32).reshape(-1, 1, 2))
                print("[calibration] floor RMS=%.3f cm; resolution=%dx%d; undistorted=%s" % (
                    float(floor_meta.get("reprojection_rms_cm", -1)), w, h,
                    bool(floor_meta.get("undistorted", False))), file=sys.stderr)
            if floor_meta.get("undistorted", False):
                frame = cv2.undistort(frame, K, dist)

            now = time.monotonic()
            items, json_result = [], {}
            hsv = prepare_hsv(frame, cfg["detection"])
            for name, ranges in color_ranges.items():
                mask = mask_from_hsv(hsv, ranges, cfg["detection"])
                target, note = find_target(mask, cfg["detection"], calibration_hull)
                result = None
                if target is not None:
                    result = build_result(target, frame.shape, H, calibration_hull, cfg["detection"],
                                          cfg["robot_frame"], stabilizers[name], now)
                if result is None:
                    stabilizers[name].miss()
                    json_result[name] = {"found": False, "note": note or "контактная точка вне области, покрытой калибровкой"}
                else:
                    json_result[name] = result
                items.append((name, mask, target, result, note))

            if args.json:
                print(json.dumps({"frame": frame_id, "timestamp": time.time(), "targets": json_result},
                                 ensure_ascii=False), flush=True)
            else:
                for name, data in json_result.items():
                    if not data.get("found"):
                        print("[%s] НЕ НАЙДЕН: %s" % (name, data.get("note", "")), flush=True)
                    else:
                        flag = "стаб." if data["stable"] else "фильтр"
                        if not data["filter_accepted"]:
                            flag = "скачок отброшен"
                        print("[%s] X=%+6.1f см  Y=%6.1f см  до точки=%5.1f см  угол=%+5.1f°  [%s]" % (
                            name, data["x_cm"], data["y_cm"], data["range_cm"], data["bearing_deg"], flag),
                            flush=True)

            if args.show or args.save_debug:
                vis = draw_overlay(frame, items, cfg["detection"])
                if args.show:
                    cv2.imshow("Floor coordinates - Q to quit", vis)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), ord("Q")):
                        break
                if args.save_debug:
                    ext = os.path.splitext(args.save_debug)[1] or ".jpg"
                    ok, encoded = cv2.imencode(ext, vis)
                    if ok:
                        encoded.tofile(args.save_debug)
            if args.once or args.image:
                break
    except KeyboardInterrupt:
        pass
    finally:
        source.close()
        if args.show:
            cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="Цветовой детектор и координаты по гомографии пола")
    parser.add_argument("--config", default=DEFAULT_CONFIG, help="YAML профиля камеры")
    parser.add_argument("--colors", default=os.path.join(HERE, "color_settings.json"))
    parser.add_argument("--image", help="Обработать одно фото вместо камеры")
    parser.add_argument("--show", action="store_true", help="Показать маску/контуры/контактные точки")
    parser.add_argument("--json", action="store_true", help="Печатать JSON-строки для программы робота")
    parser.add_argument("--once", action="store_true", help="Обработать только один кадр")
    parser.add_argument("--save-debug", help="Сохранить отладочное изображение")
    args = parser.parse_args()
    try:
        cfg = load_config(args.config)
        process(cfg, args)
    except (RuntimeError, KeyError, ValueError, OSError) as exc:
        sys.exit("Ошибка: %s" % exc)


if __name__ == "__main__":
    main()
