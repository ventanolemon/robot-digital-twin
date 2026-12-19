#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
object_detector_ver_13.py — поиск предмета по цвету и расстояние до него ПО ПРОПОРЦИЯМ (одна камера, без стерео).

Комплекс 13_2: перенесено из версии Егора (perception/cube_detector/cube_detector.py), расчёты не менялись.
Все настройки текущей сборки — в ОДНОМ файле calib/data/detector_config.yaml: камера, высота и наклон Pi Camera,
размеры и цвет предмета, метод оценки. Код менять не нужно: чтобы перенастроить на другой предмет или свет,
достаточно отдать нейросети снимок (--snap) и этот файл (--prompt печатает готовый запрос).

Доработки 13_2:
  • конфиг лежит в calib/data/ рядом с остальными калибровками; если его ещё нет — читается пример
    detector_config_example.yaml, а --calibrate --write сам создаёт detector_config.yaml из примера;
  • --prompt — готовый текст запроса нейросети вместе с текущим конфигом;
  • кэш геометрии учитывает конфиг (раньше при смене конфига в одной программе оставалась старая геометрия);
  • в авто-режиме кадры берутся из общей Pi Camera (vision/near_camera_ver_13.py) — этим занимается
    vision_object_ver_13.py; сам этот файл камеру открывает только при запуске из командной строки.

Режимы (камера — Pi Camera через picamera2, если её нет — OpenCV):
  python3 object_detector_ver_13.py                         живая детекция, печать в консоль
  python3 object_detector_ver_13.py --json                  то же, JSON-строки
  python3 object_detector_ver_13.py --snap photo.jpg        снимок (для нейросети / настройки цвета)
  python3 object_detector_ver_13.py --image photo.jpg --save-debug debug.jpg     прогон по готовому фото
  python3 object_detector_ver_13.py --image photo.jpg --sample-box 600,400,640,440   HSV по области
  python3 object_detector_ver_13.py --calibrate 20 --write  фокус и наклон камеры (предмет ровно перед камерой,
                                                            20 см от точки пола под объективом до передней грани)
  python3 object_detector_ver_13.py --prompt                запрос для нейросети + текущий конфиг

Результат (см, относительно КАМЕРЫ, по полу):
  distance_cm         — до ПЕРЕДНЕЙ грани предмета
  center_distance_cm  — до центра предмета (передняя грань + depth/2)
  lateral_cm          — вбок от оси камеры (+ вправо)
  bearing_deg         — азимут на центр (+ вправо)
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
_ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(_ROOT, 'common')) and _os.path.dirname(_ROOT) != _ROOT:
    _ROOT = _os.path.dirname(_ROOT)
for _d in ('common', 'vision'):
    _p = _os.path.join(_ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
# --- конец вставки ---

import argparse
import itertools
import json
import math
import os
import re
import sys
import time
from collections import deque

import shutil

import cv2
import numpy as np
import yaml

from frames_ver_13 import CALIB_DATA, DETECTOR_CFG, DETECTOR_CFG_EXAMPLE, detector_cfg_path

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = detector_cfg_path(CALIB_DATA)       # calib/data/detector_config.yaml (или пример)


# =====================================================================
#  Конфиг
# =====================================================================
def load_config(path):
    if not os.path.exists(path):
        sys.exit("Не найден конфиг: %s" % path)
    with open(path, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    for section in ("camera", "intrinsics", "mount", "object", "detection", "estimation"):
        if section not in cfg:
            sys.exit("В конфиге нет секции '%s'" % section)
    if not cfg["detection"].get("color_ranges"):
        sys.exit("В конфиге detection.color_ranges пуст")
    return cfg


def update_yaml_values(path, updates):
    """Заменяет значения ключей в YAML, сохраняя комментарии и форматирование."""
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    for key, val in updates.items():
        pat = re.compile(r"^(\s*%s:\s*)([^#\n]*?)(\s*(?:#.*)?)$" % re.escape(key), re.M)
        if not pat.search(text):
            raise RuntimeError("Ключ '%s' не найден в %s" % (key, path))
        s = ("%d" % val) if isinstance(val, int) else ("%.2f" % val)
        text = pat.sub(lambda m: m.group(1) + s + m.group(3), text, count=1)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


# =====================================================================
#  Чтение/запись изображений (пути с кириллицей: cv2.imread/imwrite на
#  Windows их не открывают, поэтому идём через np.fromfile/imdecode)
# =====================================================================
def imread_unicode(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def imwrite_unicode(path, img):
    ext = os.path.splitext(path)[1] or ".jpg"
    ok, buf = cv2.imencode(ext, img)
    if not ok:
        return False
    buf.tofile(path)
    return True


# =====================================================================
#  Источники кадров
# =====================================================================
class ImageSource:
    def __init__(self, path):
        self.img = imread_unicode(path)
        if self.img is None:
            raise RuntimeError("Не удалось прочитать изображение: %s" % path)

    def read(self):
        return self.img.copy()

    def close(self):
        pass


class PiCamera2Source:
    def __init__(self, ccfg):
        from picamera2 import Picamera2  # может отсутствовать -> fallback на OpenCV
        self.cam = Picamera2()
        size = (int(ccfg["width"]), int(ccfg["height"]))
        kwargs = {"main": {"size": size, "format": "RGB888"}}  # RGB888 в picamera2 = BGR-порядок для numpy
        if ccfg.get("full_fov_sensor_mode", True):
            kwargs["sensor"] = {"output_size": (1640, 1232), "bit_depth": 10}
        controls = dict(ccfg.get("controls") or {})
        if ccfg.get("fps"):
            controls.setdefault("FrameRate", float(ccfg["fps"]))
        if controls:
            kwargs["controls"] = controls
        self.cam.configure(self.cam.create_video_configuration(**kwargs))
        self.cam.start()
        time.sleep(float(ccfg.get("warmup_s", 1.5)))

    def read(self):
        frame = self.cam.capture_array("main")
        if frame.ndim == 3 and frame.shape[2] == 4:
            frame = frame[:, :, :3]
        return np.ascontiguousarray(frame)

    def close(self):
        try:
            self.cam.stop()
            self.cam.close()
        except Exception:
            pass


class OpenCVSource:
    def __init__(self, ccfg):
        self.cap = cv2.VideoCapture(int(ccfg.get("opencv_index", 0)))
        if not self.cap.isOpened():
            raise RuntimeError("cv2.VideoCapture не открылся (индекс %s)" % ccfg.get("opencv_index", 0))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(ccfg["width"]))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(ccfg["height"]))
        if ccfg.get("fps"):
            self.cap.set(cv2.CAP_PROP_FPS, float(ccfg["fps"]))
        for _ in range(10):  # прогрев
            self.cap.read()

    def read(self):
        ok, frame = self.cap.read()
        return frame if ok else None

    def close(self):
        self.cap.release()


class TransformedSource:
    """Применяет поворот/отражение из конфига к кадрам камеры."""

    def __init__(self, src, ccfg):
        self.src = src
        self.rot = bool(ccfg.get("rotate_180", False))
        self.fh = bool(ccfg.get("flip_horizontal", False))
        self.fv = bool(ccfg.get("flip_vertical", False))

    def read(self):
        f = self.src.read()
        if f is None:
            return None
        if self.rot:
            f = cv2.rotate(f, cv2.ROTATE_180)
        if self.fh:
            f = cv2.flip(f, 1)
        if self.fv:
            f = cv2.flip(f, 0)
        return f

    def close(self):
        self.src.close()


def open_source(cfg, image_path=None):
    if image_path:
        return ImageSource(image_path)
    ccfg = cfg["camera"]
    backend = ccfg.get("backend", "auto")
    src = None
    if backend in ("auto", "picamera2"):
        try:
            src = PiCamera2Source(ccfg)
            print("[camera] picamera2 %dx%d" % (ccfg["width"], ccfg["height"]), file=sys.stderr)
        except Exception as e:
            if backend == "picamera2":
                raise
            print("[camera] picamera2 недоступна (%s), пробую OpenCV" % e, file=sys.stderr)
    if src is None:
        src = OpenCVSource(ccfg)
        print("[camera] OpenCV VideoCapture", file=sys.stderr)
    return TransformedSource(src, ccfg)


# =====================================================================
#  Геометрия: модель камеры и предмета (параллелепипед)
# =====================================================================
class Geometry:
    """
    Мировая система (начало — оптический центр камеры):
        X — вправо, Yup — вверх, D — вперёд по горизонтали.
    Камера наклонена вниз на pitch. Стол находится на Yup = -H.
    Предмет стоит на столе, передней гранью на расстоянии D_front, повёрнут к камере "лицом".
    """

    def __init__(self, fx, fy, cx, cy, cam_h, pitch_deg, ow, od, oh, dmin=4.0, dmax=100.0):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.H = cam_h
        self.pitch_deg = pitch_deg
        self.th = math.radians(pitch_deg)
        self.s, self.c = math.sin(self.th), math.cos(self.th)
        self.ow, self.od, self.oh = ow, od, oh
        self.dmin, self.dmax = dmin, dmax
        corners = list(itertools.product((-0.5 * ow, 0.5 * ow), (0.0, od), (0.0, oh)))
        self.lx = np.array([c[0] for c in corners])
        self.ld = np.array([c[1] for c in corners])
        self.ly = np.array([c[2] for c in corners])

    # --- прямая модель: как предмет выглядит на изображении -------------
    def model_bbox(self, D_front, u_c):
        """
        Для массива расстояний D_front возвращает (ширина_px, высота_px, X_центра_см) описанного
        прямоугольника проекции предмета (передняя + верхняя грани, + боковая, если видна).
        u_c — измеренный центр пятна по X (определяет боковое смещение предмета).
        """
        D = np.atleast_1d(np.asarray(D_front, dtype=float))[:, None]
        yup_c = -self.H + self.oh / 2.0
        zc_c = -yup_c * self.s + (D + self.od / 2.0) * self.c
        Xc = (u_c - self.cx) / self.fx * zc_c
        X = Xc + self.lx[None, :]
        Yup = -self.H + self.ly[None, :]
        Dd = D + self.ld[None, :]
        yc = -Yup * self.c - Dd * self.s
        zc = -Yup * self.s + Dd * self.c
        with np.errstate(all="ignore"):
            valid = (zc > 1e-3).all(axis=1)
            u = self.cx + self.fx * X / zc
            v = self.cy + self.fy * yc / zc
            w = u.max(axis=1) - u.min(axis=1)
            h = v.max(axis=1) - v.min(axis=1)
        w = np.where(valid, w, np.nan)
        h = np.where(valid, h, np.nan)
        return w, h, Xc[:, 0]

    def fit(self, w, h, u_c, mode="size3d"):
        """Подбирает D_front, при котором модель совпадает с измеренным пятном (w, h в px)."""

        def cost(Ds):
            wm, hm, _ = self.model_bbox(Ds, u_c)
            cw = ((wm - w) / w) ** 2
            ch = ((hm - h) / h) ** 2
            c = cw if mode == "width" else (ch if mode == "height" else cw + ch)
            return np.where(np.isfinite(c), c, np.inf)

        Ds = np.arange(self.dmin, self.dmax, 0.1)
        c = cost(Ds)
        i = int(np.argmin(c))
        if not np.isfinite(c[i]):
            return None
        fine = np.arange(max(self.dmin, Ds[i] - 0.2), Ds[i] + 0.2, 0.005)
        j = int(np.argmin(cost(fine)))
        D = float(fine[j])
        _, _, Xc = self.model_bbox(D, u_c)
        return D, float(Xc[0])

    # --- луч -> плоскость стола ---------------------------------------
    def ground_point(self, u, v, pitch_rad=None):
        """Пиксель (u, v), лежащий на столе -> (D, X) в см. None, если луч выше горизонта."""
        th = self.th if pitch_rad is None else pitch_rad
        s, c = math.sin(th), math.cos(th)
        a = (u - self.cx) / self.fx
        b = (v - self.cy) / self.fy
        den = b * c + s
        if den <= 1e-6:
            return None
        t = self.H / den
        return t * (c - b * s), t * a


_geom_cache = {}


def build_geometry(cfg, w, h, pitch_deg=None):
    k, m, o = cfg["intrinsics"], cfg["mount"], cfg["object"]
    sx = w / float(k["calib_width"])
    sy = h / float(k["calib_height"])
    fx = float(k["fx"]) * sx
    fy = float(k.get("fy") or k["fx"]) * sy
    cx = w / 2.0 if k.get("cx") is None else float(k["cx"]) * sx
    cy = h / 2.0 if k.get("cy") is None else float(k["cy"]) * sy
    rng = cfg["estimation"].get("range_cm", [4, 100])
    return Geometry(fx, fy, cx, cy, float(m["height_cm"]),
                    float(m["pitch_deg"]) if pitch_deg is None else pitch_deg,
                    float(o["width_cm"]), float(o["depth_cm"]), float(o["height_cm"]),
                    float(rng[0]), float(rng[1]))


def get_geometry(cfg, w, h):
    k, m, o = cfg["intrinsics"], cfg["mount"], cfg["object"]
    key = (w, h, k["fx"], k.get("fy"), k.get("cx"), k.get("cy"), k["calib_width"], m["height_cm"], m["pitch_deg"],
           o["width_cm"], o["depth_cm"], o["height_cm"], tuple(cfg["estimation"].get("range_cm", [4, 100])))
    if key not in _geom_cache:
        _geom_cache[key] = build_geometry(cfg, w, h)
    return _geom_cache[key]


# =====================================================================
#  Детекция по цвету
# =====================================================================
def detect(frame, dc):
    h_img, w_img = frame.shape[:2]
    img = frame
    k = int(dc.get("blur_ksize", 5))
    if k >= 3:
        img = cv2.GaussianBlur(img, (k | 1, k | 1), 0)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    mask = np.zeros((h_img, w_img), np.uint8)
    for r in dc["color_ranges"]:
        lo = np.array(r["lower"], np.uint8)
        hi = np.array(r["upper"], np.uint8)
        mask |= cv2.inRange(hsv, lo, hi)

    roi = dc.get("roi")
    roi_px = None
    if roi:
        x0, y0, x1, y1 = roi
        roi_px = (int(x0 * w_img), int(y0 * h_img), int(x1 * w_img), int(y1 * h_img))
        m2 = np.zeros_like(mask)
        m2[roi_px[1]:roi_px[3], roi_px[0]:roi_px[2]] = 255
        mask = cv2.bitwise_and(mask, m2)

    mo, mc = int(dc.get("morph_open", 3)), int(dc.get("morph_close", 5))
    if mo > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (mo, mo)))
    if mc > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (mc, mc)))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = float(dc.get("min_area_px", 60))
    max_area = float(dc.get("max_area_px", 0) or 0)
    min_fill = float(dc.get("min_fill_ratio", 0.6))
    amin, amax = float(dc.get("min_aspect_hw", 0.5)), float(dc.get("max_aspect_hw", 3.5))
    rej_border = bool(dc.get("reject_border_touch", True))

    best, best_area = None, 0.0
    rejected = []
    for c in contours:
        area = cv2.contourArea(c)
        if area < min_area or (max_area and area > max_area):
            continue
        x, y, w, h = cv2.boundingRect(c)
        if area / float(w * h) < min_fill:
            rejected.append("форма(fill=%.2f)" % (area / float(w * h)))
            continue
        if not (amin <= h / float(w) <= amax):
            rejected.append("пропорции(h/w=%.2f)" % (h / float(w)))
            continue
        if rej_border and (x <= 0 or y <= 0 or x + w >= w_img or y + h >= h_img):
            rejected.append("касается края кадра")
            continue
        if area > best_area:
            best, best_area = (c, (x, y, w, h)), area

    out = {"mask": mask, "bbox": None, "contour": None, "area": 0.0, "roi_px": roi_px,
           "note": ("; ".join(rejected[:3]) if rejected else "цветовых пятен подходящего размера нет")}
    if best is not None:
        out.update(contour=best[0], bbox=best[1], area=best_area, note="")
    return out


# =====================================================================
#  Сглаживание
# =====================================================================
class Smoother:
    def __init__(self, window, reset_after):
        self.buf = deque(maxlen=max(1, int(window)))
        self.reset_after = int(reset_after)
        self.miss_count = 0

    def update(self, flat):
        self.miss_count = 0
        self.buf.append(flat)
        out = {}
        for k in flat:
            vals = [d[k] for d in self.buf if k in d]
            out[k] = float(np.median(vals))
        return out

    def miss(self):
        self.miss_count += 1
        if self.miss_count >= self.reset_after:
            self.buf.clear()


# =====================================================================
#  Измерение
# =====================================================================
def measure(det, geom, cfg, smoother):
    est_cfg = cfg["estimation"]
    x, y, w_raw, h_raw = det["bbox"]
    # Маска обычно "толще" реального объекта на ~1 px с каждой стороны (размытие, расфокус, морфология).
    bias = float(est_cfg.get("edge_bias_px", 0.0))
    w = max(1.0, w_raw - 2.0 * bias)
    h = max(1.0, h_raw - 2.0 * bias)
    u_c = x + w_raw / 2.0
    v_bottom = float(y + h_raw) - bias

    flat = {}
    for mode in ("size3d", "width", "height"):
        r = geom.fit(w, h, u_c, mode)
        if r is not None:
            flat[mode + ".front"], flat[mode + ".lat"] = r
    gp = geom.ground_point(u_c, v_bottom)
    if gp is not None and geom.dmin <= gp[0] <= geom.dmax:
        flat["ground.front"], flat["ground.lat"] = gp
    if not flat:
        return None
    sm = smoother.update(flat)

    primary = est_cfg.get("primary", "size3d")
    if primary + ".front" not in sm:
        primary = next(k.split(".")[0] for k in sm if k.endswith(".front"))
    front = sm[primary + ".front"]
    lat = sm[primary + ".lat"]
    center = front + geom.od / 2.0

    estimates = {m: round(sm[m + ".front"], 2) for m in ("size3d", "width", "height", "ground")
                 if (m + ".front") in sm}

    warn = None
    if "size3d" in estimates and "ground" in estimates:
        a, b = estimates["size3d"], estimates["ground"]
        dis = abs(a - b) / max(a, b)
        if dis > float(est_cfg.get("disagreement_warn", 0.2)):
            warn = ("size3d и ground расходятся на %.0f%% — проверь высоту/наклон камеры "
                    "(mount.*), фокус (--calibrate) и что предмет повёрнут гранью к камере" % (dis * 100))

    return {
        "found": True,
        "method": primary,
        "distance_cm": round(front, 2),
        "center_distance_cm": round(center, 2),
        "lateral_cm": round(lat, 2),
        "bearing_deg": round(math.degrees(math.atan2(lat, center)), 2),
        "range_cm": round(math.hypot(lat, center), 2),
        "bbox_px": [int(x), int(y), int(w_raw), int(h_raw)],
        "estimates_cm": estimates,
        "warning": warn,
    }


# Заголовки окон --show латиницей: кириллица в заголовках OpenCV-окон на Windows превращается в кракозябры
WIN_CAMERA = "camera [q=quit]"
WIN_MASK = "mask [white=object]"


def draw_overlay(frame, det, res, geom):
    """Кадр с разметкой для окна камеры: центр кадра, зона поиска (жёлтая),
    контур и рамка объекта (зелёная), подписи с расстоянием."""
    img = frame.copy()
    Hh, Ww = img.shape[:2]
    sc = max(0.5, Ww / 1280.0)
    cv2.drawMarker(img, (int(geom.cx), int(geom.cy)), (0, 255, 255), cv2.MARKER_CROSS, int(30 * sc), 1)
    if det.get("roi_px"):
        x0, y0, x1, y1 = det["roi_px"]
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 255), 1)
    if det["bbox"] is not None:
        x, y, w, h = det["bbox"]
        cv2.drawContours(img, [det["contour"]], -1, (0, 200, 255), 1)
        cv2.rectangle(img, (x, y), (x + w, y + h), (0, 255, 0), 2)
    lines = []
    if res and res.get("found"):
        lines.append("front %.1f cm  center %.1f cm  lat %+.1f cm  brg %+.1f deg" % (
            res["distance_cm"], res["center_distance_cm"], res["lateral_cm"], res["bearing_deg"]))
        lines.append("  ".join("%s=%.1f" % (k, v) for k, v in res["estimates_cm"].items()))
        lines.append("bbox %dx%d px" % (res["bbox_px"][2], res["bbox_px"][3]))
    else:
        lines.append("NOT FOUND")
    for i, t in enumerate(lines):
        cv2.putText(img, t, (10, int(28 * sc) + i * int(30 * sc)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7 * sc, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, t, (10, int(28 * sc) + i * int(30 * sc)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7 * sc, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def draw_debug(overlay, det):
    """Совмещённая картинка для --save-debug: разметка и маска рядом (формат прежний)."""
    mask = cv2.cvtColor(det["mask"], cv2.COLOR_GRAY2BGR)
    out = np.hstack([overlay, mask])
    if out.shape[1] > 1800:
        k = 1800.0 / out.shape[1]
        out = cv2.resize(out, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    return out


def format_line(n, res, note):
    if not res:
        return "#%05d НЕ НАЙДЕН (%s)" % (n, note)
    e = res["estimates_cm"]
    s = ("#%05d НАЙДЕН  перед.грань=%6.1f см  центр=%6.1f см  вбок=%+6.1f см  азимут=%+6.1f°  | %s | пятно %dx%d px" % (
        n, res["distance_cm"], res["center_distance_cm"], res["lateral_cm"], res["bearing_deg"],
        " ".join("%s=%.1f" % (k, v) for k, v in e.items()), res["bbox_px"][2], res["bbox_px"][3]))
    if res.get("warning"):
        s += "\n        ! " + res["warning"]
    return s


# =====================================================================
#  Режимы работы
# =====================================================================
def run_live(cfg, args):
    src = open_source(cfg, args.image)
    est = cfg["estimation"]
    smoother = Smoother(1 if args.image else est.get("median_window", 5), est.get("lost_frames_reset", 5))
    n, last_save = 0, 0.0
    hint_done = False
    try:
        while True:
            frame = src.read()
            if frame is None:
                print("Кадр не получен", file=sys.stderr)
                time.sleep(0.05)
                continue
            n += 1
            geom = get_geometry(cfg, frame.shape[1], frame.shape[0])
            if not hint_done:
                hint_done = True
                gp = geom.ground_point(geom.cx, frame.shape[0] - 1)
                if gp is None:
                    print("[geometry] нижний край кадра смотрит выше горизонта — проверь mount.pitch_deg", file=sys.stderr)
                else:
                    print("[geometry] при текущих mount.* стол виден начиная с ~%.1f см от камеры "
                          "(ближе — объект вне кадра; наклони камеру вниз, если нужно ближе)" % gp[0], file=sys.stderr)
            det = detect(frame, cfg["detection"])
            res = None
            if det["bbox"] is not None:
                res = measure(det, geom, cfg, smoother)
            else:
                smoother.miss()

            if n % max(1, args.every) == 0 or args.once or args.image:
                if args.json:
                    print(json.dumps(res if res else {"found": False, "note": det["note"]}, ensure_ascii=False), flush=True)
                else:
                    print(format_line(n, res, det["note"]), flush=True)

            want_dbg = args.show or args.save_debug
            if want_dbg:
                overlay = draw_overlay(frame, det, res, geom)
                if args.show:
                    # Два отдельных окна: видеопоток с рамкой/расстоянием и маска (белое = объект)
                    cv2.imshow(WIN_CAMERA, overlay)
                    cv2.imshow(WIN_MASK, det["mask"])
                    if (cv2.waitKey(1) & 0xFF) == ord("q"):
                        break
                if args.save_debug and (args.once or args.image or time.time() - last_save > 1.0):
                    if not imwrite_unicode(args.save_debug, draw_debug(overlay, det)):
                        print("Не удалось записать: %s" % args.save_debug, file=sys.stderr)
                    last_save = time.time()
            if args.once or args.image:
                break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if args.show:
            cv2.destroyAllWindows()


def run_snap(cfg, args):
    src = open_source(cfg, None)
    try:
        frame = None
        for _ in range(5):
            frame = src.read()
        if frame is None:
            sys.exit("Не удалось получить кадр")
        if not imwrite_unicode(args.snap, frame):
            sys.exit("Не удалось записать: %s" % args.snap)
        print("Сохранено: %s (%dx%d)" % (args.snap, frame.shape[1], frame.shape[0]))
    finally:
        src.close()


def grab_frame(cfg, args):
    src = open_source(cfg, args.image)
    try:
        frame = None
        for _ in range(3):
            frame = src.read()
        return frame
    finally:
        src.close()


def run_sample_box(cfg, args):
    try:
        x1, y1, x2, y2 = [int(v) for v in args.sample_box.split(",")]
    except ValueError:
        sys.exit("--sample-box ожидает 4 числа: x1,y1,x2,y2")
    frame = grab_frame(cfg, args)
    roi = frame[y1:y2, x1:x2]
    if roi.size == 0:
        sys.exit("Область пустая — проверь координаты (кадр %dx%d)" % (frame.shape[1], frame.shape[0]))
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    p5, p50, p95 = (np.percentile(hsv, q, axis=0) for q in (5, 50, 95))
    print("Область (%d,%d)-(%d,%d), %d пикселей" % (x1, y1, x2, y2, len(hsv)))
    print("  H: p5=%d  медиана=%d  p95=%d" % (p5[0], p50[0], p95[0]))
    print("  S: p5=%d  медиана=%d  p95=%d" % (p5[1], p50[1], p95[1]))
    print("  V: p5=%d  медиана=%d  p95=%d" % (p5[2], p50[2], p95[2]))
    if p95[0] - p5[0] > 90:
        print("  ! Оттенок «разорван» (вероятно красный, переход через 0/179): задай два диапазона.")
    lo = [max(0, int(p5[0]) - 8), max(0, int(p5[1]) - 30), max(0, int(p5[2]) - 40)]
    hi = [min(179, int(p95[0]) + 8), 255, 255]
    print("\nПредложение для detector_config.yaml (проверь маской через --save-debug):")
    print("  color_ranges:\n    - lower: %s\n      upper: %s" % (lo, hi))


def run_calibrate(cfg, args):
    D_true = float(args.calibrate)
    src = open_source(cfg, args.image)
    boxes = []
    frame = None
    try:
        for _ in range(args.frames):
            frame = src.read()
            if frame is None:
                continue
            det = detect(frame, cfg["detection"])
            if det["bbox"] is not None:
                boxes.append(det["bbox"])
    finally:
        src.close()
    if frame is None or len(boxes) < max(3, args.frames // 2):
        sys.exit("Предмет найден лишь в %d из %d кадров — сначала настрой detection (цвет/освещение)." %
                 (len(boxes), args.frames))
    b = np.array(boxes, float)
    x, y, w, h = np.median(b[:, 0]), np.median(b[:, 1]), np.median(b[:, 2]), np.median(b[:, 3])
    Hh, Ww = frame.shape[:2]
    bias = float(cfg["estimation"].get("edge_bias_px", 0.0))
    u_c, v_b = x + w / 2.0, y + h - bias
    w, h = max(1.0, w - 2 * bias), max(1.0, h - 2 * bias)
    cx = Ww / 2.0 if cfg["intrinsics"].get("cx") is None else float(cfg["intrinsics"]["cx"]) * Ww / cfg["intrinsics"]["calib_width"]
    cy = Hh / 2.0 if cfg["intrinsics"].get("cy") is None else float(cfg["intrinsics"]["cy"]) * Hh / cfg["intrinsics"]["calib_height"]
    if abs(u_c - Ww / 2.0) > 0.1 * Ww:
        print("! Предмет далеко от центра кадра по горизонтали — для калибровки поставь его ровно перед камерой.")

    m, o = cfg["mount"], cfg["object"]
    pitch = float(m["pitch_deg"])
    ow, od, oh, H = float(o["width_cm"]), float(o["depth_cm"]), float(o["height_cm"]), float(m["height_cm"])

    f_w = f_h = None
    for _ in range(4):
        unit = Geometry(1.0, 1.0, 0.0, 0.0, H, pitch, ow, od, oh)
        wm, hm, _ = unit.model_bbox(D_true, 0.0)
        f_w, f_h = w / wm[0], h / hm[0]
        f = f_w
        best = None
        for p in np.arange(-30.0, 60.0001, 0.05):
            g = Geometry(f, f, cx, cy, H, float(p), ow, od, oh)
            gp = g.ground_point(u_c, v_b)
            if gp is None:
                continue
            err = abs(gp[0] - D_true)
            if best is None or err < best[0]:
                best = (err, float(p))
        if best is None:
            sys.exit("Не удалось подобрать наклон камеры (проверь mount.height_cm и расстояние).")
        pitch = best[1]

    print("Кадр %dx%d, пятно: %.0fx%.0f px (по %d кадрам), расстояние до передней грани: %.1f см" %
          (Ww, Hh, w, h, len(boxes), D_true))
    print("Фокус из ширины пятна : fx = %.1f px" % f_w)
    print("Фокус из высоты пятна : fx = %.1f px  (контроль)" % f_h)
    if abs(f_w - f_h) / f_w > 0.10:
        print("! Значения расходятся >10%%: проверь mount.height_cm, что предмет стоит гранью к камере, "
              "что расстояние измерено от точки под объективом до передней грани.")
    print("Наклон камеры (pitch) : %.2f° (+ вниз)  — подобран по нижней кромке предмета" % pitch)
    print("\nНовые значения для detector_config.yaml:")
    print("  intrinsics: calib_width=%d calib_height=%d fx=%.1f fy=%.1f" % (Ww, Hh, f_w, f_w))
    print("  mount:      pitch_deg=%.2f" % pitch)

    if args.write:
        args.config = ensure_own_config(args.config)
        update_yaml_values(args.config, {"calib_width": int(Ww), "calib_height": int(Hh),
                                         "fx": float(f_w), "fy": float(f_w), "pitch_deg": float(pitch)})
        print("\nЗаписано в %s" % args.config)
    else:
        print("\n(чтобы записать в конфиг автоматически — добавь флаг --write)")


def ensure_own_config(path):
    """Писать можно только в свой detector_config.yaml: если открыт пример — скопировать его в calib/data."""
    if os.path.basename(path) != DETECTOR_CFG_EXAMPLE and os.path.exists(path):
        return path
    own = os.path.join(os.path.dirname(path), DETECTOR_CFG)
    if not os.path.exists(own):
        src = path if os.path.exists(path) else os.path.join(CALIB_DATA, DETECTOR_CFG_EXAMPLE)
        os.makedirs(os.path.dirname(own) or ".", exist_ok=True)
        shutil.copyfile(src, own)
        print("Создан %s из примера." % own)
    return own


PROMPT = """Вот снимок с камеры робота (приложен) и конфиг детектора предметов (YAML ниже).
Нужно находить: [опиши предмет: цвет, форма, размеры в см — ширина / глубина / высота].
Перепиши только секции `object` и `detection`: размеры предмета и `color_ranges` (HSV в формате OpenCV:
H 0–179, S 0–255, V 0–255; для красного — два диапазона), при необходимости `min_area_px`, `min_fill_ratio`,
`min_aspect_hw` / `max_aspect_hw`, `roi`. Для цилиндра или шара поставь `estimation.primary: ground`.
Остальные секции и комментарии не трогай. Верни файл целиком.
Фон на снимке: [опиши]. Освещение: [опиши].
"""


def run_prompt(cfg_path):
    print(PROMPT)
    if os.path.exists(cfg_path):
        print("```yaml")
        with open(cfg_path, encoding="utf-8") as f:
            print(f.read().rstrip())
        print("```")
    print("\nПосле ответа: сохраните его как %s и проверьте маску:\n"
          "  python3 object_detector_ver_13.py --image photo.jpg --save-debug debug.jpg" %
          os.path.join(CALIB_DATA, DETECTOR_CFG))


# =====================================================================
def main():
    ap = argparse.ArgumentParser(description="Поиск предмета по цвету и расстояние по пропорциям (Pi Camera v2)")
    ap.add_argument("--config", default=DEFAULT_CONFIG, help="путь к YAML-конфигу")
    ap.add_argument("--image", help="обработать готовое фото вместо камеры")
    ap.add_argument("--once", action="store_true", help="один кадр и выход")
    ap.add_argument("--json", action="store_true", help="вывод в виде JSON-строк")
    ap.add_argument("--every", type=int, default=1, help="печатать каждый N-й кадр")
    ap.add_argument("--show", action="store_true", help="показывать окно с отладкой (нужен монитор/VNC)")
    ap.add_argument("--save-debug", metavar="FILE", help="сохранять отладочную картинку (кадр + маска) в файл")
    ap.add_argument("--snap", metavar="FILE", help="сделать фото с камеры и выйти")
    ap.add_argument("--sample-box", metavar="x1,y1,x2,y2", help="статистика HSV по области кадра/фото")
    ap.add_argument("--calibrate", type=float, metavar="DIST_CM",
                    help="калибровка: предмет ровно перед камерой, DIST_CM — от точки под объективом до его передней грани")
    ap.add_argument("--frames", type=int, default=20, help="сколько кадров усреднять при калибровке")
    ap.add_argument("--write", action="store_true", help="с --calibrate: записать результат в конфиг")
    ap.add_argument("--prompt", action="store_true", help="напечатать запрос для нейросети и текущий конфиг")
    args = ap.parse_args()

    if args.prompt:
        run_prompt(args.config)
        return
    print("[config] %s" % args.config, file=sys.stderr)
    cfg = load_config(args.config)
    try:
        if args.snap:
            run_snap(cfg, args)
        elif args.sample_box:
            run_sample_box(cfg, args)
        elif args.calibrate is not None:
            run_calibrate(cfg, args)
        else:
            run_live(cfg, args)
    except RuntimeError as e:
        sys.exit("Ошибка: %s\nПроверь камеру (vcgencmd get_camera / libcamera-hello), шлейф и "
                 "camera.backend в конфиге." % e)


if __name__ == "__main__":
    main()
