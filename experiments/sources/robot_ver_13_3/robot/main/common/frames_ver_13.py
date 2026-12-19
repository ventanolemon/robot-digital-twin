#!/usr/bin/env python3
"""
frames_ver_13.py — где стоят Pi Camera и ось руки на корпусе: перевод «камера → робот → рука».

Комплекс 13_2. Перенесено из версии Егора (core/geometry.py: Frames), с доработкой:
  • высота и наклон Pi Camera больше НЕ хранятся здесь — их единственный источник
    calib/data/detector_config.yaml (секция mount, её же читает детектор объектов). У Егора эти два числа
    были записаны в трёх местах и могли разойтись;
  • файл монтажа — calib/data/frames.json (пишет calib/manipulator/calibrate_arm_ver_13.py frames).

Системы координат:
  «робот»        пол под центром поворота, x вправо, z вперёд, м  (как во всём комплексе: TubeObs, Odom)
  «камера/пол»   выход детектора объектов: D вперёд от точки пола под объективом, X вправо, см
  «рука»         пол под осью плеча: r вперёд вдоль плоскости руки, y вправо, см (то, что нужно обратной кинематике)

Поворот основания руки (серво 360° на CH11) угол не держит, поэтому руке боковой промах y не убрать:
его убирает поворот корпуса робота (turn_to_align считает, на сколько довернуть).
"""
import json
import math
import os
from dataclasses import asdict, dataclass, fields

from robot_common_ver_13 import CALIB_DATA, CAM_AHEAD_M, wrap  # noqa: F401  (wrap — для соседних модулей)

DETECTOR_CFG = 'detector_config.yaml'
DETECTOR_CFG_EXAMPLE = 'detector_config_example.yaml'
VFOV_HALF_DEG = 24.4          # Pi Camera v2 в полном поле зрения (1640×1232 → 4:3): вертикальная полуширина


def blind_zone_cm(cam_h_cm, pitch_deg, vfov_half_deg=VFOV_HALF_DEG):
    """Ближе этого расстояния по полу камера предмет не видит: H / tan(наклон + полуугол)."""
    a = pitch_deg + vfov_half_deg
    return cam_h_cm / math.tan(math.radians(a)) if a < 89 else 0.0


def detector_cfg_path(calib_dir=None):
    """calib/data/detector_config.yaml, а если его ещё нет — пример detector_config_example.yaml."""
    d = calib_dir or CALIB_DATA
    p = os.path.join(d, DETECTOR_CFG)
    if os.path.exists(p):
        return p
    ex = os.path.join(d, DETECTOR_CFG_EXAMPLE)
    return ex if os.path.exists(ex) else p


def read_mount(calib_dir=None):
    """(высота объектива, см; наклон вниз, °) из detector_config.yaml или None, если файла / pyyaml нет."""
    p = detector_cfg_path(calib_dir)
    if not os.path.exists(p):
        return None
    try:
        import yaml
        with open(p, encoding='utf-8') as f:
            m = (yaml.safe_load(f) or {}).get('mount') or {}
        return float(m['height_cm']), float(m['pitch_deg'])
    except Exception:
        return None


@dataclass
class Frames:
    """Монтаж камеры и руки. Файл calib/data/frames.json.
    Значения по умолчанию — со сборки Егора (камера на 5 см ЛЕВЕЕ оси руки); на вашем роботе ПЕРЕМЕРИТЬ.
    arm_ahead_of_cam_cm у Егора тоже не был замерен (0) — пока calibrated=False."""
    cam_x_m: float = 0.0                 # камера в системе «робот»: вправо от центра поворота, м
    cam_z_m: float = CAM_AHEAD_M         # вперёд от центра поворота, м
    arm_right_of_cam_cm: float = 5.0     # ось руки правее камеры на столько, см
    arm_ahead_of_cam_cm: float = 0.0     # ось плеча впереди (+) / позади (−) объектива, см   ← ЗАМЕРИТЬ
    arm_yaw_deg: float = 0.0             # плоскость руки повёрнута вправо относительно оси робота (0 — параллельно)
    calibrated: bool = False
    # не пишутся в frames.json: берутся из detector_config.yaml (mount)
    cam_height_cm: float = 12.5
    cam_pitch_deg: float = 17.9
    mount_from: str = 'по умолчанию'

    SAVED = ('cam_x_m', 'cam_z_m', 'arm_right_of_cam_cm', 'arm_ahead_of_cam_cm', 'arm_yaw_deg', 'calibrated')

    # ---------------- файл ----------------
    @staticmethod
    def load(calib_dir=None):
        d = calib_dir or CALIB_DATA
        p = os.path.join(d, 'frames.json')
        f = Frames()
        if os.path.exists(p):
            with open(p, encoding='utf-8') as fh:
                data = json.load(fh)
            names = {x.name for x in fields(Frames)}
            f = Frames(**{k: v for k, v in data.items() if k in names and k in Frames.SAVED})
        m = read_mount(d)
        if m is not None:
            f.cam_height_cm, f.cam_pitch_deg = m
            f.mount_from = os.path.basename(detector_cfg_path(d))
        return f

    def save(self, calib_dir=None):
        d = calib_dir or CALIB_DATA
        os.makedirs(d, exist_ok=True)
        data = {k: v for k, v in asdict(self).items() if k in self.SAVED}
        with open(os.path.join(d, 'frames.json'), 'w', encoding='utf-8') as fh:
            json.dump(data, fh, ensure_ascii=False, indent=2)

    # ---------------- преобразования ----------------
    def arm_base_in_robot(self):
        """Ось плеча в системе «робот»: (x, z), м."""
        return (self.cam_x_m + self.arm_right_of_cam_cm / 100.0,
                self.cam_z_m + self.arm_ahead_of_cam_cm / 100.0)

    def cam_ground_to_robot(self, d_cm, x_cm):
        """Выход детектора (D вперёд, X вправо, см от точки пола под объективом) → «робот», м."""
        return self.cam_x_m + x_cm / 100.0, self.cam_z_m + d_cm / 100.0

    def robot_to_arm(self, x_m, z_m):
        """«Робот» (м) → «рука»: (r вперёд, y вправо), см."""
        ax, az = self.arm_base_in_robot()
        dx, dz = x_m - ax, z_m - az
        yaw = math.radians(self.arm_yaw_deg)
        s, c = math.sin(yaw), math.cos(yaw)
        return (dx * s + dz * c) * 100.0, (dx * c - dz * s) * 100.0

    def arm_to_robot(self, r_cm, y_cm):
        ax, az = self.arm_base_in_robot()
        yaw = math.radians(self.arm_yaw_deg)
        s, c = math.sin(yaw), math.cos(yaw)
        return ax + (r_cm * s + y_cm * c) / 100.0, az + (r_cm * c - y_cm * s) / 100.0

    def cam_ground_from_robot(self, x_m, z_m):
        """«Робот» (м) → как это видит камера по полу: (D вперёд, X вправо), см."""
        return (z_m - self.cam_z_m) * 100.0, (x_m - self.cam_x_m) * 100.0

    def blind_cm(self):
        return blind_zone_cm(self.cam_height_cm, self.cam_pitch_deg)

    def expected_visible(self, x_m, z_m, margin_cm=3.0, half_deg=25.0, max_cm=100.0):
        """Должен ли предмет в точке (x, z) «робот» быть виден камере (с запасом от слепой зоны и краёв кадра)?"""
        d, x = self.cam_ground_from_robot(x_m, z_m)
        return (self.blind_cm() + margin_cm <= d <= max_cm
                and abs(math.degrees(math.atan2(x, max(d, 1e-6)))) <= half_deg - 3.0)

    def cam_ground_to_arm(self, d_cm, x_cm):
        return self.robot_to_arm(*self.cam_ground_to_robot(d_cm, x_cm))

    def turn_to_align(self, x_m, z_m, y_aim_cm=0.0):
        """На сколько градусов довернуть КОРПУС (вправо +), чтобы точка (x, z) «робот» легла на плоскость руки
        со смещением y_aim_cm. Поворот вокруг центра поворота. None — поворотом не поймать (сначала отъехать)."""
        def y_after(deg):
            a = math.radians(deg)
            xr = x_m * math.cos(a) - z_m * math.sin(a)
            zr = x_m * math.sin(a) + z_m * math.cos(a)
            return self.robot_to_arm(xr, zr)[1] - y_aim_cm
        lo, hi = -90.0, 90.0
        flo, fhi = y_after(lo), y_after(hi)
        if flo * fhi > 0:
            return None
        for _ in range(40):
            mid = (lo + hi) / 2
            fm = y_after(mid)
            if (fm > 0) == (flo > 0):
                lo, flo = mid, fm
            else:
                hi = mid
        return (lo + hi) / 2
