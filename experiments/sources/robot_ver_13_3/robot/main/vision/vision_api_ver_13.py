#!/usr/bin/env python3
"""
vision_api_ver_13.py — ДОГОВОР между программой робота (v10) и программой зрения.

Для кого: для команды зрения. Чтобы подключить свою программу, не трогая остальной комплекс,
достаточно одного файла-модуля (образец — vision_template_ver_13.py), в котором есть функция

    def create_vision(calib_dir, colors=None, sim=None) -> VisionBase

и запустить робота так:   python3 robot_main_ver_13.py --vision имя_модуля
(имя модуля — имя файла без .py, файл лежит рядом с robot_main_ver_13.py).
Проверить модуль без робота:  python3 vision_check_ver_13.py --vision имя_модуля

Пока своей программы нет, работает vision_default_ver_13.py (простая: цвет по HSV).

──────────────────────────── ЧТО ДАЁТ ЗРЕНИЕ ────────────────────────────
Две камеры:
  • БЛИЖНЯЯ — Pi Camera v2 (CSI), смотрит вниз-вперёд перед роботом. Нужна для точного захвата:
    где лежит трубочка на полу и как направлена её ось. → VisionFrame.near
  • ДАЛЬНЯЯ — веб-камера A4Tech PK-835MJ (USB), смотрит вдаль. Нужна, чтобы найти трубочку
    издалека и подъехать к ней. Достаточно направления (пеленга); расстояние — если умеете. → VisionFrame.far
Препятствия — НЕ дело зрения: их видят три сонара HC-SR04 (через Uno).

──────────────────────────── СИСТЕМА КООРДИНАТ ────────────────────────────
Как во всём комплексе (robot_common_ver_13.py): начало — точка на полу под центром поворота
робота (середина между передними и задними колёсами), x — вправо, z — вперёд, метры.
  пеленг (bearing): 0° — прямо, + — вправо;
  угол оси трубки phi: 0° — трубка лежит вдоль робота, 90° — поперёк, диапазон −90…90°.

──────────────────────────── ЧТО ОБЯЗАТЕЛЬНО ────────────────────────────
VisionBase.process() вызывается в отдельном потоке столько раз, сколько успевает
(но не чаще max_hz — Pi 3 B+ греется, см. отчёт №13). Каждый вызов:
  • вернуть VisionFrame с НОВЫМ результатом, или None, если новых кадров ещё нет;
  • не висеть дольше ~0.5 с (иначе авто-режим решит, что камера пропала, и остановится);
  • не бросать исключения при пропаже камеры — вернуть VisionFrame с near_ok/far_ok = False.
Для ближней камеры у TubeObs обязательны: color, x, z, phi, conf, t (время съёмки кадра
по time.monotonic()), px — пиксель точки захвата (для экрана). Захват возьмёт трубочку в точке (x, z).
Для дальней: color, bearing (через far_obs(...)), conf, t; dist — если известна.

Цвета называются как в calib/colors.json: 'красный', 'синий', 'зелёный', 'жёлтый', ...
Если colors не None — искать только эти цвета (ключ --color у robot_main).
"""
import importlib
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

from robot_common_ver_13 import TubeObs

NEAR_HFOV_DEG = 62.2              # Pi Camera v2 по паспорту
FAR_HFOV_DEG = 56.0               # A4Tech PK-835MJ — по паспорту ≈ 54–60°; уточняется calib/far_cam.json


@dataclass
class VisionFrame:
    """Результат одного вызова VisionBase.process()."""
    t: float                                            # время съёмки (самого свежего из кадров), time.monotonic()
    near: List[TubeObs] = field(default_factory=list)   # с Pi Camera, точные координаты (ближайшая — первая)
    far: List[TubeObs] = field(default_factory=list)    # с веб-камеры, пеленг (+ расстояние, если известно)
    near_ok: bool = False                               # ближняя камера даёт кадры
    far_ok: bool = False                                # дальняя камера даёт кадры
    image_change: Optional[float] = None                # средняя разница соседних кадров ближней камеры
    #                                                     (0…255; < 3 — картинка «стоит»: робот застрял). Можно None.
    images: Dict[str, object] = field(default_factory=dict)   # {'near': BGR, 'far': BGR} с разметкой — для --stream


class VisionBase:
    """Базовый класс программы зрения. Наследуйте и переопределите start/stop/process."""
    name = 'база'
    max_hz = 10.0                 # не чаще (нагрев Pi)

    def start(self):
        """Открыть камеры, запустить свои потоки."""

    def stop(self):
        """Закрыть камеры."""

    def process(self) -> Optional[VisionFrame]:
        """Один шаг зрения → VisionFrame или None (новых кадров нет)."""
        raise NotImplementedError

    # необязательное — используется, если есть
    def status(self) -> str:
        """Короткая строка для экрана robot_main, например 'Pi 15 к/с, веб 10 к/с'."""
        return ''


# ============================ ПОМОЩНИКИ ============================
def bearing_from_px(u, width, hfov_deg):
    """Пиксель по горизонтали → пеленг, ° (+ вправо), камера смотрит прямо по оси робота."""
    f = (width / 2) / math.tan(math.radians(hfov_deg / 2))
    return math.degrees(math.atan2(u - width / 2, f))


def far_obs(color, bearing_deg, dist_m=None, conf=0.5, px=(0, 0), t=None):
    """TubeObs для дальней камеры. Если расстояние неизвестно, x, z — точка на этом направлении
    в 1 м (только для пеленга), dist_known = False."""
    d = dist_m if dist_m is not None else 1.0
    b = math.radians(bearing_deg)
    return TubeObs(color, d * math.sin(b), d * math.cos(b), 0.0, conf=conf, px=tuple(int(v) for v in px),
                   t=time.monotonic() if t is None else t, source='far', dist_known=dist_m is not None)


def near_obs(color, x, z, phi, conf=0.8, px=(0, 0), t=None, length=0.0):
    """TubeObs для ближней камеры: точка захвата (x, z) в системе «робот», ось phi."""
    phi = (phi + 90) % 180 - 90
    return TubeObs(color, x, z, phi, length=length, conf=conf, px=tuple(int(v) for v in px),
                   t=time.monotonic() if t is None else t, source='near', dist_known=True)


def load_vision(module_name, calib_dir, colors=None, sim=None) -> VisionBase:
    """Импортировать модуль зрения и создать объект (robot_main --vision имя)."""
    mod = importlib.import_module(module_name)
    if not hasattr(mod, 'create_vision'):
        raise ImportError(f'в {module_name}.py нет функции create_vision(calib_dir, colors, sim)')
    v = mod.create_vision(calib_dir=calib_dir, colors=colors, sim=sim)
    for m in ('start', 'stop', 'process'):
        if not callable(getattr(v, m, None)):
            raise TypeError(f'{module_name}: у объекта зрения нет метода {m}()')
    return v
