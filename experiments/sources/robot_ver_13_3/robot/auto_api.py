#!/usr/bin/env python3
"""
auto_api.py — авто-режим «увидеть кубик и взять его» и интерфейс для команды авто-режима.

Программа робота 20 раз в секунду вызывает pilot.step(...) и отправляет результат на Uno
прежним протоколом (9 байт: vL, vR, θ1…θ4, флаги, CRC8). Скетч Uno не меняется.

    вход:  Perception  — где кубик на камерах (Pi Camera v2 и, если есть, ESP32-S3)
           RobotState  — телеметрия Uno и положение руки
    выход: Command     — скорости бортов, поза руки, этап и сообщение

Как робот берёт кубик (камера на корпусе неподвижна относительно руки):
  кубик лежит там, где рука его достаёт, ⇔ на кадре он стоит в «точке захвата».
  Точку захвата показывают один раз в ручном режиме (клавиша G в robot_main.py):
  кубик под открытым захватом, рука опущена → запоминаем, где кубик в кадре и углы руки.
  Авто-режим подводит робот так, чтобы кубик встал в эту точку, и повторяет позу.
"""
import json
import math
from dataclasses import dataclass, field
from typing import List, Optional, Protocol

from vision_hub import Detection

# Как в robot_main.py: рука (поворот, нижний, средний, захват) = CH11, CH4, CH8, CH6.
# Поворот — серво 360°: число = скорость, 90 = стоп. Угол он не держит, поэтому
# к кубику поворачивается весь робот, а основание стоит.
ROT_STOP = 90
GRIP_OPEN, GRIP_CLOSED = 120, 40
CARRY = [90, 100]                   # θ2, θ3: рука поднята (поиск, перенос кубика)
ST_OBSTACLE = 0x02                  # флаг Uno: впереди ближе 15 см, вперёд ехать нельзя


# ============================ ИНТЕРФЕЙС ============================
@dataclass
class Perception:
    front: Optional[Detection]      # Pi Camera v2 на корпусе
    gripper: Optional[Detection]    # ESP32-S3 + OV5640 (None, если не видит или её нет)
    gripper_online: bool = False    # ESP32-S3 присылает кадры


@dataclass
class RobotState:
    dist_cm: int                    # HC-SR04
    gz_dps: float                   # угловая скорость MPU-6050, °/с
    status: int                     # байт статуса Uno (ST_NO_CMD, ST_OBSTACLE, ST_BAD_CRC)
    arm: List[float]                # текущая поза руки [θ1…θ4]
    arm_arrived: bool               # суставы дошли до цели


@dataclass
class Command:
    vl: float = 0.0                 # левый борт, −100…100 %
    vr: float = 0.0                 # правый борт, −100…100 %
    arm: Optional[List[float]] = None   # новая поза [θ1…θ4] или None — не трогать
    state: str = ''                 # этап для экрана
    message: str = ''               # строка для оператора ('' — оставить прежнюю)


class AutoPilot(Protocol):
    """Чтобы написать свой авто-режим, достаточно этих двух методов."""
    def reset(self) -> None: ...
    def step(self, p: Perception, s: RobotState, dt: float) -> Command: ...


# ============================ КАЛИБРОВКА ============================
class GraspCalib:
    """Точка захвата и таблица поз. Файл grasp_calib.json рядом с программой.
    spot  — где на кадре стоит кубик, когда рука его достаёт (nx, ny от −1 до +1);
    pose  — углы θ2, θ3 для этой точки;
    table — дополнительные точки «(nx, ny) → θ2, θ3» (клавиша T): с ними рука берёт
            кубик и чуть в стороне от точки захвата, без точной подстановки робота."""

    DEFAULT = {'spot': [0.0, 0.7], 'pose': [130, 60], 'table': []}   # поза — как GRAB_SEQUENCE в robot_main.py

    def __init__(self, data=None, path=None):
        d = dict(self.DEFAULT, **(data or {}))
        self.spot, self.pose, self.table, self.path = list(d['spot']), list(d['pose']), list(d['table']), path

    @staticmethod
    def load(path):
        try:
            with open(path, encoding='utf-8') as f:
                return GraspCalib(json.load(f), path)
        except FileNotFoundError:
            return GraspCalib(path=path)

    def save(self):
        if self.path:
            with open(self.path, 'w', encoding='utf-8') as f:
                json.dump({'spot': self.spot, 'pose': self.pose, 'table': self.table}, f, ensure_ascii=False, indent=1)

    def set_spot(self, det: Detection, theta2, theta3):
        self.spot, self.pose = [round(det.nx, 3), round(det.ny, 3)], [round(theta2, 1), round(theta3, 1)]
        self.save()

    def add_point(self, det: Detection, theta2, theta3):
        self.table.append({'nx': round(det.nx, 3), 'ny': round(det.ny, 3), 'arm': [round(theta2, 1), round(theta3, 1)]})
        self.save()

    def pose_for(self, nx, ny, k=3):
        """Углы θ2, θ3 для кубика в (nx, ny): среднее трёх ближайших точек с весами 1/расстояние."""
        pts = [{'nx': self.spot[0], 'ny': self.spot[1], 'arm': self.pose}] + self.table
        near = sorted(pts, key=lambda p: math.hypot(p['nx'] - nx, p['ny'] - ny))[:k]
        w = [1 / max(1e-3, math.hypot(p['nx'] - nx, p['ny'] - ny)) for p in near]
        return [sum(wi * p['arm'][j] for wi, p in zip(w, near)) / sum(w) for j in range(2)]


# ============================ АВТО-РЕЖИМ ============================
SEARCH_TURN = 25          # разворот при поиске, %
APPROACH_SPEED = 35       # подъезд издалека, %
CREEP = 18                # медленно вблизи, %
STEER_GAIN = 25           # подруливание к кубику
SLOW_NY = 0.35            # кубик ближе к точке захвата, чем на столько по ny → медленно
ALIGN_TURN = 16           # доворот корпусом, %
TOL_NX, TOL_NY = 0.07, 0.06   # допуск «кубик в точке захвата»
SETTLE = 0.3              # постоять перед захватом, чтобы кадр успокоился, с
ALIGN_TIMEOUT = 8.0       # не выровнялись за 8 с → начать заново
LOST_BACKUP = 1.2         # кубик пропал вблизи (ушёл под нижний край кадра) → назад 1.2 с
CHECK_WAIT = 0.8          # после подъёма подождать, с
GRIP_SEEN_AREA = 15000    # на камере ESP кубик крупный → он в захвате, px²


@dataclass
class CubeGraspPilot:
    calib: GraspCalib
    state: str = 'ПОИСК'
    t: float = 0.0                       # время в текущем этапе
    fresh: bool = True                   # первый шаг этапа
    seq: list = field(default_factory=list)
    hold: float = 0.0
    last_ny: float = -1.0                # где кубик был в последний раз
    tries: int = 0

    def reset(self):
        self.tries = 0
        self._go('ПОИСК')

    def _go(self, state):
        self.state, self.t, self.hold, self.fresh = state, 0.0, 0.0, True

    def _to(self, state, message='', **kw):
        self._go(state)
        return Command(state=state, message=message, **kw)

    def step(self, p: Perception, s: RobotState, dt: float) -> Command:
        self.t += dt
        st, first, self.fresh = self.state, self.fresh, False
        d = p.front
        if d:
            self.last_ny = d.ny
        sx, sy = self.calib.spot

        if st == 'ПОИСК':
            if d:
                return self._to('ПОДЪЕЗД', 'Вижу кубик — подъезжаю.')
            return Command(SEARCH_TURN, -SEARCH_TURN, arm=[ROT_STOP, *CARRY, GRIP_OPEN] if first else None, state=st)

        if st == 'ПОДЪЕЗД':
            if d is None:
                if self.last_ny > sy - SLOW_NY:          # был рядом и ушёл вниз из кадра — проехали
                    return self._to('НАЗАД', 'Кубик ушёл из кадра снизу — отъезжаю.')
                return self._to('ПОИСК', 'Кубик потерян — ищу снова.')
            if d.ny > sy - TOL_NY:
                return self._to('НАВЕДЕНИЕ', 'Рядом — выравниваюсь по точке захвата.')
            v = CREEP if d.ny > sy - SLOW_NY else APPROACH_SPEED
            e = d.nx - sx
            return Command(v + STEER_GAIN * e, v - STEER_GAIN * e, state=st)

        if st == 'НАЗАД':
            if d and self.t > 0.3:
                return self._to('НАВЕДЕНИЕ')
            if self.t > LOST_BACKUP:
                return self._to('ПОИСК', 'Кубик не нашёлся — ищу снова.')
            return Command(-CREEP, -CREEP, state=st)

        if st == 'НАВЕДЕНИЕ':
            if d is None:
                return self._to('НАЗАД', 'Потерял кубик — отъезжаю.')
            if self.t > ALIGN_TIMEOUT:
                why = (' Uno не пускает вперёд: дальномер < 15 см.' if s.status & ST_OBSTACLE else '')
                return self._to('ПОИСК', 'Не получилось выровняться — начинаю заново.' + why)
            ex, ey = d.nx - sx, d.ny - sy
            if abs(ex) > TOL_NX:                         # кубик левее/правее → доворот на месте
                turn = ALIGN_TURN if ex > 0 else -ALIGN_TURN
                self.hold = 0.0
                return Command(turn, -turn, state=st)
            if abs(ey) > TOL_NY:                         # выше в кадре = дальше → вперёд
                self.hold = 0.0
                v = CREEP if ey < 0 else -CREEP
                return Command(v, v, state=st)
            self.hold += dt                              # стоим в точке, ждём свежий кадр
            if self.hold < SETTLE:
                return Command(state=st)
            t2, t3 = self.calib.pose_for(d.nx, d.ny)
            self.seq = [([ROT_STOP, *CARRY, GRIP_OPEN], 0.2),        # открыть
                        ([ROT_STOP, t2, t3, GRIP_OPEN], 0.4),        # опустить к кубику
                        ([ROT_STOP, t2, t3, GRIP_CLOSED], 0.6),      # сжать
                        ([ROT_STOP, *CARRY, GRIP_CLOSED], 0.3)]      # поднять
            return self._to('ЗАХВАТ', f'Беру кубик: θ2={t2:.0f}°, θ3={t3:.0f}°.', arm=self.seq[0][0])

        if st == 'ЗАХВАТ':
            if not s.arm_arrived:
                return Command(state=st)
            self.hold += dt
            if self.hold < self.seq[0][1]:
                return Command(state=st)
            self.seq.pop(0)
            self.hold = 0.0
            if self.seq:
                return Command(arm=self.seq[0][0], state=st)
            return self._to('ПРОВЕРКА', 'Поднял — проверяю.')

        if st == 'ПРОВЕРКА':
            if self.t < CHECK_WAIT:
                return Command(state=st)
            if p.gripper_online:                         # ESP32-S3 видит кубик крупно → он в захвате
                ok = p.gripper is not None and p.gripper.area > GRIP_SEEN_AREA
            else:                                        # без ESP: кубика больше нет в точке захвата
                ok = d is None or math.hypot(d.nx - sx, d.ny - sy) > 0.3
            if ok:
                return self._to('ГОТОВО', 'Кубик захвачен! R — отпустить и искать снова.')
            self.tries += 1
            if self.tries >= 3:
                return self._to('ГОТОВО', 'Три промаха подряд — проверьте точку захвата (клавиша G).',
                                arm=[ROT_STOP, *CARRY, GRIP_OPEN])
            return self._to('НАВЕДЕНИЕ', f'Промах — пробую ещё раз ({self.tries}/3).', arm=[ROT_STOP, *CARRY, GRIP_OPEN])

        return Command(state=st)                         # ГОТОВО: стоим
