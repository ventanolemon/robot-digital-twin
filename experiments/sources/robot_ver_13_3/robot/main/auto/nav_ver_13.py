#!/usr/bin/env python3
"""
nav_ver_13.py — навигация авто-режима версии 9: езда по аудитории (ПОИСК) и объезд
препятствий (ОБЪЕЗД), выход из тупиков и из застреваний.

ВЕРСИЯ 9 (2026-11-06): объезд по ТРЁМ дальномерам HC-SR04 (прошивка Uno robot_uno_usb_ver_4):
прямо (D8/D9) и под ~35° влево (D2/D3) и вправо (D10/D11).
  • Боковые замеры, как и передний, кладутся точками в память препятствий (6 с). Из неё
    считается «коридор корпуса»: что на пути корпуса и сколько зазора у бортов.
  • «Скан» строится из сонаров: (прямо — решает передний сонар,
    слева = dL, справа = dR). По нему выбирается сторона объезда и отруливание у боковых.
  • Если модуль зрения выдаёт карту препятствий (Obstacles) и она свежая, она добавляется (берётся меньшее).
  • Прошивка версии 2/ver_3 (один сонар) тоже работает — как в версии 7.
Ниже — описание версии 7, логика автомата не изменилась.

Договор интерфейсов — robot_common_ver_13.py (Navigator, Perception, RobotState, Odom, Command).
Главный автомат auto_mode_ver_13.py вызывает navigator.step(perc, st, odom, dt), пока ищет
трубочку; когда трубочка подтверждена, он сам переходит в ЦЕЛЬ и отдаёт управление захвату.
Одометрию (odom.update) обновляет главный автомат, навигатор её только читает.

Основа: autopilot.py из robot_v6 (курс по гироскопу, очередь манёвров, объезд по
секторам свободного места). Прошивка Uno — robot_uno_usb_версия_2.ino без изменений: HC-SR04 всегда включён,
ближе 15 см вперёд нельзя (бит ST_OBSTACLE), разгона нет, энкодеров нет.

Наружу два состояния (для автомата): 'ПОИСК' и 'ОБЪЕЗД'. Внутри (nav.phase, видно в сообщении):
  СТАРТ    — 1 с стоим: гироскоп запоминает дрейф (только при первом включении).
  ОСМОТР   — разворот на 360° шагами по 45° с паузами: камера ищет трубочку, дальномеры
             меряют, куда свободно. Затем курс туда, где свободно и где ещё не были.        → ПОИСК
  ЕЗДА     — едем по курсу (держим гироскопом), у препятствий медленнее, от боковых
             отруливаем. Каждые 1.2–3 м — новый курс по карте посещений, каждые 25 с — ОСМОТР. → ПОИСК
  ОБЪЕЗД   — впереди препятствие (HC-SR04 / карта зрения / флаг Uno): стоп, при необходимости
             назад 15 см, сторона по скану (иначе по карте, иначе та же, что в прошлый
             раз), поворот шагами по 30° до свободного прохода, 35 см вперёд.   → ОБЪЕЗД
  ТУПИК    — 4 объезда за 20 с на пятачке Ø1.6 м или повернул на 180° без прохода:
             назад 30 см, разворот ~180°, место помечается «тут были».           → ОБЪЕЗД
  ЗАСТРЯЛ  — едем вперёд, а картинка камеры стоит (без камеры — дальномер не меняется);
             крутимся, а гироскоп молчит: назад 25 см и в другую сторону.                     → ОБЪЕЗД

Карта: клетки 30 см вокруг точки старта — сколько раз были и где видели препятствия.
Без энкодеров путь считается по команде скорости, поэтому карта грубая и «забывается».
"""
import json
import math
import os
import random
import time
from collections import deque
from dataclasses import dataclass, fields
from typing import Tuple

from robot_common_ver_13 import CALIB_DATA        # 12_2: calib/data
from robot_common_ver_13 import CAM_AHEAD_M, NO_ECHO, ST_OBSTACLE, Command, Odom, wrap

STUCK_IMAGE_DIFF = 3.0      # perc.image_change меньше — картинка «стоит» (как STUCK_DIFF в v6)


# ============================ НАСТРОЙКИ ============================
@dataclass
class NavConfig:
    # --- ходовая (подбираются на роботе; dead_pct и k — из calib/motion.json) ---
    cruise: int = 50            # %, езда в поиске (≈0.19 м/с при k=0.006, мёртвой зоне 18 %)
    slow: int = 36              # %, у препятствий (≈0.11 м/с)
    turn: int = 50              # %, разворот на месте
    turn_slow: int = 40         # %, доворот (последние 25°)
    steer_kp: float = 0.8       # % на 1° ошибки курса
    # --- препятствия ---
    sonar_avoid_cm: int = 35    # HC-SR04 ближе — объезд (Uno сам стопорит на 15 см)
    sonar_slow_cm: int = 70
    sonar_back_cm: int = 25     # ближе — сначала назад
    view_avoid_m: float = 0.45
    view_slow_m: float = 0.80
    side_m: float = 0.40        # сбоку (сектор > center_deg) ближе — отруливаем
    body_half_w: float = 0.16   # полуширина корпуса, м (6 колёс по краям)
    body_front: float = 0.17    # от центра поворота до переднего края (с захватом в дороге), м
    margin: float = 0.05        # запас по бокам коридора, м
    corridor_avoid_m: float = 0.55   # память препятствий: в коридоре корпуса ближе (от центра) — объезд
    corridor_slow_m: float = 0.90
    side_gap_m: float = 0.15    # сбоку от коридора ближе — отруливаем
    mem_s: float = 6.0          # сколько секунд помнить точки препятствий (люди ходят!)
    sonar_ahead: float = 0.15   # HC-SR04 впереди центра поворота, м
    center_deg: float = 12.0    # сектора |b| ≤ этого — «прямо по курсу» (ширина корпуса)
    scan_max_age: float = 0.7   # с, старше — скан не используем
    scan_max_v: float = 0.25    # м/с, быстрее — кадры смазаны (на ходу кадры смазываются)
    # --- поиск ---
    leg_m: Tuple[float, float] = (1.2, 3.0)
    survey_every_s: float = 30.0
    survey_step_deg: float = 45.0
    cell_m: float = 0.30
    coarse_decay: float = 0.99  # клетки 1 м: множитель «памяти» раз в секунду (0.99 → ~100 с)
    # --- тупики и застревание ---
    deadend_avoids: int = 4
    deadend_window_s: float = 20.0
    deadend_radius_m: float = 0.8
    stuck_s: float = 2.5        # вперёд, а дальномер не меняется
    stuck_image_s: float = 1.5  # вперёд, а картинка камеры не меняется
    turn_stuck_s: float = 2.0   # крутимся, а гироскоп молчит
    back_m: float = 0.15        # сзади датчиков НЕТ — отъезды короткие
    cam_ahead: float = CAM_AHEAD_M
    # --- v9: боковые HC-SR04 (замерьте на роботе и впишите в calib/nav.json) ---
    side_sonar_deg: float = 35.0    # угол оси бокового датчика от «прямо», °
    side_sonar_x: float = 0.10      # датчик от оси робота вбок, м
    side_sonar_z: float = 0.13      # датчик впереди центра поворота, м
    side_sonar_m: float = 0.35      # боковой замер ближе — отруливаем (по лучу)
    side_avoid_cm: int = 18         # боковой ближе — объезд (Uno сам стопорит на 10 см)
    side_max_m: float = 1.5         # дальше боковые в память не кладём (конус широкий)


def load_config(calib_dir=CALIB_DATA):
    """NavConfig + переопределения из calib/nav.json (если есть)."""
    cfg = NavConfig()
    p = os.path.join(calib_dir, 'nav.json')
    if os.path.exists(p):
        with open(p, encoding='utf-8') as f:
            d = json.load(f)
        for fl in fields(NavConfig):
            if fl.name in d:
                setattr(cfg, fl.name, type(getattr(cfg, fl.name))(d[fl.name]))
    return cfg


def load_odom(calib_dir=CALIB_DATA):
    """Odom с коэффициентами из calib/motion.json (v10: и энкодеры — см. robot_common.odom_from_calib)."""
    from robot_common_ver_13 import odom_from_calib
    return odom_from_calib(calib_dir)[0]


# ============================ ХЕЛПЕРЫ ДВИЖЕНИЯ ============================
def turn_to(odom, target_th, fast=50, slow=40, tol_deg=4.0):
    """Поворот на месте по гироскопу. → (vl, vr) или None, когда довернул."""
    err = math.degrees(wrap(target_th - odom.th))
    if abs(err) < tol_deg:
        return None
    s = fast if abs(err) > 25 else slow
    return (s, -s) if err > 0 else (-s, s)


def drive_dist(odom, start, dist_m, speed=32, hold_th=None, kp=0.8):
    """Проехать dist_m (м) от точки start=(x, z) — вперёд при speed > 0, назад при < 0.
    hold_th — держать курс (рад) по гироскопу. → (vl, vr) или None, когда проехал.
    Энкодеров нет: путь — по одометрии (команда × калибровка), точность ±15–20 %."""
    if math.hypot(odom.x - start[0], odom.z - start[1]) >= dist_m:
        return None
    if hold_th is None:
        return speed, speed
    err = math.degrees(wrap(hold_th - odom.th))
    k = max(-0.6 * abs(speed), min(0.6 * abs(speed), kp * err))
    if speed < 0:
        k = -k
    return speed + k, speed - k


# ============================ КАРТА ============================
class GridMap:
    """Сколько раз были в клетке и где видели препятствия. Всё медленно «забывается»."""

    def __init__(self, cell):
        self.cell = cell
        self.visits, self.occ = {}, {}

    def key(self, x, z):
        return int(math.floor(x / self.cell)), int(math.floor(z / self.cell))

    def visit(self, x, z, w=1.0):
        k = self.key(x, z)
        self.visits[k] = self.visits.get(k, 0.0) + w

    def mark_occ(self, x, z, w=1.0):
        k = self.key(x, z)
        self.occ[k] = min(3.0, self.occ.get(k, 0.0) + w)

    def clear_ray(self, x, z, th, d):
        step = self.cell * 0.5
        for i in range(1, int(d / step)):
            k = self.key(x + i * step * math.sin(th), z + i * step * math.cos(th))
            if k in self.occ:
                self.occ[k] -= 0.3
                if self.occ[k] <= 0:
                    del self.occ[k]

    def decay(self, k):
        for d in (self.visits, self.occ):
            for key in list(d):
                d[key] *= k
                if d[key] < 0.05:
                    del d[key]

    def free_along(self, x, z, th, max_d=2.0):
        d = 0.15
        while d < max_d:
            if self.occ.get(self.key(x + d * math.sin(th), z + d * math.cos(th)), 0) >= 1.0:
                return d
            d += self.cell * 0.5
        return max_d

    def far_novelty(self, x, z, th, coarse, max_d=5.0):
        """Новизна вдали (клетки 1 м, «забываются» за ~2 мин) — до первой известной стены по лучу."""
        stop = self.free_along(x, z, th, max_d)
        s, d = 0.0, 1.0
        while d < stop:
            k = (int(math.floor((x + d * math.sin(th)) / 1.0)), int(math.floor((z + d * math.cos(th)) / 1.0)))
            s += 1.0 / (1.0 + coarse.get(k, 0.0))
            d += 0.5
        return s

    def novelty_along(self, x, z, th, max_d=1.8):
        s, d = 0.0, 0.3
        while d < max_d:
            s += 1.0 / (1.0 + self.visits.get(self.key(x + d * math.sin(th), z + d * math.cos(th)), 0.0))
            d += self.cell
        return s


# ============================ НАВИГАТОР ============================
OUTER = {'СТАРТ': 'ПОИСК', 'ОСМОТР': 'ПОИСК', 'ЕЗДА': 'ПОИСК',
         'ОБЪЕЗД': 'ОБЪЕЗД', 'ТУПИК': 'ОБЪЕЗД', 'ЗАСТРЯЛ': 'ОБЪЕЗД'}


class Navigator:
    """reset(); step(perc, st, odom, dt) → Command; obstacle_ahead(perc, st, need_m) → bool."""

    def __init__(self, calib_dir=CALIB_DATA, cfg: NavConfig = None, seed=None, clock=time.monotonic):
        self.cfg = cfg or load_config(calib_dir)
        self.rng = random.Random(seed)
        self.clock = clock                       # симуляция подставляет свои часы
        self.map = GridMap(self.cfg.cell_m)
        self.coarse = {}                         # клетки 1 м: сколько секунд здесь были
        self.started = False
        self.stats = {'объездов': 0, 'тупиков': 0, 'застреваний': 0, 'осмотров': 0}
        self.reset()

    # ---------------- служебное ----------------
    def reset(self):
        """Автомат зовёт после захвата / потери цели. Карта посещений сохраняется."""
        self.now = self.clock()
        self.odom = None
        self.phase = 'ОСМОТР' if self.started else 'СТАРТ'
        self.t_phase, self.msg = self.now, 'Ищу трубочки.'
        self.actions, self.act = [], None
        self.goal_th = None
        self.leg_from, self.leg_len = None, 0.0
        self.t_survey = self.now
        self.survey_left, self.survey_free, self.sv_wait = 0, [], None
        self.avoid = {}
        self.avoid_log = deque(maxlen=12)
        self.deadend_t = deque(maxlen=5)             # когда были тупики
        self.avoid_side = self.rng.choice((-1, 1))
        self.avoids_in_leg = 0
        self.sonar_hist = deque(maxlen=3)
        self.fwd_t, self.fwd_sonar, self.img_t, self.turn_t = 0.0, None, 0.0, 0.0
        self.path, self.last_xz = 0.0, None
        self.mapped_t = None
        self.pts = deque(maxlen=400)             # память препятствий: [wx, wz, t, подтверждена]
        self.side_cm = (NO_ECHO, NO_ECHO)        # v9: последние боковые замеры, см
        self.pending_survey = self.started       # после reset — сначала осмотреться

    def go(self, phase, msg=None):
        self.phase, self.t_phase = phase, self.now
        self.actions, self.act = [], None
        if msg:
            self.msg = msg

    def elapsed(self):
        return self.now - self.t_phase

    def note_place(self, wx, wz, w=4.0):
        """Пометить место «здесь были» (например, где не удалось взять трубочку)."""
        self.map.visit(wx, wz, w)

    def resume(self, success=True):
        """Зовёт ветка захвата по окончании. Место перед роботом — «здесь были», чтобы поиск
        поехал дальше, а не вернулся к той же трубочке. Потом автомат вызывает reset()."""
        if self.odom is not None:
            self.note_place(*self.odom.to_world(0.0, 0.5))

    # ---------------- датчики ----------------
    def _sonar(self, st):
        # HC-SR04 чаще «теряет» эхо (999, тонкие ножки, наклонные поверхности), чем врёт в
        # меньшую сторону, поэтому берём минимум двух последних замеров, а не медиану.
        self.sonar_hist.append(st.dist_cm if st.dist_cm > 0 else 999)
        return min(list(self.sonar_hist)[-2:])

    def _side(self, st):
        """v9: (левый, правый) боковой сонар, см; 999 — нет данных (эха нет / датчика нет /
        старая прошивка). 0 от Uno = «датчик не отвечает» — не препятствие."""
        if not getattr(st, 'sonars3', False):
            return NO_ECHO, NO_ECHO
        dl, dr = getattr(st, 'dist_l_cm', NO_ECHO), getattr(st, 'dist_r_cm', NO_ECHO)
        return (dl if dl > 0 else NO_ECHO), (dr if dr > 0 else NO_ECHO)

    def _side_points(self, st):
        """v9: боковые замеры → точки в память препятствий (как у переднего сонара)."""
        o, c = self.odom, self.cfg
        if o is None or abs(o.rate) >= 30:
            return
        for sgn, d in zip((-1, 1), self._side(st)):
            if d / 100 > c.side_max_m:
                continue
            a = math.radians(sgn * c.side_sonar_deg)
            rx = sgn * c.side_sonar_x + d / 100 * math.sin(a)
            rz = c.side_sonar_z + d / 100 * math.cos(a)
            p = o.to_world(rx, rz)
            self.map.mark_occ(*p, 0.2)
            self._add_point(*p, sure=True)

    def _merge_view(self, view, st):
        """v9: скан = карта зрения (если есть) + боковые сонары. → (впереди, слева, справа), м.
        Впереди сонарный скан не меряет (9.0) — это делает передний сонар (sonar)."""
        dl, dr = self._side(st)
        if dl >= NO_ECHO and dr >= NO_ECHO and not getattr(st, 'sonars3', False):
            return view                                    # старая прошивка — как в версии 7
        sl, sr = min(dl, 400) / 100, min(dr, 400) / 100
        if view is None:
            return 9.0, sl, sr
        return view[0], min(view[1], sl), min(view[2], sr)

    def _read_scan(self, perc):
        """→ (впереди, слева, справа) свободно, м, или None. Скан со смазанных кадров
        (быстро едем / поворачиваем) и старый скан не используем. Новый скан кладёт точки
        препятствий в память (self.pts): камера не видит ближе 25 см и узко, а
        память «держит» ножку стула, даже когда она ушла из кадра вбок или под камеру."""
        ob = getattr(perc, 'obstacles', None) if perc is not None else None
        if ob is None or not ob.sectors or getattr(ob, 'ok', True) is False:
            return None
        age = self.now - ob.t
        if not -0.05 <= age < self.cfg.scan_max_age:
            return None
        o = self.odom
        if abs(o.v) > self.cfg.scan_max_v or abs(o.rate) > 20:
            return None
        c = self.cfg.center_deg
        blind = set(getattr(ob, 'blind', None) or ())          # однотонная стена: «2.5» ≠ свободно
        secs = [(b, f) for b, f in ob.sectors if b not in blind]
        if not secs:
            return None
        front = [f for b, f in secs if abs(b) <= c] or [9.0]   # прямо не видно — решает HC-SR04
        left = [f for b, f in secs if b < -c]
        right = [f for b, f in secs if b > c]
        rng = getattr(ob, 'max_range', 2.5)
        moved = max(0.0, o.v) * max(0.0, age)
        if ob.t != self.mapped_t:                              # нанести скан один раз
            self.mapped_t = ob.t
            cx, cz = o.to_world(0.0, self.cfg.cam_ahead - moved)          # камера в момент съёмки
            seen = []
            for b, f in secs:
                th = o.th + math.radians(b)
                d = f / max(0.5, math.cos(math.radians(b)))    # free_m — по оси z, луч длиннее
                if f < rng - 0.1:
                    px, pz = cx + d * math.sin(th), cz + d * math.cos(th)
                    self.map.mark_occ(px, pz, 0.5)
                    self._add_point(px, pz)
                self.map.clear_ray(cx, cz, th, min(d, rng - 0.1))
                seen.append((b, d))
            self._forget_seen_free(cx, cz, seen)
        return (min(front) - moved, (min(left) if left else rng) - moved, (min(right) if right else rng) - moved)

    def _add_point(self, px, pz, sure=False):
        """Дальняя точка карты зрения (> 0.65 м) верна, только если её подтвердил другой скан
        (в 20 см от неё): одиночный выброс карты глубины не должен срывать подъезд к трубочке.
        Вблизи хватает одного скана — там цена ошибки выше."""
        if not sure:
            for q in self.pts:
                if q[2] < self.now - 0.05 and abs(q[0] - px) < 0.2 and abs(q[1] - pz) < 0.2:
                    q[3] = sure = True
        self.pts.append([px, pz, self.now, sure])

    def _forget_seen_free(self, cx, cz, seen):
        """Точки, на месте которых камера сейчас видит свободно (человек ушёл), — забыть."""
        o, keep = self.odom, deque(maxlen=self.pts.maxlen)
        for q in self.pts:
            px, pz, t = q[0], q[1], q[2]
            if self.now - t > self.cfg.mem_s:
                continue
            if t < self.now:
                dx, dz = px - cx, pz - cz
                b = math.degrees(wrap(math.atan2(dx, dz) - o.th))
                d = math.hypot(dx, dz)
                if d > 0.3 and any(abs(b - sb) <= 3 and d < sd - 0.15 for sb, sd in seen):
                    continue
            keep.append(q)
        self.pts = keep

    def _corridor(self):
        """Память препятствий в системе робота. → (впереди в коридоре корпуса — м от центра,
        зазор слева, зазор справа — м от борта; 9 — ничего)."""
        o, c = self.odom, self.cfg
        hw = c.body_half_w + c.margin
        front, gl, gr = 9.0, 9.0, 9.0
        for px, pz, t, sure in self.pts:
            if self.now - t > c.mem_s:
                continue
            rx, rz = o.to_robot(px, pz)
            if rz <= 0.0 or rz > 1.5 or (not sure and rz > 0.65):   # вблизи верим и одному скану
                continue
            if abs(rx) < hw:
                front = min(front, rz)
            elif rz < 0.8:
                gap = abs(rx) - c.body_half_w
                if rx < 0:
                    gl = min(gl, gap)
                else:
                    gr = min(gr, gap)
        return front, gl, gr

    def _back_blocked(self):
        """Сзади датчиков нет, но память помнит, что мы проехали: не пятиться на ножку."""
        o, c = self.odom, self.cfg
        for px, pz, t, sure in self.pts:
            if sure and self.now - t < c.mem_s * 2:
                rx, rz = o.to_robot(px, pz)
                if -c.body_front - 0.12 < rz < 0 and abs(rx) < c.body_half_w + 0.03:
                    return True
        return False

    def obstacle_ahead(self, perc, st, need_m):
        """Есть ли препятствие на пути корпуса, если проехать прямо ещё need_m (м, путь центра
        робота): ближе need_m к переднему краю. Источники: флаг Uno, HC-SR04, память препятствий.
        Работает и когда step() не вызывается (рулит захват): одометрия — общая с автоматом."""
        self.now = self.clock()
        if st.status & ST_OBSTACLE:
            return True
        if 0 < st.dist_cm < 999 and st.dist_cm / 100 < need_m:
            return True
        if self.odom is not None:
            self._side_points(st)                              # v9: боковые сонары — в память
            self._read_scan(perc)                              # свежий скан — в память (с подтверждением)
            return self._corridor()[0] - self.cfg.body_front < need_m
        return False

    # ---------------- манёвры ----------------
    def _run_actions(self, sonar):
        """Очередь: ('turn', θ) / ('back', м) / ('fwd', м) / ('wait', с). → (vl, vr) или None."""
        o, c = self.odom, self.cfg
        while self.actions:
            a = self.actions[0]
            if self.act is None:
                self.act = {'t0': self.now, 'xz': (o.x, o.z), 'th': o.th}
            t = self.now - self.act['t0']
            r = None
            if t < 8.0:                                        # защита от «вечного» действия
                if a[0] == 'turn':
                    r = turn_to(o, a[1], c.turn, c.turn_slow)
                elif a[0] == 'back':
                    if not self._back_blocked():
                        r = drive_dist(o, self.act['xz'], a[1], -c.slow, self.act['th'])
                elif a[0] == 'fwd':
                    if sonar >= c.sonar_avoid_cm and self._corridor()[0] >= c.corridor_avoid_m:
                        r = drive_dist(o, self.act['xz'], a[1], c.slow, self.act['th'])
                elif a[0] == 'creep':                           # «протиснуться»: только дальномер
                    if sonar >= 22:
                        r = drive_dist(o, self.act['xz'], a[1], c.slow, self.act['th'])
                elif a[0] == 'wait':
                    r = (0, 0) if t < a[1] else None
            if r is not None:
                return r
            self.actions.pop(0)
            self.act = None
        return None

    def _steer(self, speed, th, bias_deg=0.0):
        err = math.degrees(wrap(th - self.odom.th)) + bias_deg
        k = max(-0.6 * speed, min(0.6 * speed, self.cfg.steer_kp * err))
        return speed + k, speed - k

    def _new_leg(self):
        self.leg_from = (self.odom.x, self.odom.z)
        self.leg_len = self.rng.uniform(*self.cfg.leg_m)
        self.avoids_in_leg = 0

    def _choose_heading(self, measured=None):
        """Курс: свободно (осмотр дальномерами или карта) + новизна − величина поворота."""
        o = self.odom
        best, best_th = None, wrap(o.th + math.pi)
        for i in range(12):
            th = wrap(o.th + math.radians(30 * i))
            free = self.map.free_along(o.x, o.z, th)
            if measured:
                near = [f for mth, f in measured if abs(wrap(mth - th)) < math.radians(23)]
                if near:
                    free = min(free, min(near))
            if free < 0.5:
                continue
            score = (min(free, 2.0) + 0.6 * self.map.novelty_along(o.x, o.z, th)
                     + 0.5 * self.map.far_novelty(o.x, o.z, th, self.coarse)
                     - 0.4 * abs(wrap(th - o.th)) / math.pi + self.rng.uniform(0, 0.4))
            if best is None or score > best:
                best, best_th = score, th
        return best_th

    def _start_survey(self, msg='Осматриваюсь.'):
        self.go('ОСМОТР', msg)
        self.survey_left = int(round(360 / self.cfg.survey_step_deg))
        self.survey_free, self.sv_wait = [], None
        self.t_survey = self.now
        self.stats['осмотров'] += 1

    def _start_avoid(self, msg, force_back=False):
        o = self.odom
        self.avoid_log.append((self.now, o.x, o.z))
        self.stats['объездов'] += 1
        self.avoids_in_leg += 1
        recent = [a for a in self.avoid_log if self.now - a[0] < self.cfg.deadend_window_s
                  and math.hypot(a[1] - o.x, a[2] - o.z) < self.cfg.deadend_radius_m]
        if len(recent) >= self.cfg.deadend_avoids:
            return self._start_deadend('Много объездов на одном месте — похоже на тупик.')
        self.go('ОБЪЕЗД', msg)
        self.avoid = {'phase': 'start', 'turned': 0, 'force_back': force_back}

    def _start_deadend(self, msg, turned_back=False):
        """turned_back=True — уже стоим носом туда, откуда приехали (объезд повернул на 180°):
        пятиться не надо (сзади то самое препятствие), сразу уезжаем."""
        o = self.odom
        self.stats['тупиков'] += 1
        self.deadend_t.append(self.now)
        self.avoid_log.clear()
        for dx in (-1, 0, 1):
            for dz in (-1, 0, 1):
                self.map.visit(o.x + dx * self.map.cell, o.z + dz * self.map.cell, 4.0)
        self.map.mark_occ(*o.to_world(0, 0.35), 1.5)
        if turned_back:
            self.go('ТУПИК', msg + ' Уезжаю туда, откуда приехал.')
            self.goal_th = o.th
            self.actions = [('fwd', 0.40), ('wait', 0.2)]
        else:
            self.go('ТУПИК', msg + ' Отъезжаю и разворачиваюсь.')
            self.goal_th = wrap(o.th + math.pi + math.radians(self.rng.uniform(-35, 35)))
            self.actions = [('back', 0.30), ('turn', self.goal_th), ('wait', 0.3)]

    def _start_stuck(self, msg):
        o = self.odom
        self.stats['застреваний'] += 1
        self.map.mark_occ(*o.to_world(0, 0.30), 2.0)
        self.avoid_log.append((self.now, o.x, o.z))
        self.go('ЗАСТРЯЛ', msg)
        self.avoid_side = -self.avoid_side
        self.goal_th = wrap(o.th + self.avoid_side * math.radians(self.rng.uniform(90, 150)))
        self.actions = [('back', 0.25), ('turn', self.goal_th), ('wait', 0.3)]

    # ---------------- шаг ----------------
    def step(self, perc, st, odom, dt) -> Command:
        self.now = self.clock()
        self.odom = o = odom
        if self.goal_th is None:
            self.goal_th = o.th
            self.leg_from = (o.x, o.z)
            self.leg_len = self.rng.uniform(*self.cfg.leg_m)
        if self.last_xz is not None:
            self.path += math.hypot(o.x - self.last_xz[0], o.z - self.last_xz[1])
        self.last_xz = (o.x, o.z)
        self.map.visit(o.x, o.z, dt)
        self.map.decay(1.0 - 0.006 * dt)                      # «забывание» ~ за 3 минуты
        k = (int(math.floor(o.x)), int(math.floor(o.z)))
        self.coarse[k] = self.coarse.get(k, 0.0) + dt / 10.0   # 10 с в клетке 1 м = «были»
        if self.rng.random() < dt:                            # раз в ~1 с: забывание (одометрия уплывает)
            for key in list(self.coarse):
                self.coarse[key] *= self.cfg.coarse_decay
        sonar = self._sonar(st)
        if 0 < st.dist_cm < 200 and abs(o.rate) < 30:         # в память — сырой замер (0 — датчик не отвечает, не препятствие)
            p = o.to_world(0, self.cfg.sonar_ahead + st.dist_cm / 100)
            self.map.mark_occ(*p, 0.2)
            self._add_point(*p, sure=True)
        self._side_points(st)                                 # v9: боковые сонары — в память
        view = self._merge_view(self._read_scan(perc), st)
        self.side_cm = self._side(st)
        if self.pending_survey:
            self.pending_survey = False
            self._start_survey('Осматриваюсь.')

        handler = {'СТАРТ': self.st_start, 'ОСМОТР': self.st_survey, 'ЕЗДА': self.st_drive,
                   'ОБЪЕЗД': self.st_avoid, 'ТУПИК': self.st_maneuver,
                   'ЗАСТРЯЛ': self.st_maneuver}[self.phase]
        vl, vr = handler(st, sonar, view)
        vl, vr = self._watch_stuck(vl, vr, sonar, st.status, perc, dt)
        vl = int(round(max(-100, min(100, vl))))
        vr = int(round(max(-100, min(100, vr))))
        return Command(vl, vr, None, 0.0, OUTER[self.phase], f'[{self.phase}] {self.msg}', 'run')

    def _watch_stuck(self, vl, vr, sonar, status, perc, dt):
        """Энкодеров нет: «застрял» видно по дальномеру и камере (не приближаемся, картинка
        не меняется) и по гироскопу (команда на поворот есть, а поворота нет)."""
        c, o = self.cfg, self.odom
        if self.phase in ('ЗАСТРЯЛ', 'ТУПИК', 'СТАРТ'):
            self.fwd_t = self.img_t = self.turn_t = 0.0
            return vl, vr
        dead = getattr(o, 'dead', 18.0)
        fwd = vl > dead and vr > dead and not status & ST_OBSTACLE
        ic = getattr(perc, 'image_change', None) if perc is not None else None
        if fwd and ic is not None:                             # камера есть — верим ей (дальномер на
            self.fwd_t = 0.0                                   # ходу вдоль стены тоже «не меняется»)
            if ic < STUCK_IMAGE_DIFF:
                self.img_t += dt
                if self.img_t > c.stuck_image_s:
                    self._start_stuck('Еду, а картинка камеры не меняется — упёрся. Отъезжаю.')
                    return 0, 0
            else:
                self.img_t = 0.0
        elif fwd:                                              # камеры нет — по дальномеру
            if self.fwd_t == 0.0 or sonar >= 300:
                self.fwd_sonar = sonar
            self.fwd_t += dt
            expect = self.fwd_t * (o.side(vl) + o.side(vr)) / 2 * 100          # см
            if (self.fwd_t > c.stuck_s and sonar < 300 and self.fwd_sonar < 300
                    and abs(sonar - self.fwd_sonar) < 4 and expect > 20):
                self._start_stuck('Колёса крутятся, а дальномер не меняется — упёрся. Отъезжаю.')
                return 0, 0
            if self.fwd_t > c.stuck_s:
                self.fwd_t, self.fwd_sonar = dt, sonar
        else:
            self.fwd_t = self.img_t = 0.0
        if vl * vr < 0 and min(abs(vl), abs(vr)) > dead:
            self.turn_t += dt
            if self.turn_t > c.turn_stuck_s and abs(o.rate) < 8:
                self._start_stuck('Поворачиваю, а гироскоп не видит поворота — зацепился. Отъезжаю.')
                return 0, 0
            if abs(o.rate) >= 8:
                self.turn_t = 0.0
        else:
            self.turn_t = 0.0
        return vl, vr

    # ---------- СТАРТ ----------
    def st_start(self, st, sonar, view):
        if self.elapsed() < 1.0:
            self.msg = 'Стою 1 с — гироскоп запоминает дрейф.'
            return 0, 0
        self.started = True
        self._start_survey('Осматриваю аудиторию.')
        return 0, 0

    # ---------- ОСМОТР ----------
    def st_survey(self, st, sonar, view):
        r = self._run_actions(sonar)
        if r:
            return r
        if self.sv_wait is None:
            self.sv_wait = self.now
        stood = self.now - self.sv_wait
        if view is None and stood < 0.8:                       # ждём свежий скан на стоянке
            return 0, 0
        if stood < 0.4:                                        # даём камере увидеть трубочку
            return 0, 0
        self.sv_wait = None
        o = self.odom
        free = view[0] if view else 2.0
        if sonar < 999:
            free = min(free, sonar / 100)
        self.survey_free.append((o.th, free))
        self.survey_left -= 1
        if self.survey_left > 0:
            self.actions = [('turn', wrap(o.th + math.radians(self.cfg.survey_step_deg)))]
            self.msg = f'Осмотр: {len(self.survey_free)}/{len(self.survey_free) + self.survey_left}.'
            return 0, 0
        self.goal_th = self._choose_heading(self.survey_free)
        self.go('ЕЗДА', 'Осмотр окончен — еду туда, где свободно и ещё не был.')
        self.actions = [('turn', self.goal_th)]
        self._new_leg()
        self.t_survey = self.now
        return 0, 0

    # ---------- ЕЗДА ----------
    def st_drive(self, st, sonar, view):
        c, o = self.cfg, self.odom
        r = self._run_actions(sonar)
        if r:
            if self.actions and self.actions[0][0] in ('turn', 'wait'):
                return r
            if sonar >= c.sonar_avoid_cm and self._corridor()[0] >= c.corridor_avoid_m:
                return r
            self.actions, self.act = [], None
        front, left, right = view if view else (9.0, 9.0, 9.0)
        cf, gap_l, gap_r = self._corridor()
        if st.status & ST_OBSTACLE or sonar < c.sonar_avoid_cm:
            self._start_avoid(f'Препятствие {sonar} см (дальномер). Объезжаю.',
                              sonar < c.sonar_back_cm or bool(st.status & ST_OBSTACLE))
            return 0, 0
        sl, sr = self.side_cm                                  # v9: боковой сонар совсем близко
        if min(sl, sr) < c.side_avoid_cm:
            self._start_avoid(f"Препятствие {min(sl, sr)} см {'слева' if sl < sr else 'справа'} "
                              f"(боковой дальномер). Объезжаю.")
            return 0, 0
        if cf < c.corridor_avoid_m:                            # память препятствий + дальномер
            self._start_avoid(f'Препятствие в {cf * 100:.0f} см на пути корпуса. Объезжаю.')
            return 0, 0
        if self.now - self.t_survey > c.survey_every_s and self.path > 1.0:
            self._start_survey()
            return 0, 0
        if math.hypot(o.x - self.leg_from[0], o.z - self.leg_from[1]) > self.leg_len:
            self.goal_th = self._choose_heading()
            self._new_leg()
        if abs(wrap(self.goal_th - o.th)) > math.radians(35):
            self.actions = [('turn', self.goal_th)]
            return 0, 0
        slow = sonar < c.sonar_slow_cm or front < c.view_slow_m or cf < c.corridor_slow_m
        speed = c.slow if slow else c.cruise
        bias = 0.0                                             # отруливаем от боковых препятствий
        sm = c.side_sonar_m if self.side_cm != (NO_ECHO, NO_ECHO) else c.side_m
        if left < sm:
            bias += 15 * (sm - left) / sm + 5
        if right < sm:
            bias -= 15 * (sm - right) / sm + 5
        if gap_l < c.side_gap_m:
            bias += 25 * (c.side_gap_m - gap_l) / c.side_gap_m + 5
        if gap_r < c.side_gap_m:
            bias -= 25 * (c.side_gap_m - gap_r) / c.side_gap_m + 5
        self.msg = 'Ищу трубочки.'
        return self._steer(speed, self.goal_th, bias)

    # ---------- ОБЪЕЗД ----------
    def st_avoid(self, st, sonar, view):
        c, o, a = self.cfg, self.odom, self.avoid
        r = self._run_actions(sonar)
        if r:
            return r
        ph = a['phase']
        if ph == 'start':
            back = c.back_m if (a.get('force_back') or sonar < c.sonar_back_cm) else 0
            self.actions = ([('back', back)] if back else []) + [('wait', 0.3)]
            a.update(phase='look', t=self.now, start_th=o.th)
        elif ph == 'look':                                     # скан на стоянке: где свободнее
            if view is None and self.now - a['t'] < 0.8:
                return 0, 0
            side = None
            if view is not None and abs(view[1] - view[2]) > 0.15:
                side = 1 if view[2] > view[1] else -1
            if side is None:                                   # по памяти: где ближе к борту
                _, gl, gr = self._corridor()
                if min(gl, gr) < 0.3 and abs(gl - gr) > 0.1:
                    side = 1 if gr > gl else -1
            if side is None:                                   # по карте
                fl = self.map.free_along(o.x, o.z, wrap(o.th - math.radians(60)))
                fr = self.map.free_along(o.x, o.z, wrap(o.th + math.radians(60)))
                if abs(fl - fr) > 0.3:
                    side = 1 if fr > fl else -1
            self.avoid_side = side if side is not None else self.avoid_side   # без «качелей»
            a['phase'] = 'turn'
        elif ph == 'turn':
            if a['turned'] >= 180:
                if any(self.now - t < 40 for t in self.deadend_t) and a.get('seen'):
                    th, free = max(a['seen'], key=lambda q: q[1])          # ТЕСНО: лучший из осмотренных
                    if free >= 0.30:
                        self.stats['тупиков'] += 1
                        self.deadend_t.append(self.now)
                        self.go('ТУПИК', f'Тесно со всех сторон — протискиваюсь туда, где {free * 100:.0f} см.')
                        self.goal_th = th
                        self.actions = [('turn', th), ('creep', 0.35), ('wait', 0.2)]
                        return 0, 0
                self._start_deadend('Повернул на 180°, а прохода нет.', turned_back=True)
                return 0, 0
            a['turned'] += 30
            self.actions = [('turn', wrap(a['start_th'] + self.avoid_side * math.radians(a['turned']))),
                            ('wait', 0.35)]
            self.msg = f"Объезд: {'вправо' if self.avoid_side > 0 else 'влево'} на {a['turned']}°."
            a['phase'] = 'check'
            a['t'] = None
        elif ph == 'check':
            if a['t'] is None:
                a['t'] = self.now
            if view is None and self.now - a['t'] < 0.4:       # подождать свежий скан
                return 0, 0
            free_now = min(sonar / 100 - c.body_front + c.sonar_ahead, self._corridor()[0] - c.body_front,
                           view[0] + c.cam_ahead - c.body_front if view else 9.0)
            a.setdefault('seen', []).append((o.th, free_now))
            extra = 0.15 if a['turned'] < 150 else 0.0         # почти развернулись — назад, как приехали
            clear = (sonar > c.sonar_avoid_cm + 100 * extra and (view is None or view[0] > c.view_avoid_m + extra)
                     and self._corridor()[0] > c.corridor_avoid_m + extra
                     and min(self.side_cm) >= c.side_avoid_cm)              # v9: и сбоку не впритык
            if not clear:
                a['phase'] = 'turn'
                return 0, 0
            keep_new = self.avoids_in_leg >= 2 or a['turned'] > 60
            self.goal_th = o.th if keep_new else a['start_th']
            if keep_new:
                self._new_leg()
            self.go('ЕЗДА', 'Проход свободен — объезжаю.')
            self.actions = [('fwd', 0.35)]
        return 0, 0

    # ---------- ТУПИК / ЗАСТРЯЛ ----------
    def st_maneuver(self, st, sonar, view):
        r = self._run_actions(sonar)
        if r:
            return r
        self._new_leg()
        self.go('ЕЗДА', 'Выбрался, еду дальше.')
        return 0, 0
