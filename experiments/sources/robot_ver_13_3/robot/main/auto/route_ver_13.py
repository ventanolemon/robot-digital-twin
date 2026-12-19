#!/usr/bin/env python3
"""
route_ver_13.py — езда по заданному маршруту (комплекс 13). Маршрут — calib/data/route.json.

Если файла route.json нет, авто-режим ищет как раньше (свободный поиск nav_ver_13.Navigator).
Если есть — подрежим «Поиск» идёт по маршруту из отрезков, а этот модуль подменяет навигатор
для автомата auto_mode_ver_13 (те же методы step / reset / obstacle_ahead).

Система координат — от точки, где дана команда «Пуск»: x вправо, z вперёд, метры; курс 0 — вперёд.

Пример (весь файл — см. calib/data/route_example_test_route.json):
{
  "targets": 1,                 сколько целей собрать (0 — пока не кончится маршрут)
  "search_everywhere": false,   true — ловить цели на всём маршруте, false — только на отрезках "search"
  "speed_m_s": 0.20,            скорость на прямых (не больше 0,3 м/с по требованиям)
  "avoid_cm": 35,               препятствие ближе — стоп (дальше — по "on_obstacle" отрезка)
  "wait_s": 2.0,                сколько ждать, что препятствие уберут, прежде чем объезжать
  "back_m": 0.15,               объезд: сначала отъехать назад (место для поворота) …
  "detour_m": 0.30,             … потом вбок на столько …
  "pass_m": 0.60,               … и проехать вперёд на столько, потом вернуться на линию
  "max_detours": 4,             сколько попыток объезда на отрезке (повторная — ещё дальше вбок;
                                если вбок не пройти — с другой стороны), потом стоять
  "drop_xz": [0.4, 5.6],        куда класть цель (x, z от старта, м); null — см. "place" в auto.json
  "return": "route",            "route" — назад по маршруту, "direct" — напрямую к старту
  "legs": [
    {"name": "Прямой участок", "fwd": 2.0},
    {"name": "Коридор: поворот", "turn_left": 90},
    {"name": "Препятствия", "fwd": 1.2, "on_obstacle": "detour", "side": "right"},
    {"name": "Внезапное препятствие", "fwd": 1.0, "on_obstacle": "stop"},
    {"name": "Зона задания", "search": 15, "sweep": 120}
  ]
}
Отрезки:
  "fwd": м          — прямо по линии маршрута; уводит в сторону — подруливает к линии (до 35°)
  "turn_left"/"turn_right": градусы — поворот на месте относительно курса маршрута
  "search": с, "sweep": градусы — стоять и осматриваться поворотами по 30° в секторе sweep
  "on_obstacle": "stop" (стоять, пока не уберут) | "wait" (= stop) | "detour" (подождать wait_s и объехать)
  "side": "left" | "right" — с какой стороны объезжать (по умолчанию "left")
  "speed_m_s"      — скорость этого отрезка
"""
import json
import math
import os
import time

from robot_common_ver_13 import LEGACY_DEAD, LEGACY_K, ST_OBSTACLE, Command, wrap
from nav_ver_13 import drive_dist, turn_to

ROUTE_FILE = 'route.json'
DEFAULTS = {'targets': 0, 'search_everywhere': False, 'speed_m_s': 0.20, 'slow_m_s': 0.12,
            'avoid_cm': 35, 'wait_s': 2.0, 'back_m': 0.15, 'detour_m': 0.30, 'pass_m': 0.60, 'max_detours': 4,
            'drop_xz': None,
            'return': 'route', 'line_k': 2.5, 'max_steer_deg': 35.0, 'home_tol_m': 0.20}


def pct_from_m_s(v):
    """м/с → «старые» проценты nav/grasp (главная программа переводит их в % скорости ПИД)."""
    return 0.0 if v <= 0 else min(100.0, v / LEGACY_K + LEGACY_DEAD)


def load_route(calib_dir):
    """→ dict маршрута или None (файла нет). Ошибка в файле — исключение с понятным текстом."""
    p = os.path.join(calib_dir, ROUTE_FILE)
    if not os.path.exists(p):
        return None
    with open(p, encoding='utf-8') as f:
        try:
            d = json.load(f)
        except ValueError as e:
            raise ValueError(f'{p}: ошибка JSON — {e}')
    r = dict(DEFAULTS)
    r.update(d)
    legs = r.get('legs') or []
    if not legs:
        raise ValueError(f'{p}: нет отрезков "legs"')
    for i, lg in enumerate(legs):
        if not any(k in lg for k in ('fwd', 'turn_left', 'turn_right', 'search')):
            raise ValueError(f'{p}: отрезок {i + 1} ({lg.get("name", "")}): нужен fwd, turn_left, turn_right или search')
    return r


def plan_points(route):
    """Плановые точки: [(x, z, курс)] в начале каждого отрезка и после последнего."""
    x = z = th = 0.0
    pts = [(x, z, th)]
    for lg in route['legs']:
        if 'fwd' in lg:
            d = float(lg['fwd'])
            x, z = x + d * math.sin(th), z + d * math.cos(th)
        elif 'turn_left' in lg:
            th = wrap(th - math.radians(float(lg['turn_left'])))
        elif 'turn_right' in lg:
            th = wrap(th + math.radians(float(lg['turn_right'])))
        pts.append((x, z, th))
    return pts


def reversed_route(route, from_xz=None):
    """Маршрут «назад»: разворот на 180° и отрезки в обратном порядке (повороты — в другую сторону).
    Отрезки "search" выбрасываются. from_xz — где робот сейчас (для отчёта)."""
    legs = [{'name': 'Разворот назад', 'turn_left': 180}]
    for lg in reversed(route['legs']):
        if 'fwd' in lg:
            legs.append(dict(lg, name=f"Назад: {lg.get('name', '')}"))
        elif 'turn_left' in lg:
            legs.append({'name': f"Назад: {lg.get('name', '')}", 'turn_right': lg['turn_left']})
        elif 'turn_right' in lg:
            legs.append({'name': f"Назад: {lg.get('name', '')}", 'turn_left': lg['turn_right']})
    r = dict(route)
    r['legs'] = legs
    r['targets'] = 0
    r['search_everywhere'] = False
    return r


class RouteRunner:
    """Навигатор «по маршруту» для auto_mode_ver_13.AutoMode.

    Снаружи: step(perc, st, odom, dt) → Command('ПОИСК'|'ОБЪЕЗД'); reset() — после захвата
    (маршрут НЕ начинается заново); obstacle_ahead(perc, st, need_m); targets_allowed;
    finished (маршрут пройден); leg_name. origin — плановая точка/курс начала (по умолчанию старт)."""

    def __init__(self, route, origin=(0.0, 0.0, 0.0), clock=time.monotonic):
        self.route = route
        self.clock = clock
        self.ox, self.oz, self.oth = origin
        self.restart()

    # ---------- служебное ----------
    def restart(self, origin=None):
        if origin is not None:
            self.ox, self.oz, self.oth = origin
        self.i = 0
        self.finished = False
        self.odom = None
        self.pts = self._plan()
        self._enter_leg()

    def _plan(self):
        c, s = math.cos(self.oth), math.sin(self.oth)
        out = []
        for x, z, th in plan_points(self.route):
            out.append((self.ox + x * c + z * s, self.oz - x * s + z * c, wrap(th + self.oth)))
        return out

    def _enter_leg(self):
        self.actions, self.act = [], None
        self.t_leg = self.clock()
        self.blocked_since = None
        self.detours = 0
        self.flip = False
        self.scan_i = 0
        self.msg = ''

    @property
    def leg(self):
        return self.route['legs'][self.i] if self.i < len(self.route['legs']) else None

    @property
    def leg_name(self):
        lg = self.leg
        return f"{self.i + 1}/{len(self.route['legs'])} {lg.get('name', '')}" if lg else 'маршрут пройден'

    @property
    def targets_allowed(self):
        lg = self.leg
        return bool(self.route.get('search_everywhere')) or (lg is not None and 'search' in lg)

    def reset(self):
        """После захвата/потери цели: продолжить текущий отрезок (действия манёвра сбросить)."""
        self.actions, self.act = [], None
        self.blocked_since = None

    def resume(self, success=True):
        pass

    def next_leg(self):
        self.i += 1
        if self.i >= len(self.route['legs']):
            self.finished = True
        self._enter_leg()

    # ---------- датчики ----------
    def _sonar(self, st):
        return st.dist_cm if 0 < st.dist_cm < 999 else 999

    def obstacle_ahead(self, perc, st, need_m):
        if st.status & ST_OBSTACLE:
            return True
        d = self._sonar(st)
        return d < 999 and d / 100 < need_m

    # ---------- действия (поворот / вперёд / ждать) ----------
    def _run_actions(self, st, speed):
        o = self.odom
        while self.actions:
            a = self.actions[0]
            if self.act is None:
                self.act = {'t0': self.clock(), 'xz': (o.x, o.z)}
            t = self.clock() - self.act['t0']
            r = None
            if t < 10.0:
                if a[0] == 'turn':
                    r = turn_to(o, a[1])
                elif a[0] == 'fwd':
                    if self._sonar(st) >= self.route['avoid_cm']:
                        r = drive_dist(o, self.act['xz'], a[1], speed, a[2])
                    else:
                        self.actions, self.act = [], None
                        return None, 'blocked_side' if a[3:] == ('side',) else 'blocked'
                elif a[0] == 'back':                       # отъехать назад перед объездом
                    r = drive_dist(o, self.act['xz'], a[1], -speed, None)
                elif a[0] == 'wait':
                    r = (0, 0) if t < a[1] else None
            if r is not None:
                return r, 'run'
            self.actions.pop(0)
            self.act = None
        return None, 'done'

    # ---------- шаг ----------
    def step(self, perc, st, odom, dt) -> Command:
        self.odom = odom
        if self.finished:
            return Command(0, 0, None, 0, 'ПОИСК', 'Маршрут пройден.', 'run')
        lg = self.leg
        speed = pct_from_m_s(float(lg.get('speed_m_s', self.route['speed_m_s'])))
        slow = pct_from_m_s(self.route['slow_m_s'])
        x0, z0, th0 = self.pts[self.i]
        x1, z1, th1 = self.pts[self.i + 1]
        name = lg.get('name', f'отрезок {self.i + 1}')

        if self.actions:                                       # идёт манёвр (объезд / осмотр)
            r, how = self._run_actions(st, slow)
            if how == 'run':
                return self._cmd(*r, 'ОБЪЕЗД' if 'search' not in lg else 'ПОИСК')
            if how in ('blocked', 'blocked_side'):
                self.blocked_since = self.clock()
                if how == 'blocked_side':                      # сбоку не пройти — следующая попытка с другой стороны
                    self.flip = not self.flip
                return self._cmd(0, 0, 'ОБЪЕЗД', f'{name}: при объезде снова препятствие — жду.')

        if 'turn_left' in lg or 'turn_right' in lg:
            r = turn_to(odom, th1)
            if r is None:
                self.next_leg()
                return self._cmd(0, 0, 'ПОИСК', f'{name}: повернул.')
            return self._cmd(*r, 'ПОИСК', f'{name}: поворачиваю.')

        if 'search' in lg:
            dur = float(lg['search'])
            sweep = float(lg.get('sweep', 120))
            if self.clock() - self.t_leg > dur:
                self.next_leg()
                return self._cmd(0, 0, 'ПОИСК', f'{name}: осмотр окончен, целей не нашёл.')
            n = max(1, int(sweep // 30))
            offs = [0.0] + [math.radians(-sweep / 2 + k * sweep / n) for k in range(n + 1)]
            th = wrap(th0 + offs[self.scan_i % len(offs)])
            self.scan_i += 1
            self.actions = [('turn', th), ('wait', 0.7)]
            return self._cmd(0, 0, 'ПОИСК', f'{name}: осматриваюсь (осталось {dur - (self.clock() - self.t_leg):.0f} с).')

        # --- прямой отрезок: по линии (x0, z0) → (x1, z1) ---
        L = math.hypot(x1 - x0, z1 - z0)
        ux, uz = (x1 - x0) / max(L, 1e-6), (z1 - z0) / max(L, 1e-6)
        s = (odom.x - x0) * ux + (odom.z - z0) * uz           # пройдено вдоль линии
        e = (odom.x - x0) * uz - (odom.z - z0) * ux           # поперёк: + — правее линии
        if s >= L:
            self.next_leg()
            return self._cmd(0, 0, 'ПОИСК', f'{name}: проехал {L:.2f} м.')
        if self.obstacle_ahead(perc, st, self.route['avoid_cm'] / 100):
            now = self.clock()
            if self.blocked_since is None:
                self.blocked_since = now
            mode = lg.get('on_obstacle', 'wait')
            waited = now - self.blocked_since
            if mode == 'detour' and waited >= self.route['wait_s'] and self.detours < self.route['max_detours']:
                side = -1 if lg.get('side', 'left') == 'left' else 1
                if self.flip:
                    side = -side                               # с заданной стороны не пройти — с другой
                self.detours += 1                              # повторная попытка — ещё дальше в ту же сторону
                hd = math.atan2(ux, uz)
                self.actions = [('back', self.route['back_m']),          # место для разворота
                                ('turn', wrap(hd + side * math.pi / 2)),
                                ('fwd', self.route['detour_m'], wrap(hd + side * math.pi / 2), 'side'),
                                ('turn', hd), ('fwd', self.route['pass_m'], hd)]
                return self._cmd(0, 0, 'ОБЪЕЗД', f"{name}: препятствие {self._sonar(st)} см — объезжаю "
                                 f"{'слева' if side < 0 else 'справа'}.")
            return self._cmd(0, 0, 'ОБЪЕЗД', f'{name}: препятствие {self._sonar(st)} см — стою ({waited:.0f} с).')
        self.blocked_since = None
        hd = math.atan2(ux, uz)
        steer = max(-self.route['max_steer_deg'], min(self.route['max_steer_deg'],
                                                       math.degrees(math.atan(self.route['line_k'] * e))))
        want = wrap(hd - math.radians(steer))
        err = math.degrees(wrap(want - odom.th))
        if abs(err) > 30:
            r = turn_to(odom, want)
            return self._cmd(*(r or (0, 0)), 'ПОИСК', f'{name}: доворачиваю на линию маршрута.')
        v = slow if L - s < 0.25 else speed
        k = max(-0.6 * v, min(0.6 * v, 0.8 * err))
        return self._cmd(v + k, v - k, 'ПОИСК', f'{name}: {s:.2f} из {L:.2f} м, от линии {e * 100:+.0f} см.')

    def _cmd(self, vl, vr, state, msg=None):
        if msg:
            self.msg = msg
        return Command(int(round(vl)), int(round(vr)), None, 0.0, state, f'[маршрут {self.leg_name}] {self.msg}', 'run')


class GoTo:
    """Доехать до точки (x, z) от старта: поворот на точку, езда с подруливанием, стоп у препятствия.
    stop_at — остановиться, не доезжая столько (м). step(st, odom) → (vl, vr, msg, done)."""

    def __init__(self, x, z, stop_at=0.0, speed_m_s=0.15, avoid_cm=25, clock=time.monotonic):
        self.x, self.z, self.stop_at = x, z, stop_at
        self.speed = pct_from_m_s(speed_m_s)
        self.avoid_cm = avoid_cm
        self.clock = clock
        self.t0 = clock()

    def step(self, st, odom):
        dx, dz = self.x - odom.x, self.z - odom.z
        d = math.hypot(dx, dz)
        if d <= max(0.03, self.stop_at):
            return 0, 0, 'на месте', True
        th = math.atan2(dx, dz)
        err = math.degrees(wrap(th - odom.th))
        if abs(err) > 20 and d > 0.08:
            r = turn_to(odom, th)
            return (*(r or (0, 0)), f'поворачиваю на точку ({d:.2f} м)', False)
        sonar = st.dist_cm if 0 < st.dist_cm < 999 else 999
        if st.status & ST_OBSTACLE or sonar < self.avoid_cm:
            return 0, 0, f'препятствие {sonar} см — жду', False
        v = self.speed if d > 0.3 else max(pct_from_m_s(0.06), self.speed * 0.6)
        k = max(-0.6 * v, min(0.6 * v, 0.8 * err))
        return v + k, v - k, f'еду к точке: {d:.2f} м', False
