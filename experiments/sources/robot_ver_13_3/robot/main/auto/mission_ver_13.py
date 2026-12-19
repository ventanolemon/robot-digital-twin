#!/usr/bin/env python3
"""
mission_ver_13.py — ПОДРЕЖИМЫ авто-режима (комплекс 13): оркестратор по таблицам А.1 и А.2.

Авто-режим (клавиша 2) всегда находится в одном из подрежимов, он пишется на экране:

  Ожидание          — колёса стоят, рука в исходной позе, гироскоп меряет смещение нуля (bias_s, 10 с);
                      ждёт команду «Пуск».
  Поиск             — едет по маршруту (calib/data/route.json) или ищет свободно (nav_ver_13), ищет цели.
  Сбор              — подъезжает к цели, берёт её и размещает (этапы ПОДХОД…РАЗМЕЩЕНИЕ auto_mode_ver_13).
  Возврат           — едет в зону старта (назад по маршруту или напрямую).
  Аварийный останов — колёса стоят; выйти — командой «Пуск» (→ Ожидание).

Переходы (таблица А.2):
  T-01 Ожидание → Поиск            команда «Пуск» (после замера смещения гироскопа)
  T-02 Поиск → Сбор                найдена цель (автомат перешёл в ПОДХОД/ЦЕЛЬ)
  T-03 Сбор → Поиск                цель размещена / потеряна, обследование продолжается
  T-04 Поиск, Сбор → Возврат       «Завершение задания»: маршрут пройден, собрано targets целей
                                   или (размещение 'hold') цель уже в захвате — класть некуда
  T-05 Поиск, Сбор → Возврат       заряд АКБ ≤ 20 % дольше 5 с
  T-06 Поиск, Сбор → Возврат       команда «Возврат»
  T-07 Возврат → Ожидание          зона старта достигнута (+ отчёт)
  T-08 Поиск, Сбор, Возврат → Аварийный останов   препятствие ближе порога (флаг Uno)
  T-09 (граница рабочей области)   не используется: границы — стенки поля
  T-10 … → Аварийный останов       отказ: нет связи с Uno, камера, гироскоп, сонар, энкодеры, АКБ ≤ 5 %
  T-11 … → Аварийный останов       команда «Остановка»
  T-12 Аварийный останов → Ожидание  команда «Пуск»

Настройки — calib/data/auto.json (всё необязательно, см. DEFAULTS).
"""
import json
import math
import os
import time

from robot_common_ver_13 import (HOME, ST_NO_CMD, ST_OBSTACLE, ST_SONAR_ERR, TRAVEL_POSE, GRIP_OPEN,
                                 Command)

SUB_WAIT, SUB_SEARCH, SUB_COLLECT, SUB_RETURN, SUB_ESTOP = (
    'Ожидание', 'Поиск', 'Сбор', 'Возврат', 'Аварийный останов')
COLLECT_STAGES = ('ПОДХОД', 'ЦЕЛЬ', 'ПОДЪЕЗД', 'ЗАХВАТ', 'ПРОВЕРКА', 'ГОТОВО', 'РАЗМЕЩЕНИЕ', 'ОТХОД', 'ОТПУСК')

DEFAULTS = {
    'bias_s': 10.0,                   # с — замер смещения нуля гироскопа в «Ожидании» (LOG-206)
    'require_sonars': True,           # без сонаров (USE_SONARS = false) «Пуск» не принимается
    'stop_search_return_cm': 15,      # порог остановки по центральному сонару в «Поиске»/«Возврате»
    'stop_collect_cm': 5,             # … в «Сборе»
    'stop_side_cm': 10,               # порог боковых сонаров (в «Сборе» — как центральный)
    'v_search_max_m_s': 0.30,         # ограничение скорости в «Поиске»/«Возврате»
    'v_collect_max_m_s': 0.10,        # … в «Сборе»
    'turn_max_dps': 90.0,             # ограничение скорости разворота
    'place': 'auto',                  # 'auto' | 'hold' | 'pose' | 'zone' (auto: zone, если в маршруте
                                      # есть drop_xz; pose, если обучена поза U; иначе hold)
    'home_tol_m': 0.20,               # ближе к точке старта — «Зона старта достигнута»
    'fault_cameras': True,            # отказ камеры (нет кадров 1 с) → Аварийный останов
    'fault_imu': True,                # гироскоп был и пропал → Аварийный останов
    'fault_encoders': True,           # энкодеры борта не подтверждают движение 2 с → Аварийный останов
    'fault_sonar': True,              # сонар не отвечает → Аварийный останов
    'battery_return': True,           # ≤ 20 % → Возврат; ≤ 5 % → Аварийный останов
    'pad_takeover': False,            # true — перехват стиком пульта в Поиске/Сборе/Возврате
                                      # (по маршруту ручное управление после «Старт» запрещено)
    # 13_2: какие зрение и захват брать, если не заданы ключами --vision / --grasp главной программы
    'vision': '',                     # '' — vision_color_floor_ver_13; 'vision_object_ver_13' — предмет по пропорциям
    'grasp': 'taught',                # 'taught' — по обученной позе (G, трубочки); 'calc' — по расчёту (IK)
}


def load_auto_cfg(calib_dir):
    cfg = dict(DEFAULTS)
    p = os.path.join(calib_dir or '', 'auto.json')
    if os.path.exists(p):
        with open(p, encoding='utf-8') as f:
            d = json.load(f)
        for k, v in d.items():
            if k in cfg:
                cfg[k] = type(cfg[k])(v) if not isinstance(cfg[k], str) else str(v)
    return cfg


def limit_speeds(vl, vr, vmax_m_s, track_m, v_max, w_max_dps):
    """Ограничить команду бортов (% скорости) по поступательной (м/с) и угловой (°/с) скорости.
    Пропорционально, чтобы форма движения (дуга, разворот) не менялась."""
    if not vmax_m_s or (vl == 0 and vr == 0):
        return vl, vr
    l, r = vl / 100 * vmax_m_s, vr / 100 * vmax_m_s
    v = abs(l + r) / 2
    w = abs(l - r) / max(track_m, 0.05)                 # рад/с
    k = 1.0
    if v > v_max:
        k = min(k, v_max / v)
    if math.degrees(w) > w_max_dps:
        k = min(k, w_max_dps / math.degrees(w))
    return vl * k, vr * k


class Mission:
    """Оркестратор подрежимов поверх AutoMode.

    command('пуск'|'остановка'|'возврат') → текст подтверждения.
    step(st, dt, tlm_ok, battery) → Command (vl, vr — «старые» проценты nav/grasp; arm).
    sub — подрежим; stage — этап внутри; stop_reason; events() — события для журнала."""

    def __init__(self, auto, cfg, route=None, free_nav=None, clock=time.monotonic):
        self.auto, self.cfg, self.route, self.free_nav = auto, cfg, route, free_nav
        self.clock = clock
        self.runner = None
        if route is not None:
            from route_ver_13 import RouteRunner
            self.runner = RouteRunner(route, clock=clock)
        place = cfg['place']
        if place == 'auto':
            if route is not None and route.get('drop_xz'):
                place = 'zone'
            elif auto.grasp is not None and auto.grasp.calib.place_pose:
                place = 'pose'
            else:
                place = 'hold'
        auto.place_mode = place
        auto.drop_xz = tuple(route['drop_xz']) if route is not None and route.get('drop_xz') else None
        self._events = []
        self.sub = SUB_WAIT
        self.stage = ''
        self.msg = ''
        self.stop_reason = ''
        self.t_task0 = None
        self.task_time = 0.0
        self.last_vl = self.last_vr = 0.0
        self.start_ok = {}
        self.enc_bad_since = None
        self.ret = None
        self.enter_wait('Авто: Ожидание. «Пуск» — клавиша 2, START на пульте или команда «Пуск».')

    # ---------------- служебное ----------------
    def events(self):
        e, self._events = self._events, []
        return e

    def _event(self, text):
        self._events.append(text)

    def _set_sub(self, sub, why=''):
        if sub != self.sub:
            self._event(f'подрежим: {self.sub} → {sub}' + (f' ({why})' if why else ''))
        self.sub = sub
        self.t_sub = self.clock()

    @property
    def nav(self):
        return self.runner if self.runner is not None else self.free_nav

    def collected(self):
        return self.auto.collected

    def remaining(self):
        n = int(self.route.get('targets', 0)) if self.route else 0
        return max(0, n - self.collected()) if n else None

    def stop_cm(self):
        """(центр, бок) — пороги остановки сонаров для Uno ver_8 в текущем подрежиме."""
        c = self.cfg
        if self.sub == SUB_COLLECT:
            return c['stop_collect_cm'], c['stop_collect_cm']
        return c['stop_search_return_cm'], c['stop_side_cm']

    def speed_limits(self):
        c = self.cfg
        v = c['v_collect_max_m_s'] if self.sub == SUB_COLLECT else c['v_search_max_m_s']
        return v, c['turn_max_dps']

    # ---------------- подрежимы ----------------
    def enter_wait(self, msg='Ожидание: стою, гироскоп меряет смещение нуля.'):
        self._set_sub(SUB_WAIT)
        self.bias_sum, self.bias_n, self.bias_t0 = 0.0, 0, self.clock()
        self.pending_start = False
        self.msg = msg
        self.stage = ''

    def bias_left(self):
        return max(0.0, self.cfg['bias_s'] - (self.clock() - self.bias_t0))

    def _start(self, st):
        a = self.auto
        if st.arm_feedback_error:
            self.pending_start = False
            self.msg = '«Пуск» отклонён: ' + st.arm_feedback_error
            self._event(self.msg)
            return
        if self.cfg['require_sonars'] and not getattr(st, 'sonars_on', True):
            self.pending_start = False
            self.msg = ('«Пуск» не принят: сонары не установлены (USE_SONARS = false в прошивке). '
                        'Для проверки без сонаров — "require_sonars": false в calib/data/auto.json.')
            self._event('пуск отклонён: нет сонаров')
            return
        if self.cfg['fault_cameras'] and not a.perception().near_ok:
            self.pending_start = False
            self.msg = '«Пуск» отклонён: нет свежего кадра ближней камеры.'
            self._event(self.msg)
            return
        grasp = a.grasp
        if grasp and getattr(grasp, 'kind', 'taught') == 'taught' and not grasp.calib.ok:
            self.pending_start = False
            self.msg = '«Пуск» отклонён: обучите точку захвата клавишей G в ручном режиме.'
            self._event(self.msg)
            return
        if getattr(grasp, 'floor_visible', None) and not grasp.frames.calibrated:
            self.pending_start = False
            self.msg = '«Пуск» отклонён: для расчётного захвата по гомографии нужен измеренный frames.json.'
            self._event(self.msg)
            return
        a.odom.reset()
        if self.bias_n:
            a.odom.bias = self.bias_sum / self.bias_n
        a.odom._enc = None                       # одометрия начинается с текущих счётчиков
        if self.runner is not None:
            self.runner.restart(origin=(0.0, 0.0, 0.0))
        a.nav = self.nav
        if a.grasp is not None:
            a.grasp.nav = self.nav
        a.reset()
        a.done_count = a.placed_count = 0
        a.blacklist, a.strikes = [], []
        self.start_ok = {'imu': bool(getattr(st, 'imu_ok', False)),
                         'near': True if self.cfg['fault_cameras'] else None, 'far': None}
        self.t_task0 = self.clock()
        self.stop_reason = ''
        self.pending_start = False
        self._set_sub(SUB_SEARCH, 'команда «Пуск»')
        self.msg = (f'Поиск: еду по маршруту ({len(self.route["legs"])} отрезков).' if self.route
                    else 'Поиск: свободный поиск (маршрута calib/data/route.json нет).')

    def emergency(self, reason, detail=''):
        if self.sub == SUB_ESTOP:
            return
        self.stop_reason = reason + (f': {detail}' if detail else '')
        self._event(f'ОСТАНОВКА, причина «{reason}»' + (f': {detail}' if detail else ''))
        self._set_sub(SUB_ESTOP, reason)
        self.msg = f'АВАРИЙНЫЙ ОСТАНОВ — {self.stop_reason}. «Пуск» — в Ожидание.'
        self.stage = ''

    def start_return(self, why):
        if self.sub not in (SUB_SEARCH, SUB_COLLECT):
            return
        a = self.auto
        self._set_sub(SUB_RETURN, why)
        self.ret = {'phase': 'goto', 'goto': None, 'runner': None}
        from route_ver_13 import GoTo, RouteRunner, plan_points, reversed_route
        if self.runner is not None and self.route.get('return', 'route') == 'route':
            i = min(self.runner.i, len(self.route['legs']))
            pts = self.runner.pts
            done_legs = dict(self.route, legs=self.route['legs'][:i])
            px, pz, pth = pts[i]
            self.ret['goto'] = GoTo(px, pz, 0.0, speed_m_s=0.15)
            fwd_legs = [lg for lg in done_legs['legs'] if 'fwd' in lg or 'turn_left' in lg or 'turn_right' in lg]
            if fwd_legs:
                back = reversed_route(dict(self.route, legs=fwd_legs))
                self.ret['runner'] = RouteRunner(back, origin=(px, pz, pth), clock=self.clock)
            self.ret['home_th'] = 0.0
        else:
            self.ret['goto'] = GoTo(0.0, 0.0, 0.0, speed_m_s=0.20)
        self.msg = f'Возврат в зону старта ({why}).'

    # ---------------- команды оператора ----------------
    def command(self, name):
        n = name.strip().lower()
        if n in ('пуск', 'старт', 'start', 'go'):
            if self.sub == SUB_WAIT:
                self.pending_start = True
                self._event('команда «Пуск»')
                left = self.bias_left()
                return 'Принято: «Пуск».' + (f' Гироскоп меряет смещение ещё {left:.0f} с, потом еду.' if left > 0 else '')
            if self.sub == SUB_ESTOP:
                self._event('команда «Пуск»')
                self.enter_wait('Ожидание (после аварийного останова). «Пуск» — начать задание заново.')
                return 'Принято: «Пуск» — Ожидание.'
            return f'«Пуск» не нужен: уже {self.sub}.'
        if n in ('остановка', 'стоп', 'stop'):
            self._event('команда «Остановка»')
            if self.sub in (SUB_SEARCH, SUB_COLLECT, SUB_RETURN):
                self.emergency('команда', 'оператор')
                return 'Принято: «Остановка» — аварийный останов.'
            self.pending_start = False
            return 'Принято: «Остановка» — робот стоит.'
        if n in ('возврат', 'домой', 'return', 'home'):
            self._event('команда «Возврат»')
            if self.sub in (SUB_SEARCH, SUB_COLLECT):
                self.start_return('команда «Возврат»')
                return 'Принято: «Возврат».'
            return f'«Возврат» сейчас не выполняется (подрежим {self.sub}).'
        return f'Неизвестная команда «{name}». Команды: Пуск, Остановка, Возврат.'

    # ---------------- проверки ----------------
    def _faults(self, st, tlm_ok, battery, perc):
        c = self.cfg
        if not tlm_ok:
            return 'тайм-аут', 'нет телеметрии Uno дольше 1 с (связь Pi–Uno)'
        if st.arm_feedback_error:
            return 'обратная связь руки', st.arm_feedback_error
        if st.status & ST_NO_CMD:
            return 'тайм-аут', 'Uno не получала команды дольше 0,3 с'
        if st.status & ST_OBSTACLE:
            return 'препятствие', f'ближе порога {self.stop_cm()[0]} см'
        if c['fault_sonar'] and st.status & ST_SONAR_ERR:
            return 'отказ', 'УЗ датчик расстояния не отвечает (D-04)'
        if c['fault_imu'] and self.start_ok.get('imu') and not getattr(st, 'imu_ok', True):
            return 'отказ', 'гироскоп MPU-6050 не отвечает (D-06)'
        if c['fault_cameras'] and perc is not None:
            for key, name, code in (('near', 'камера ближнего обзора (Pi Camera)', 'D-02'),
                                    ('far', 'камера дальнего обзора (веб-камера)', 'D-01')):
                ok = bool(getattr(perc, f'{key}_ok', False))
                if self.start_ok.get(key) is None:
                    if ok:
                        self.start_ok[key] = True       # камера заработала — дальше следим
                elif not ok:
                    return 'отказ', f'{name}: нет новых кадров 1 с ({code})'
        if c['fault_encoders'] and any(getattr(st, 'enc_fb', (0, 0))):
            now = self.clock()
            if self.enc_bad_since is None:
                self.enc_bad_since = now
            elif now - self.enc_bad_since > 2.0:
                return 'отказ', 'энкодеры борта не подтверждают движение 2 с (D-09)'
        else:
            self.enc_bad_since = None
        if c['battery_return'] and battery is not None and battery.low_off:
            return 'отказ', f'АКБ разряжена ({battery.pct:.0f} %) — стою, зарядите АКБ'
        return None

    # ---------------- шаг ----------------
    def step(self, st, dt, tlm_ok=True, battery=None):
        a = self.auto
        perc = a.perception() if hasattr(a, 'perception') else None
        if self.t_task0 is not None and self.sub in (SUB_SEARCH, SUB_COLLECT, SUB_RETURN):
            self.task_time = self.clock() - self.t_task0
        if self.sub in (SUB_SEARCH, SUB_COLLECT, SUB_RETURN):
            f = self._faults(st, tlm_ok, battery, perc)
            if f:
                self.emergency(*f)
            elif (self.cfg['battery_return'] and battery is not None and battery.low_return
                  and self.sub in (SUB_SEARCH, SUB_COLLECT)):
                self.start_return(f'заряд АКБ {battery.pct:.0f} %')

        if self.sub == SUB_WAIT:
            a.odom.update(0, 0, st, dt)
            self.bias_sum += st.gz_dps
            self.bias_n += 1
            left = self.bias_left()
            if self.pending_start and left <= 0:
                self._start(st)
                if self.sub == SUB_WAIT:
                    return self._out(Command(0, 0, tuple(HOME[1:]), 0))
            else:
                self.stage = f'гироскоп: ещё {left:.0f} с' if left > 0 else 'готов к «Пуску»'
                if self.pending_start:
                    self.msg = f'«Пуск» принят — жду замер смещения гироскопа ({left:.0f} с).'
                return self._out(Command(0, 0, tuple(HOME[1:]), 0))

        if self.sub == SUB_ESTOP:
            a.odom.update(0, 0, st, dt)
            return self._out(Command(0, 0, None, 0))

        if self.sub in (SUB_SEARCH, SUB_COLLECT):
            cmd = a.step(st, dt)
            if cmd.status == 'arm_fault':
                self.emergency('манипулятор', cmd.message)
                return self._out(Command(0, 0, None, 0))
            self.stage = cmd.state or a.state
            self.msg = cmd.message or self.msg
            if a.state in COLLECT_STAGES:
                if self.sub != SUB_COLLECT:
                    self._set_sub(SUB_COLLECT, 'цель найдена')
            elif self.sub == SUB_COLLECT:
                self._set_sub(SUB_SEARCH, f'собрано {self.collected()}')
            done_targets = self.route and int(self.route.get('targets', 0)) and \
                self.collected() >= int(self.route['targets'])
            route_done = self.runner is not None and self.runner.finished
            if (self.sub == SUB_COLLECT and a.state == 'ГОТОВО' and a.place_mode == 'hold'
                    and not a.release_after):
                # захват один, класть некуда: цель в захвате — задание завершено, везу её на старт
                self._event(f'«Завершение задания»: цель в захвате (собрано {self.collected()})')
                self.start_return('цель в захвате')
                return self._out(Command(0, 0, None, 0))
            if self.sub == SUB_SEARCH and (done_targets or route_done):
                self._event('«Завершение задания»: ' + ('собраны все цели' if done_targets else 'маршрут пройден'))
                self.start_return('задание завершено')
            return self._out(cmd)

        if self.sub == SUB_RETURN:
            a.odom.update(self.last_vl, self.last_vr, st, dt)
            return self._out(self._return_step(st))
        return self._out(Command())

    def _return_step(self, st):
        a, r = self.auto, self.ret
        o = a.odom
        grip = a.grasp.calib.grip_closed if a.place_mode == 'hold' and a.done_count > a.placed_count else GRIP_OPEN
        carry = TRAVEL_POSE + (grip,)
        if r['phase'] == 'goto':
            vl, vr, m, done = r['goto'].step(st, o)
            self.stage = 'к линии маршрута' if r.get('runner') else 'к старту'
            if done:
                r['phase'] = 'route' if r.get('runner') else 'home'
            self.msg = f'Возврат: {m}.'
            return Command(vl, vr, carry, 0)
        if r['phase'] == 'route':
            cmd = r['runner'].step(None, st, o, 0.05)
            self.stage = r['runner'].leg_name
            self.msg = 'Возврат: ' + cmd.message
            if r['runner'].finished:
                r['phase'] = 'home'
                from route_ver_13 import GoTo
                r['goto'] = GoTo(0.0, 0.0, 0.0, speed_m_s=0.12)
            return Command(cmd.vl, cmd.vr, carry, 0)
        if r['phase'] == 'home':
            d = math.hypot(o.x, o.z)
            if d <= self.cfg['home_tol_m']:
                return self._arrived()
            if r['goto'] is None or getattr(r['goto'], 'x', None) != 0.0:
                from route_ver_13 import GoTo
                r['goto'] = GoTo(0.0, 0.0, 0.0, speed_m_s=0.12)
            vl, vr, m, done = r['goto'].step(st, o)
            if done:
                return self._arrived()
            self.stage = 'к старту'
            self.msg = f'Возврат: {m}.'
            return Command(vl, vr, carry, 0)
        return Command()

    def _arrived(self):
        self.task_time = self.clock() - self.t_task0 if self.t_task0 else 0.0
        rem = self.remaining()
        rep = (f'ОТЧЁТ: собрано {self.collected()}, осталось {"—" if rem is None else rem}, '
               f'длительность {self.task_time:.0f} с ({self.task_time / 60:.1f} мин).')
        self._event('«Зона старта достигнута»')
        self._event(rep)
        self.report = rep
        self.t_task0 = None
        self.enter_wait(rep + ' Ожидание.')
        return Command(0, 0, tuple(HOME[1:]), 0)

    def _out(self, cmd):
        self.last_vl, self.last_vr = cmd.vl, cmd.vr
        cmd.state = self.stage
        cmd.message = self.msg
        return cmd
