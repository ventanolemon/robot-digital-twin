#!/usr/bin/env python3
"""
auto_mode_ver_13.py — конечный автомат авто-режима (комплекс версии 13).

v13 (2026-11-19): автомат работает ВНУТРИ подрежимов «Поиск» и «Сбор» (mission_ver_13.Mission).
  • Новый этап РАЗМЕЩЕНИЕ после ПРОВЕРКИ (place_mode):
      'hold' — как раньше: держать трубочку (ГОТОВО), R — положить;
      'pose' — рука в позу «Размещение» (клавиша U, над резервуаром), открыть захват, рука в дорогу;
      'zone' — доехать до точки drop_xz (от старта), опустить в позу захвата, открыть, отъехать.
    После размещения placed_count += 1 и снова ПОИСК (переход T-03).
  • Навигатор может запрещать реакцию на цели (route_ver_13: targets_allowed — цели только в зоне задания).

v10 (2026-11-13): зрение — любой объект по договору vision_api_ver_13.py (две камеры).
  • PerceptionWorker вызывает vision.process() (не чаще vision.max_hz) → Perception:
      tubes — с ближней Pi Camera (точно, для захвата), far — с веб-камеры (пеленг).
  • Новый этап ПОДХОД: ближняя камера трубочку не видит, а дальняя видит её CONFIRM_FRAMES раз
    подряд → едем на неё по пеленгу (курс по одометрии), пока её не увидит ближняя камера
    (→ ЦЕЛЬ, как раньше), не появится препятствие (→ ПОИСК, объезд — навигация) или она не пропадёт.

Ниже — описание версии 7/9.

    ┌──────────────── ПОИСК ⇄ ОБЪЕЗД ────────────────┐   (nav_ver_13.Navigator)
    │  трубочка видна 3 кадра подряд, не «в чёрном     │
    │  списке», ближе MAX_TARGET_M                     │
    ▼                                                  │
   ЦЕЛЬ → ПОДЪЕЗД → ЗАХВАТ → ПРОВЕРКА                 │   (grasp_ver_13.GraspController)
    │ lost ──────────────────────────────────────────►│
    │ fail → ОТХОД (назад, отвернуть, место — в чёрный список) ─►│
    │ done
    ▼
   ГОТОВО — держит трубочку. R (или --release N в режиме --auto) → ОТПУСК → ПОИСК

Зрение работает в отдельном потоке (PerceptionWorker): пара кадров → детектор трубочек
(ветка «захват») + карта препятствий (если модуль зрения её даёт) → Perception. Шаг автомата (20 Гц)
всегда берёт последнее готовое восприятие и никогда не ждёт камеру.
"""
import math
import threading
import time

from robot_common_ver_13 import (Command, Odom, Perception, RobotState, TRAVEL_POSE, GRIP_OPEN,
                                wrap)
from nav_ver_13 import drive_dist

CONFIRM_FRAMES = 3        # столько кадров подряд должна быть видна трубочка, чтобы стать ЦЕЛЬЮ
MAX_TARGET_M = 2.5        # дальше — не верим (ошибка цвета или дальности)
PERC_MAX_AGE = 1.0        # восприятие старше — считаем, что камера ничего не видит
BLACKLIST_R = 0.30        # м: здесь уже не смогли взять / положили трубочку
BLACKLIST_S = 90.0        # с: столько помним такое место
# v10: ПОДХОД по дальней камере
FAR_CONFIRM = 3           # столько новых кадров веб-камеры подряд — цель вдали подтверждена
FAR_LOST_S = 2.5          # дольше не видно — ПОДХОД прекращается
FAR_MAX_S = 25.0          # дольше не подъехали — ПОДХОД прекращается
FAR_COOLDOWN_S = 4.0      # после прерванного ПОДХОДА столько не реагируем на дальнюю камеру
FAR_PCT = 40              # скорость подхода (в «старых» процентах nav/grasp, см. legacy_pct)
FAR_SLOW_PCT = 32         # ближе 0.8 м (если расстояние известно) — медленнее
FAR_KP = 0.9              # %/° — подруливание на цель
FAR_AVOID_M = 0.40        # сонар/навигация видят препятствие ближе — отдать управление навигации
LEAVE_BACK_S, LEAVE_TURN_DEG = 1.2, 120
BACK_SPEED, TURN_SPEED = 40, 45


class PerceptionWorker(threading.Thread):
    """Поток зрения: vision.process() → self.perc (Perception). Не чаще vision.max_hz."""

    def __init__(self, vision):
        super().__init__(daemon=True)
        self.vision = vision
        self.perc = Perception(0.0)
        self.error = ''
        self.running = True
        self._fps_t, self.fps = 0.0, 0.0

    def run(self):
        period = 1.0 / max(1.0, float(getattr(self.vision, 'max_hz', 10.0)))
        while self.running:
            t0 = time.monotonic()
            try:
                fr = self.vision.process()
                self.error = ''
            except Exception as e:                       # модуль зрения упал — авто-режим это увидит
                fr, self.error = None, f'{type(e).__name__}: {e}'
                time.sleep(0.2)
            if fr is not None:
                now = time.monotonic()
                if self._fps_t:
                    self.fps = 0.8 * self.fps + 0.2 / max(1e-3, now - self._fps_t)
                self._fps_t = now
                near = sorted(fr.near, key=lambda o: o.dist)
                far = sorted(fr.far, key=lambda o: (o.dist if o.dist_known else 99.0, -o.conf))
                self.perc = Perception(fr.t, near, None, fr.image_change, False, self.fps,
                                       far, fr.near_ok, fr.far_ok)
                self.perc.far_t = max((o.t for o in far), default=0.0)
            time.sleep(max(0.005, period - (time.monotonic() - t0)))


class AutoMode:
    """Главный автомат. step(st, dt) → Command, вызывается главной программой 20 раз в секунду."""

    def __init__(self, vision, navigator, grasper, odom=None):
        self.vision, self.nav, self.grasp = vision, navigator, grasper
        self.detector = getattr(vision, 'detector', None)       # для обучения в симуляции
        self.odom = odom or Odom()
        self.worker = PerceptionWorker(vision)
        self.blacklist = []               # [(wx, wz, до какого времени)]
        self.strikes = []                 # места, где цель уже раз «терялась» при видимой трубочке
        self.release_after = 0.0          # >0: в ГОТОВО через столько секунд отпустить (режим --auto)
        self.done_count = 0
        self.place_mode = 'hold'          # v13: 'hold' | 'pose' | 'zone'
        self.drop_xz = None               # v13: точка укладки (x, z от старта, м) для 'zone'
        self.placed_count = 0             # v13: сколько целей размещено
        self.reset()

    def start(self):
        if not self.worker.is_alive():
            self.worker.start()

    def stop(self):
        self.worker.running = False
        if self.worker.is_alive():
            self.worker.join()

    # ---------------- служебное ----------------
    def reset(self):
        self.state, self.t_state = 'ПОИСК', time.monotonic()
        self.msg = 'Авто: ищу трубочку.'
        self.seen, self.last_seen_t = 0, 0.0
        self.cmd_vl = self.cmd_vr = 0.0
        self.leave_th = None
        self.far_seen, self.far_last_t, self.far_th = 0, 0.0, None
        self.far_seen_t, self.far_block_until = 0.0, getattr(self, 'far_block_until', 0.0)
        if self.nav:
            self.nav.reset()

    def go(self, state, msg=''):
        self.state, self.t_state = state, time.monotonic()
        if msg:
            self.msg = msg

    def elapsed(self):
        return time.monotonic() - self.t_state

    def perception(self):
        p = self.worker.perc
        if time.monotonic() - p.t > PERC_MAX_AGE:
            return Perception(p.t, [], None, None, p.aux_ok, p.fps, [], False, False)
        return p

    def _blacklisted(self, tube):
        now = time.monotonic()
        self.blacklist = [b for b in self.blacklist if b[2] > now]
        wx, wz = self.odom.to_world(tube.x, tube.z)
        return any(math.hypot(wx - bx, wz - bz) < BLACKLIST_R for bx, bz, _ in self.blacklist)

    def _remember_place(self, x=0.0, z=0.35):
        wx, wz = self.odom.to_world(x, z)
        self.blacklist.append((wx, wz, time.monotonic() + BLACKLIST_S))

    def release(self):
        """R: положить трубочку, отъехать и искать дальше (это место — в чёрный список)."""
        if self.state in ('ГОТОВО', 'ЗАХВАТ', 'ПРОВЕРКА'):
            self._remember_place()
        self.released_at = None
        self.go('ОТПУСК', 'Кладу трубочку и ищу следующую.')
        self.leave_th = None

    # ---------------- шаг ----------------
    def step(self, st: RobotState, dt: float) -> Command:
        self.odom.update(self.cmd_vl, self.cmd_vr, st, dt)
        perc = self.perception()
        if self.worker.error:
            self.msg = f'Ошибка зрения: {self.worker.error}'
        try:
            cmd = self._step(perc, st, dt)
        except Exception as e:                             # ошибка в модуле ветки — стоп, а не авария
            cmd = Command(0, 0, None, 0, self.state, f'Ошибка авто-режима: {type(e).__name__}: {e}', 'fail')
        self.cmd_vl, self.cmd_vr = cmd.vl, cmd.vr
        cmd.state = cmd.state or self.state
        cmd.message = cmd.message or self.msg
        return cmd

    @property
    def collected(self):
        """v13: сколько целей собрано (размещено; в режиме 'hold' — взято в захват)."""
        return self.done_count if self.place_mode == 'hold' else self.placed_count

    def _step(self, perc, st, dt):
        s = self.state
        if s == 'РАЗМЕЩЕНИЕ':
            return self._place(st)
        if s in ('ПОИСК', 'ОБЪЕЗД'):
            return self._search(perc, st, dt)
        if s == 'ПОДХОД':
            return self._approach_far(perc, st, dt)
        if s in ('ЦЕЛЬ', 'ПОДЪЕЗД', 'ЗАХВАТ', 'ПРОВЕРКА'):
            return self._grasp(perc, st, dt)
        if s == 'ГОТОВО':
            if self.release_after and self.elapsed() > self.release_after:
                self.release()
            return Command(0, 0, None, 0, 'ГОТОВО', f'Трубочка в захвате (всего {self.done_count}). R — положить и искать дальше.')
        if s == 'ОТХОД':
            return self._leave(st, put_down=False)
        if s == 'ОТПУСК':
            return self._leave(st, put_down=True)
        self.go('ПОИСК')
        return Command()

    def _search(self, perc, st, dt):
        cmd = self.nav.step(perc, st, self.odom, dt) if self.nav else Command(0, 0, state='ПОИСК',
                                                                                 message='Нет модуля навигации.')
        self.state = cmd.state if cmd.state in ('ПОИСК', 'ОБЪЕЗД') else self.state
        tgt = perc.target
        if not getattr(self.nav, 'targets_allowed', True):     # v13: маршрут — цели только в зоне задания
            self.seen, self.far_seen = 0, 0
            return cmd
        fresh = tgt is not None and perc.t > self.last_seen_t
        if fresh:
            self.last_seen_t = perc.t
            ok = tgt.dist < MAX_TARGET_M and not self._blacklisted(tgt)
            self.seen = self.seen + 1 if ok else 0
        elif tgt is None:
            self.seen = 0
        # во время объезда не отвлекаемся, пока не отъехали от препятствия
        if self.seen >= CONFIRM_FRAMES and self.state == 'ПОИСК' and self.grasp:
            self.seen = 0
            self.grasp.reset(tgt)
            self.go('ЦЕЛЬ', f'Вижу трубочку «{tgt.color}»: {tgt.dist * 100:.0f} см, пеленг {tgt.bearing:+.0f}°.')
            return Command(0, 0, TRAVEL_POSE + (GRIP_OPEN,), 0, 'ЦЕЛЬ', self.msg)
        # v10: вблизи ничего, но веб-камера видит трубочку — ПОДХОД по пеленгу
        if self.state == 'ПОИСК' and self.seen == 0 and self._far_confirmed(perc):
            f = perc.far[0]
            self.go('ПОДХОД', f'Вижу вдали «{f.color}»: пеленг {f.bearing:+.0f}°'
                    + (f', ~{f.dist:.1f} м' if f.dist_known else '') + ' — еду к ней.')
            return Command(0, 0, TRAVEL_POSE + (GRIP_OPEN,), 0, 'ПОДХОД', self.msg)
        return cmd

    # ---------------- v10: ПОДХОД по дальней камере ----------------
    def _far_fresh(self, perc):
        """Новая цель с веб-камеры (не в чёрном списке) → TubeObs или None."""
        ft = getattr(perc, 'far_t', 0.0)
        if not perc.far or ft <= self.far_last_t:
            return None
        self.far_last_t = ft
        for f in perc.far:
            if f.dist_known and (f.dist > 6.0 or self._blacklisted(f)):
                continue
            return f
        return None

    def _far_confirmed(self, perc):
        now = time.monotonic()
        if now < self.far_block_until:
            return False
        f = self._far_fresh(perc)
        if f is not None:
            self.far_seen += 1
            self.far_seen_t = now
            self.far_th = wrap(self.odom.th + math.radians(f.bearing))
        elif now - self.far_seen_t > 1.0:
            self.far_seen = 0
        return self.far_seen >= FAR_CONFIRM

    def _end_far(self, msg, block=True):
        self.reset()
        if block:
            self.far_block_until = time.monotonic() + FAR_COOLDOWN_S
        self.msg = msg
        return Command(0, 0, None, 0, 'ПОИСК', msg)

    def _approach_far(self, perc, st, dt):
        now = time.monotonic()
        # ближняя камера увидела трубочку — дальше как раньше (ЦЕЛЬ → захват)
        tgt = perc.target
        if tgt is not None and perc.t > self.last_seen_t:
            self.last_seen_t = perc.t
            ok = tgt.dist < MAX_TARGET_M and not self._blacklisted(tgt)
            self.seen = self.seen + 1 if ok else 0
            if self.seen >= CONFIRM_FRAMES and self.grasp:
                self.seen = 0
                self.grasp.reset(tgt)
                self.go('ЦЕЛЬ', f'Подъехал: вижу «{tgt.color}» вблизи, {tgt.dist * 100:.0f} см.')
                return Command(0, 0, TRAVEL_POSE + (GRIP_OPEN,), 0, 'ЦЕЛЬ', self.msg)
        f = self._far_fresh(perc)
        if f is not None:
            self.far_seen_t = now
            self.far_th = wrap(self.odom.th + math.radians(f.bearing))
            self.far_dist = f.dist if f.dist_known else None
        if now - self.far_seen_t > FAR_LOST_S:
            return self._end_far('Цель вдали пропала — ищу дальше.')
        if self.elapsed() > FAR_MAX_S:
            return self._end_far('Долго не могу подъехать к цели вдали — ищу дальше.')
        if st.blocked or (self.nav and self.nav.obstacle_ahead(perc, st, FAR_AVOID_M)):
            return self._end_far('По пути к цели препятствие — объезжаю.')
        err = math.degrees(wrap(self.far_th - self.odom.th))
        if abs(err) > 25:                                    # сначала довернуть на месте
            s = 42 if err > 0 else -42
            return Command(s, -s, None, 0, 'ПОДХОД', f'Доворачиваю на цель вдали ({err:+.0f}°).')
        d = getattr(self, 'far_dist', None)
        base = FAR_SLOW_PCT if d is not None and d < 0.8 else FAR_PCT
        k = max(-15.0, min(15.0, FAR_KP * err))
        return Command(base + k, base - k, None, 0, 'ПОДХОД',
                       f'Еду к цели вдали: пеленг {err:+.0f}°' + (f', ~{d:.1f} м' if d else '') + '.')

    def _grasp(self, perc, st, dt):
        cmd = self.grasp.step(perc, st, self.odom, dt)
        if cmd.state:
            self.state = cmd.state
        if cmd.status == 'done':
            self.done_count += 1
            if self.place_mode in ('pose', 'zone'):
                self.go('РАЗМЕЩЕНИЕ', 'Взял трубочку — несу на место.')
                self.place_phase = 'drive' if self.place_mode == 'zone' and self.drop_xz else 'arm'
                self.place_goto, self.place_i, self.place_t = None, 0, time.monotonic()
                return Command(0, 0, cmd.arm, 0, 'РАЗМЕЩЕНИЕ', self.msg)
            self.go('ГОТОВО', f'Взял трубочку! Всего: {self.done_count}.')
            return Command(0, 0, cmd.arm, 0, 'ГОТОВО', self.msg)
        if cmd.status == 'lost':
            # Цель «потеряна», а трубочка всё ещё видна (например, к ней не подъехать из-за
            # препятствия) — второй такой раз на том же месте → место в чёрный список.
            # v9: место берём из памяти захвата (grasp.wt): в момент «потери» робот часто уже
            # отвернулся, и трубочки нет в кадре — тогда в версии 7 «удар» не засчитывался,
            # и робот бесконечно подъезжал к трубочке у препятствия (симуляция v9, seed 3).
            tgt = perc.target
            wt = getattr(self.grasp, 'wt', None)
            pos = (wt[0], wt[1]) if wt is not None else (
                self.odom.to_world(tgt.x, tgt.z) if tgt is not None else None)
            if pos is not None:
                wx, wz = pos
                now = time.monotonic()
                self.strikes = [s for s in self.strikes if s[2] > now]
                if any(math.hypot(wx - sx, wz - sz) < BLACKLIST_R for sx, sz, _ in self.strikes):
                    self.blacklist.append((wx, wz, now + BLACKLIST_S))
                    cmd.message = (cmd.message or 'Цель недоступна') + ' — второй раз, пропускаю эту трубочку.'
                else:
                    self.strikes.append((wx, wz, now + BLACKLIST_S))
            self.reset()
            self.msg = cmd.message or 'Цель потеряна — ищу снова.'
            return Command(0, 0, None, 0, 'ПОИСК', self.msg)
        if cmd.status == 'fail':
            tgt = perc.target
            if tgt is not None:
                self._remember_place(tgt.x, tgt.z)
            else:
                self._remember_place()
            self.released_at = None
            self.go('ОТХОД', cmd.message or 'Не получилось взять — отъезжаю, ищу другую.')
            self.leave_th = None
            return Command(0, 0, None, 0, 'ОТХОД', self.msg)
        return cmd

    # ---------------- v13: РАЗМЕЩЕНИЕ ----------------
    def _place(self, st):
        from route_ver_13 import GoTo
        cal = self.grasp.calib
        go, gc = cal.grip_open, cal.grip_closed
        carry = TRAVEL_POSE + (gc,)
        if self.place_phase == 'drive':
            if self.place_goto is None:
                sp = cal.spot
                stop_at = math.hypot(sp[0], sp[1]) if sp else 0.25
                self.place_goto = GoTo(self.drop_xz[0], self.drop_xz[1], stop_at, speed_m_s=0.10)
            vl, vr, msg, done = self.place_goto.step(st, self.odom)
            if done or self.elapsed() > 60:
                self.place_phase, self.place_i, self.place_t = 'arm', 0, time.monotonic()
                return Command(0, 0, carry, 0, 'РАЗМЕЩЕНИЕ', 'У места укладки — опускаю.')
            return Command(vl, vr, carry, 0, 'РАЗМЕЩЕНИЕ', f'Несу трубочку к месту укладки: {msg}.')
        if self.place_phase == 'arm':
            low = cal.pose if self.place_mode == 'zone' else (cal.place_pose or cal.pose)
            if low is None:
                low = TRAVEL_POSE
            seq = [((*low, gc), 0.4, 'Опускаю.'), ((*low, go), 0.6, 'Открываю захват.'),
                   ((*TRAVEL_POSE, go), 0.4, 'Рука в дорогу.')]
            pose, pause, msg = seq[self.place_i]
            t = time.monotonic() - self.place_t
            reached = st.at_pose(pose)
            if t > 6 and not reached:
                return Command(0, 0, None, 0, self.state, 'Укладка: поза не подтверждена за 6 с.', 'arm_fault')
            if t >= pause and reached:
                self.place_i += 1
                self.place_t = time.monotonic()
                if self.place_i >= len(seq):
                    self.place_phase = 'back' if self.place_mode == 'zone' else 'done'
                    self.place_from = (self.odom.x, self.odom.z)
                    self.place_th = self.odom.th
                    return Command(0, 0, seq[-1][0], 0, 'РАЗМЕЩЕНИЕ', 'Положил.')
                pose, msg = seq[self.place_i][0], seq[self.place_i][2]
            return Command(0, 0, pose, 0, 'РАЗМЕЩЕНИЕ', msg)
        if self.place_phase == 'back':
            r = drive_dist(self.odom, self.place_from, 0.15, -30, self.place_th)
            if r is not None and time.monotonic() - self.place_t < 4:
                return Command(r[0], r[1], None, 0, 'РАЗМЕЩЕНИЕ', 'Отъезжаю от положенной трубочки.')
        self.placed_count += 1
        self._remember_place()
        self.reset()
        self.msg = f'Трубочка размещена (всего {self.placed_count}). Ищу дальше.'
        return Command(0, 0, TRAVEL_POSE + (go,), 0, 'ПОИСК', self.msg)

    def _leave(self, st, put_down):
        """ОТХОД / ОТПУСК: (положить) → назад LEAVE_BACK_S → повернуть на LEAVE_TURN_DEG → ПОИСК."""
        t = self.elapsed()
        arm = TRAVEL_POSE + (GRIP_OPEN,)
        if self.released_at is None:
            if t > 6:
                return Command(0, 0, None, 0, self.state, 'Открытие захвата не подтверждено.', 'arm_fault')
            if (not put_down or t >= 1) and st.at_pose(arm):
                self.released_at = t
            return Command(0, 0, arm, 0, self.state, 'Открываю захват.')
        t0 = self.released_at
        if t < t0 + LEAVE_BACK_S:
            return Command(-BACK_SPEED, -BACK_SPEED, arm, 0, self.state, 'Отъезжаю назад.')
        if self.leave_th is None:
            self.leave_th = wrap(self.odom.th + math.radians(LEAVE_TURN_DEG))
        err = math.degrees(wrap(self.leave_th - self.odom.th))
        if abs(err) > 5 and t < t0 + LEAVE_BACK_S + 6:
            s = TURN_SPEED if err > 0 else -TURN_SPEED
            return Command(s, -s, arm, 0, self.state, 'Отворачиваю.')
        self.reset()
        return Command(0, 0, arm, 0, 'ПОИСК', 'Ищу следующую трубочку.')
