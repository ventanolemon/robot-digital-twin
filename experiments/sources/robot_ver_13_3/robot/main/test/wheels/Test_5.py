#!/usr/bin/env python3
"""
Test_5.py — ТЕСТ МОТОРОВ И ВСЕХ 4 ЭНКОДЕРОВ: только ручной режим, с регулятором скорости (комплекс 13).

ОТЛИЧИЕ ОТ Test_4: поворот ← → — НЕ танковый. Напряжение подаётся только на ОДИН борт, второй стоит:
  ← — едет только правый борт вперёд (робот поворачивает влево вокруг левого борта),
  → — едет только левый борт вперёд (поворот вправо вокруг правого борта),
  < / > (Б / Ю) — то же задним ходом: < — левый борт назад, > — правый борт назад.
Пульт: стик в сторону без «вперёд» — тоже поворот одним бортом; на ходу внутренний борт
не уходит в обратную сторону (только замедляется до нуля).

Остальное как в Test_4. Как Test_3 (каждое колесо отдельно, сравнение переднего и заднего колеса борта), плюс для прошивки
robot_uno_usb_ver_7/8: строка «Регулятор» по каждому борту — работает ли он или борт едет без обратной
связи и почему; откуда настройки Uno (EEPROM или по умолчанию). При отказе энкодеров робот больше
не останавливается: борт едет как с выключенным регулятором.

Сначала прогоните pid_diag_ver_13.py --save (робот на подставке): он запишет в Uno знаки энкодеров
и замер моторов.

Нужно: на Uno прошивка robot_uno_usb_ver_8 (комплекс 13; с ver_7 тоже работает). Рядом с этим файлом:
robot_common_ver_13.py (связь с Uno), по желанию gamepad_ver_13.py (пульт) и calib/pid.json.
Камеры, OpenCV и Picamera2 не нужны.

Запуск (программу робота перед этим остановить — порт Uno держит только одна программа):
    python3 Test_5.py                 # порт Uno найдётся сам
    python3 Test_5.py /dev/ttyACM0
    python3 Test_5.py --no-pad        # без пульта
    python3 Test_5.py --sim           # без робота (нужен sim_ver_13.py и OpenCV)
    python3 Test_5.py --sim --dead ЗП # симуляция: энкодер заднего правого «отвалился»

КЛАВИШИ
  ↑ ↓            вперёд / назад (едет, пока не нажмёте другую клавишу или пробел)
  ← →            поворот ОДНИМ бортом: ← — только правый борт вперёд, → — только левый
  < >  (Б Ю)     поворот одним бортом назад: < — левый борт назад, > — правый борт назад
  пробел         СТОП
  1 … 9, 0       скорость езды 10 … 90 %, 100 %
  + / −          скорость ±5 %
  L / R          крутить только ЛЕВЫЙ / только ПРАВЫЙ борт вперёд (Shift — назад)
  P              регулятор вкл / выкл (выкл — проценты идут прямо в ШИМ). Два раза P — Uno снова
                 доверяет энкодерам, отмеченным «НЕИСПР.», и снимает «без обратной связи»
  Z              обнулить счётчики колёс на экране (для проверки «1 оборот колеса рукой = 469»)
  K              записывать / не записывать таблицу motor_log_5.csv (для графика в Excel)
  Рука: Q/A вращение основания, W/S нижний, E/D средний, O/C захват, H домой
  X              выход (робот остановится, рука домой)

ЧТО СМОТРЕТЬ НА ЭКРАНЕ
  Борта: «Цель» и «Скорость» с регулятором должны совпадать (±5 %) через 0.2–0.5 с после команды.
  «Регулятор: БЕЗ ОБР. СВЯЗИ» — энкодеры борта не подтверждают движение (молчат или считают
  не в ту сторону): борт едет, но скорость не держится. Запустите pid_diag_ver_13.py.
  Колёса: при ↑ у всех четырёх скорость с плюсом. Минус у одного колеса — перепутан знак
  его энкодера (ENC_INVERT в скетче) или каналы A и B. Ноль — энкодер не подключён/нет питания:
  Uno через 1 с отметит его «НЕИСПР.» и будет мерить борт по второму колесу.
  «Перед − зад» борта: на подставке должно быть меньше 5 %; на полу до 10 % — проскальзывание.
  Больше — колесо буксует, туго крутится или энкодер теряет импульсы.
"""
# --- комплекс 13_1: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')   # pid.json, motion.json, colors.json …
LOG_DIR = _os.path.join(ROOT, 'logs')                     # отчёты диагностики и записи тестов
_os.makedirs(CALIB_DATA_DIR, exist_ok=True)
_os.makedirs(LOG_DIR, exist_ok=True)
_os.chdir(ROOT)
# --- конец вставки ---

import argparse
import csv
import curses
import os
import time

from robot_common_ver_13 import (FLAG_PID_OFF, GRIP_CLOSED, GRIP_OPEN, HOME, LIMITS, LOOP_HZ, ROT_STOP,
                                 ST_BAD_CRC, ST_IMU_ERR, ST_NO_CMD, ST_OBST_L, ST_OBST_R, ST_OBSTACLE,
                                 ST_SONAR_ERR, ST_STALL, TICKS_PER_REV, WHEEL_NAMES, FB_TEXT, Link, apply_pid)

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_DIR = CALIB_DATA_DIR
TURN_SPEED = 60                   # v13: скорость борта при повороте одним бортом, % (не меньше скорости езды)
ROT_SPEED, ROT_HOLD = 25, 0.6     # поворот основания руки: ROT_STOP ± 25, держится 0.6 с после клавиши
ARM_STEP, ARM_SPEED = 5, 60       # шаг суставов, °; скорость движения суставов, °/с
TLM_LOST_S = 1.0


class Tester:
    def __init__(self, params):
        self.params = params
        self.vl = self.vr = 0
        self.speed = 30
        self.pid_off = False
        self.arm = list(HOME)
        self.arm_target = list(HOME)
        self.rot_until = 0.0
        self.log = None
        self.log_t0 = 0.0
        self.msg = 'Готов. ↑ — вперёд, пробел — стоп. Сначала проверьте на подставке!'
        self.last_move = None
        self.zero = [0, 0, 0, 0]          # Z: смещения счётчиков колёс

    # ---------- рука (как в robot_main_ver_13) ----------
    def set_arm(self, pose):
        self.arm_target = [ROT_STOP] + [max(lo, min(hi, a)) for a, (lo, hi) in zip(pose[1:], LIMITS[1:])]

    def nudge(self, j, d):
        p = list(self.arm_target)
        p[j] += d
        self.set_arm(p)

    def step_arm(self, dt):
        if time.monotonic() > self.rot_until:
            self.arm_target[0] = ROT_STOP
        self.arm[0] = self.arm_target[0]
        st = ARM_SPEED * dt
        for j in range(1, 4):
            self.arm[j] += max(-st, min(st, self.arm_target[j] - self.arm[j]))

    # ---------- клавиши ----------
    def apply_move(self):
        """Пересчитать скорости бортов после смены скорости (чтобы +/− и цифры работали на ходу)."""
        s, t = self.speed, max(TURN_SPEED, self.speed) if self.last_move in ('←', '→', '<', '>') else self.speed
        # v13: поворот одним бортом (второй борт — 0, без обратного хода), не танковый
        moves = {'↑': (s, s), '↓': (-s, -s), '←': (0, t), '→': (t, 0), '<': (-t, 0), '>': (0, -t),
                 'Л': (s, 0), 'Л-': (-s, 0), 'П': (0, s), 'П-': (0, -s)}
        if self.last_move in moves:
            self.vl, self.vr = moves[self.last_move]

    def key(self, k, link):
        ru = {'й': 'q', 'ф': 'a', 'ц': 'w', 'ы': 's', 'у': 'e', 'в': 'd', 'щ': 'o', 'с': 'c', 'р': 'h',
              'з': 'p', 'л': 'k', 'д': 'l', 'к': 'r', 'Д': 'L', 'К': 'R', 'ч': 'x', 'я': 'z', 'Я': 'z',
              'б': '<', 'ю': '>', 'Б': '<', 'Ю': '>', ',': '<', '.': '>'}
        if isinstance(k, str):
            k = ru.get(k, k)
        arrows = {curses.KEY_UP: '↑', curses.KEY_DOWN: '↓', curses.KEY_LEFT: '←', curses.KEY_RIGHT: '→'}
        if k in arrows:
            self.last_move = arrows[k]
            self.apply_move()
            self.msg = {'↑': 'Вперёд.', '↓': 'Назад.', '←': 'Поворот влево: едет только правый борт.',
                        '→': 'Поворот вправо: едет только левый борт.'}[self.last_move]
        elif k in ('<', '>'):
            self.last_move = k
            self.apply_move()
            self.msg = ('Поворот назад-влево: только левый борт назад.' if k == '<' else
                        'Поворот назад-вправо: только правый борт назад.')
        elif k in ('l', 'L', 'r', 'R'):
            side = 'Л' if k in ('l', 'L') else 'П'
            self.last_move = side + ('-' if k.isupper() else '')
            self.apply_move()
            self.msg = f'Только {"левый" if side == "Л" else "правый"} борт ' + ('назад.' if k.isupper() else 'вперёд.')
        elif k == ' ':
            self.vl = self.vr = 0
            self.last_move = None
            self.rot_until = 0
            self.msg = 'Стоп.'
        elif isinstance(k, str) and k.isdigit():
            self.speed = 100 if k == '0' else int(k) * 10
            self.apply_move()
            self.msg = f'Скорость {self.speed} %.'
        elif k in ('+', '='):
            self.speed = min(100, self.speed + 5)
            self.apply_move()
        elif k in ('-', '_'):
            self.speed = max(5, self.speed - 5)
            self.apply_move()
        elif k in ('p', 'P'):
            self.pid_off = not self.pid_off
            link.flags = FLAG_PID_OFF if self.pid_off else 0
            self.vl = self.vr = 0
            self.last_move = None
            self.msg = 'ПИД ВЫКЛЮЧЕН: % = ШИМ.' if self.pid_off else 'ПИД включён: % = скорость колеса.'
        elif k in ('k', 'K'):
            self.toggle_log(link)
        elif k in ('z', 'Z'):
            self.zero = list(link.wheel_cnt)
            self.msg = f'Счётчики колёс обнулены. 1 оборот колеса рукой ≈ {TICKS_PER_REV} имп.'

        elif k in ('w', 's', 'e', 'd'):
            self.nudge({'w': 1, 's': 1, 'e': 2, 'd': 2}[k], ARM_STEP if k in ('w', 'e') else -ARM_STEP)
        elif k in ('q', 'a'):
            self.arm_target[0] = ROT_STOP + (ROT_SPEED if k == 'q' else -ROT_SPEED)
            self.rot_until = time.monotonic() + ROT_HOLD
        elif k == 'o':
            self.nudge(3, GRIP_OPEN - self.arm_target[3])
        elif k == 'c':
            self.nudge(3, GRIP_CLOSED - self.arm_target[3])
        elif k == 'h':
            self.set_arm(HOME)

    def step_pad(self, pad, dt):
        if pad is None or not pad.connected:
            if pad is not None and self.last_move == 'пульт':
                self.vl = self.vr = 0
                self.last_move = None
                self.msg = 'Пульт пропал — стоп.'
            return
        for b in pad.pressed():
            if b in ('HOME', 'BACK'):
                self.vl = self.vr = 0
                self.last_move = None
                self.msg = 'Стоп (пульт).'
            elif b == 'A':
                self.nudge(3, GRIP_OPEN - self.arm_target[3])
            elif b == 'B':
                self.nudge(3, GRIP_CLOSED - self.arm_target[3])
            elif b == 'X':
                self.set_arm(HOME)
            elif b == 'LB':
                self.speed = max(5, self.speed - 10)
            elif b == 'RB':
                self.speed = min(100, self.speed + 10)
        ly, lx = -pad.axis('LY'), pad.axis('LX')
        if lx or ly:
            fwd, turn = ly * self.speed, lx * max(TURN_SPEED, self.speed) * (0.6 if abs(ly) > 0.2 else 1.0)
            vl, vr = fwd + turn, fwd - turn
            if fwd >= 0:                                 # v13: не танковый — внутренний борт не назад
                vl, vr = max(0.0, vl), max(0.0, vr)
            else:
                vl, vr = min(0.0, vl), min(0.0, vr)
            m = max(abs(vl), abs(vr), 100) / 100
            self.vl, self.vr = vl / m, vr / m
            self.last_move = 'пульт'
        elif self.last_move == 'пульт':
            self.vl = self.vr = 0
            self.last_move = None
        rx, ry, hy = pad.axis('RX'), -pad.axis('RY'), -pad.axis('HATY')
        if abs(rx) > 0.3:
            self.arm_target[0] = ROT_STOP + (ROT_SPEED if rx > 0 else -ROT_SPEED)
            self.rot_until = time.monotonic() + 0.15
        if ry:
            self.nudge(1, ry * ARM_SPEED * dt)
        if hy:
            self.nudge(2, (1 if hy > 0 else -1) * ARM_SPEED * dt)

    # ---------- таблица ----------
    def toggle_log(self, link):
        if self.log:
            self.log[0].close()
            self.log = None
            self.msg = 'Запись остановлена: motor_log_5.csv.'
            return
        f = open(os.path.join(LOG_DIR, 'motor_log_5.csv'), 'w', newline='', encoding='utf-8')
        w = csv.writer(f, delimiter=';')
        w.writerow(['t, с', 'ПИД', 'цель Л, %', 'цель П, %', 'цель Л, имп/с', 'цель П, имп/с',
                    'скорость Л, имп/с', 'скорость П, имп/с', 'ШИМ Л, %', 'ШИМ П, %', 'энкодер Л', 'энкодер П', 'статус']
                   + [f'имп. {n}' for n in WHEEL_NAMES] + [f'скорость {n}, имп/с' for n in WHEEL_NAMES]
                   + ['неисправные'])
        self.log, self.log_t0 = (f, w), time.monotonic()
        self.msg = 'Пишу motor_log_5.csv (K — остановить).'

    def write_log(self, link):
        if not self.log:
            return
        mt = self.params['max_tps']
        self.log[1].writerow([f'{time.monotonic() - self.log_t0:.2f}', 'выкл' if self.pid_off else 'вкл',
                              round(self.vl), round(self.vr), round(self.vl / 100 * mt), round(self.vr / 100 * mt),
                              link.spd_l, link.spd_r, link.pwm_l, link.pwm_r, link.enc_l, link.enc_r, link.status]
                             + self.counts(link) + list(link.wheel_tps)
                             + [' '.join(n for n, b in zip(WHEEL_NAMES, link.wheel_bad) if b)])

    def counts(self, link):
        return [c - z for c, z in zip(link.wheel_cnt, self.zero)]


# ============================ ЭКРАН ============================
def draw(scr, t, link, pad, sim):
    scr.erase()
    h, w = scr.getmaxyx()

    def put(y, x, s, a=0):
        if 0 <= y < h:
            try:
                scr.addstr(y, x, s[:max(0, w - x - 1)], a)
            except curses.error:
                pass

    B = curses.A_BOLD
    put(0, 0, ' Test_5 — ТЕСТ МОТОРОВ И 4 ЭНКОДЕРОВ (поворот одним бортом, регулятор, комплекс 13) ' + ('[СИМУЛЯЦИЯ] ' if sim else ''),
        curses.A_REVERSE | B)
    age = time.monotonic() - link.last_tlm
    if not link.last_tlm or age > TLM_LOST_S:
        put(1, 0, f'Uno: НЕТ ТЕЛЕМЕТРИИ {age:.0f} с — проверьте кабель и прошивку', B)
    elif not link.enc_ok:
        put(1, 0, 'Uno: старая прошивка (нет энкодеров) — залейте robot_uno_usb_ver_8', B)
    else:
        pid = 'ВКЛ' if link.pid_on else 'ВЫКЛ (% = ШИМ)'
        fw = (('ver_8' if link.fw8 else 'ver_7') + ', настройки '
              + ('из EEPROM' if link.cfg_eeprom else 'ПО УМОЛЧАНИЮ (нужен pid_diag --save)')
              if link.fw7 else 'НЕ ver_7/8 — залейте robot_uno_usb_ver_8')
        put(1, 0, f'Uno: связь OK | {fw} | регулятор {pid} | MPU-6050 {"есть" if link.imu_ok else "НЕТ"} | '
                  f'параметр №{link.last_param}', B)
    mt = t.params['max_tps']
    put(2, 0, f'Скорость езды: {t.speed} %   (100 % = {mt:.0f} имп/с)', B)
    put(4, 0, '                 Левый борт     Правый борт')
    put(5, 0, f'Команда, %       {t.vl:+8.0f}       {t.vr:+8.0f}')
    if not t.pid_off:
        put(6, 0, f'Цель, имп/с      {t.vl / 100 * mt:+8.0f}       {t.vr / 100 * mt:+8.0f}')
    put(7, 0, f'Скорость, имп/с  {link.spd_l:+8d}       {link.spd_r:+8d}', B)
    if not t.pid_off and (t.vl or t.vr):
        el = (link.spd_l - t.vl / 100 * mt) / (mt / 100)
        er = (link.spd_r - t.vr / 100 * mt) / (mt / 100)
        put(8, 0, f'Ошибка, %        {el:+8.1f}       {er:+8.1f}')
    put(9, 0, f'ШИМ, %           {link.pwm_l:+8d}       {link.pwm_r:+8d}')
    put(10, 0, f'Путь борта, имп  {link.enc_l:+8d}       {link.enc_r:+8d}')
    if link.fw7 and not t.pid_off:                       # v12: работает ли регулятор борта
        put(11, 0, f'Регулятор: левый — {FB_TEXT[link.fb_l]};  правый — {FB_TEXT[link.fb_r]}',
            B if (link.fb_l or link.fb_r) else 0)
    # ---- каждое колесо ----
    if not link.wheels_ok:
        put(12, 0, 'Колёса по отдельности: нет кадра 0x5C — на Uno не robot_uno_usb_ver_8', B)
    else:
        cmd = (t.vl, t.vr, t.vl, t.vr)
        put(12, 0, 'Колесо           ' + ''.join(f'{n:>9s}' for n in WHEEL_NAMES) + '   (П — переднее, З — заднее)')
        put(13, 0, 'Импульсы         ' + ''.join(f'{c:+9d}' for c in t.counts(link)))
        put(14, 0, 'Скорость, имп/с  ' + ''.join(f'{v:+9d}' for v in link.wheel_tps), B)
        marks = []
        for i in range(4):
            if link.wheel_bad[i]:
                marks.append('НЕИСПР.')
            elif cmd[i] and link.wheel_tps[i] * cmd[i] < 0 and abs(link.wheel_tps[i]) > 30:
                marks.append('ЗНАК!')
            elif cmd[i] and abs(link.wheel_tps[i]) < 5 and abs(link.wheel_tps[i ^ 2]) > 100:
                marks.append('МОЛЧИТ')
            else:
                marks.append('OK')
        put(15, 0, 'Энкодер          ' + ''.join(f'{m:>9s}' for m in marks),
            B if any(m != 'OK' for m in marks) else 0)
        put(16, 0, 'Перед − зад:  ' + '   '.join(f'{side} борт {compare(link.wheel_tps[k], link.wheel_tps[k + 2])}'
                                               for k, side in ((0, 'левый'), (1, 'правый'))))
    st = [n for n, b in (('нет команд', ST_NO_CMD), ('ПРЕПЯТСТВИЕ впереди', ST_OBSTACLE), ('ошибка CRC', ST_BAD_CRC),
                         ('слева близко', ST_OBST_L), ('справа близко', ST_OBST_R), ('сонар не отвечает', ST_SONAR_ERR),
                         ('нет MPU-6050', ST_IMU_ERR),
                         ('борт едет БЕЗ ЭНКОДЕРОВ' if link.fw7 else 'ЗАКЛИНИЛО — борт выключен (пробел)', ST_STALL))
          if link.status & b]
    f = lambda d: 'нет!' if d == 0 else f'{d:3d}'           # noqa: E731
    son = (f'Сонары: Л {f(link.dist_l)} | Ц {f(link.dist)} | П {f(link.dist_r)} см' if link.sonars_on
           else 'Сонары: не установлены (USE_SONARS = false)')
    put(17, 0, f'{son} | гироскоп {link.gz / 131:+6.1f} °/с')
    put(18, 0, 'Статус: ' + (', '.join(st) or 'норма'), B if link.status & (ST_STALL | ST_OBSTACLE) else 0)
    names = ['нижний', 'средний', 'захват']
    put(19, 0, 'Рука: ' + '   '.join(f'{n} {a:5.1f}°' for n, a in zip(names, t.arm[1:]))
        + ('' if pad is None else f'   | пульт: {"OK" if pad.connected else "не найден"}')
        + ('   | ЗАПИСЬ motor_log_5.csv' if t.log else ''))
    put(20, 0, '» ' + t.msg, B)
    for i, line in enumerate([
            '↑↓ вперёд/назад  ←→ поворот одним бортом  < > (Б Ю) то же назад  пробел СТОП  1…9,0 / +− скорость',
            'L / R — один борт (Shift — назад)  P — ПИД вкл/выкл  Z — обнулить колёса  K — запись таблицы',
            'Рука: Q/A поворот  W/S нижний  E/D средний  O/C захват  H домой      X — выход']):
        put(21 + i, 0, line, curses.A_DIM)
    scr.refresh()


def compare(front, rear):
    """Разница переднего и заднего колеса борта, % от большего; пусто, пока борт почти стоит."""
    m = max(abs(front), abs(rear))
    if m < 50:
        return '—'
    if front * rear < 0:
        return 'крутятся в РАЗНЫЕ стороны!'
    d = (front - rear) / m * 100
    return f'{d:+5.1f} %' + ('  много!' if abs(d) > 10 else '')


def run(scr, t, link, pad, sim):
    curses.curs_set(0)
    scr.nodelay(True)
    scr.keypad(True)
    dt = 1.0 / LOOP_HZ
    while True:
        t0 = time.monotonic()
        while True:
            try:
                k = scr.get_wch()
            except curses.error:
                break
            if k in ('x', 'X', 'ч', 'Ч'):
                return
            t.key(k, link)
        t.step_pad(pad, dt)
        if link.status & ST_STALL and not link.fw7 and (t.vl or t.vr):   # только ver_5/6: борт выключен
            t.vl = t.vr = 0
            t.last_move = None
            t.msg = 'ЗАКЛИНИЛО: колесо стоит при большом ШИМ или энкодер считает не в ту сторону. Стоп.'
        t.step_arm(dt)
        link.send(t.vl, t.vr, t.arm)
        link.poll()
        t.write_log(link)
        draw(scr, t, link, pad, sim)
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def main():
    ap = argparse.ArgumentParser(description='Test_5: тест моторов и 4 энкодеров, поворот одним бортом (ручной режим)')
    ap.add_argument('port', nargs='?', help='порт Uno (по умолчанию ищется сам)')
    ap.add_argument('--calib', default=CALIB_DIR, help='папка с pid.json')
    ap.add_argument('--no-pad', action='store_true', help='без пульта')
    ap.add_argument('--sim', action='store_true', help='без робота (нужен sim_ver_13.py и OpenCV)')
    ap.add_argument('--dead', choices=WHEEL_NAMES, help='симуляция: энкодер этого колеса не считает')
    a = ap.parse_args()
    if a.sim:
        import sys
        sys.path.append(os.path.dirname(HERE))          # sim_ver_13.py рядом или в папке комплекса выше
        from sim_ver_13 import SimSerial, SimWorld
        w = SimWorld(1, obstacles=False)
        w.boxes = []
        w.no_sonars = True
        w.dead_wheel = WHEEL_NAMES.index(a.dead) if a.dead else None
        link = Link(SimSerial(w))
    else:
        link = Link.open_real(a.port)
    params = apply_pid(link, a.calib)                    # v12: только calib/pid.json; замер — в EEPROM Uno
    pad = None
    if not a.no_pad:
        try:
            from gamepad_ver_13 import Gamepad
            pad = Gamepad(a.calib).start()
        except ImportError:
            pass
    t = Tester(params)
    try:
        curses.wrapper(run, t, link, pad, a.sim)
    except KeyboardInterrupt:
        pass
    finally:
        t.vl = t.vr = 0
        t.set_arm(HOME)
        link.flags = 0
        t_end = time.monotonic() + 3
        while any(abs(x - y) > 0.5 for x, y in zip(t.arm[1:], t.arm_target[1:])) and time.monotonic() < t_end:
            t.step_arm(1 / LOOP_HZ)
            link.send(0, 0, t.arm)
            time.sleep(1 / LOOP_HZ)
        link.send(0, 0, t.arm)
        if t.log:
            t.log[0].close()
        print('Стоп. Рука в исходной позе.' + (' Таблица: motor_log_5.csv' if t.log else ''))


if __name__ == '__main__':
    main()
