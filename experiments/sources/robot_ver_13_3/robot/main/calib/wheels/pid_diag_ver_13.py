#!/usr/bin/env python3
"""
pid_diag_ver_13.py — ДИАГНОСТИКА И КАЛИБРОВКА РЕГУЛЯТОРА КОЛЁС (комплекс 13, Uno robot_uno_usb_ver_8; с ver_7 тоже работает).

Что делает (сам, без клавиш, около полутора минут):
  1. Связь и прошивка: какая прошивка, откуда настройки (EEPROM или по умолчанию).
  2. Энкодеры в покое: не считают ли сами (помехи, плохой контакт).
  3. Каждый борт отдельно БЕЗ регулятора (как ручной режим с P): какие энкодеры отзываются,
     в какую сторону считают, не перепутаны ли энкодеры бортов, не молчит ли какой-то.
  4. Замер моторов: ШИМ 0…100 % по шагам — с какого ШИМ борт трогается и сколько импульсов
     в секунду даёт на каждый процент. Отсюда упреждение регулятора и MAX_TPS.
  5. Запись найденного в EEPROM Uno (знаки энкодеров, замер) — с --save или после вопроса.
  6. Проверка регулятора: ступеньки скорости вперёд, назад, разворот, медленно; для каждой —
     точность, время разгона, качание, работал ли регулятор или борт ехал без обратной связи.
  7. Итог: список «что не так и что сделать» и файл отчёта diag_logs/pid_diag_<дата>.txt —
     его можно прислать целиком (в нём и итог, и сырая телеметрия 20 раз в секунду).

Перед запуском: остановить robot_main / Test_4 (порт Uno держит только одна программа).
РОБОТ НА ПОДСТАВКУ, колёса в воздухе: в шаге 4 моторы крутятся до 100 % ШИМ.

    python3 pid_diag_ver_13.py              # полная проверка на подставке, в конце спросит про запись
    python3 pid_diag_ver_13.py --save       # то же и сразу записать в EEPROM Uno
    python3 pid_diag_ver_13.py --floor      # только шаг 6 на полу (короткие ступеньки, ~1 м пути)
    python3 pid_diag_ver_13.py --show       # показать настройки Uno и выйти
    python3 pid_diag_ver_13.py --reset      # стереть настройки в EEPROM Uno (значения по умолчанию)
    python3 pid_diag_ver_13.py --sim        # на модели, без робота (нужны sim_ver_13.py и OpenCV)
    python3 pid_diag_ver_13.py /dev/ttyACM0 # порт явно

С прошивкой ver_6 (комплекс 11) работают шаги 1–4: так можно проверить энкодеры ДО перепрошивки.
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
import datetime
import json
import os
import statistics
import sys
import time

from robot_common_ver_13 import (ACT_ERASE, ACT_SAVE, FB_TEXT, FLAG_PID_OFF, HOME, PAR_ACTION, WHEEL_NAMES, Link,
                                 load_pid_overrides)

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 0.05
SIDE_NAME = ('левый', 'правый')
WHEEL_FULL = ('переднее левое (ПЛ)', 'переднее правое (ПП)', 'заднее левое (ЗЛ)', 'заднее правое (ЗП)')
WHEEL_PINS = ('жёлтый D2 / зелёный A0', 'жёлтый D3 / зелёный A1', 'жёлтый A2 / зелёный A3', 'жёлтый D10 / зелёный D13')
MOVE_TPS = 60          # имп/с: «колесо крутится»
V6_MASK = 0b01010      # ENC_INVERT в скетче ver_6: правые инвертированы


class Diag:
    def __init__(self, link, args):
        self.link, self.args = link, args
        self.lines, self.rows, self.findings = [], [], []
        self.t0 = time.monotonic()
        self.mask = None           # текущая маска энкодеров на Uno
        self.new_mask = None       # найденная
        self.wheel_side = [i & 1 for i in range(4)]     # какому борту принадлежит вывод колеса
        self.wheel_flip = [False] * 4                    # знак вывода надо поменять
        self.wheel_ok = [True] * 4
        self.calib = None          # dict start_l ... max_tps

    # ---------- вывод ----------
    def say(self, text=''):
        print(text, flush=True)
        self.lines.append(text)

    def find(self, level, text, todo=''):
        self.findings.append((level, text, todo))
        self.say(f'  [{level}] {text}' + (f'\n        → {todo}' if todo else ''))

    # ---------- связь ----------
    def run_for(self, sec, vl=0, vr=0, pid=True, label=''):
        """Слать команду sec секунд (каждые 50 мс, как robot_main), собирать телеметрию."""
        link = self.link
        link.flags = 0 if pid else FLAG_PID_OFF
        out = []
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            t1 = time.monotonic()
            link.send(vl, vr, HOME)
            link.poll()
            r = dict(t=t1 - self.t0, label=label, vl=vl, vr=vr, pid=int(pid), spd_l=link.spd_l, spd_r=link.spd_r,
                     pwm_l=link.pwm_l, pwm_r=link.pwm_r, fb_l=link.fb_l, fb_r=link.fb_r, status=link.status,
                     w=list(link.wheel_tps), cnt=list(link.wheel_cnt), health=link.health,
                     age=time.monotonic() - link.last_tlm if link.last_tlm else 99)
            out.append(r)
            self.rows.append(r)
            time.sleep(max(0.0, DT - (time.monotonic() - t1)))
        return out

    @staticmethod
    def tail(rows, sec):
        if not rows:
            return []
        t_end = rows[-1]['t']
        return [r for r in rows if r['t'] >= t_end - sec]

    def reset_flags(self):
        """«P дважды»: снять отметки неисправных энкодеров и «без обратной связи»."""
        self.run_for(0.15, 0, 0, pid=False)
        self.run_for(0.15, 0, 0, pid=True)

    # ---------- 1. связь ----------
    def step_link(self):
        self.say('=== 1. Связь с Uno и прошивка ===')
        rows = self.run_for(1.5, 0, 0, pid=True)
        link = self.link
        if not link.last_tlm or rows[-1]['age'] > 0.5:
            self.find('ПРОБЛЕМА', 'Нет телеметрии от Uno.', 'Проверьте USB-кабель, что прошивка залита и что порт не занят robot_main/Test_4.')
            return False
        if not link.enc_ok:
            self.find('ПРОБЛЕМА', 'На Uno прошивка без энкодеров.', 'Залейте robot_uno_usb_ver_8.')
            return False
        if not link.wheels_ok:
            self.find('ПРОБЛЕМА', 'Нет кадра колёс 0x5C (прошивка ver_5?).', 'Залейте robot_uno_usb_ver_8.')
            return False
        self.fw7 = link.fw7
        if self.fw7:
            cfg = link.request_config(1.5)
            if cfg is None:
                self.find('ПРОБЛЕМА', 'Прошивка ver_7/8, но кадр настроек 0x5D не пришёл.', 'Перезапустите программу; повторится — пришлите отчёт.')
                return False
            self.cfg = cfg
            self.mask = int(cfg['enc_mask'])
            self.say(f'  Прошивка ver_{cfg["fw"]:.0f}, настройки {"из EEPROM" if cfg["eeprom"] else "ПО УМОЛЧАНИЮ (в EEPROM пусто)"}')
            self.say(f'  kp {cfg["kp"]:.2f}  ki {cfg["ki"]:.2f}  kd {cfg["kd"]:.2f}  kf {cfg["kf"]:.2f}  '
                     f'MAX_TPS {cfg["max_tps"]:.0f}  разгон {cfg["accel"]:.0f} %/с  FB_MS {cfg["stall_ms"]:.0f} мс')
            self.say(f'  старт Л {cfg["start_l"]:.1f} % / П {cfg["start_r"]:.1f} %, наклон Л {cfg["slope_l"]:.1f} / '
                     f'П {cfg["slope_r"]:.1f} имп/с на 1 %, маска энкодеров {self.mask:05b}')
        else:
            self.cfg = None
            self.mask = V6_MASK
            self.find('ВНИМАНИЕ', 'На Uno не ver_7/8 (похоже, ver_6). Проверю энкодеры и моторы (шаги 2–4), '
                      'регулятор и запись в EEPROM — только с ver_7/8.', 'Залейте robot_uno_usb_ver_8.ino и запустите ещё раз.')
        over = load_pid_overrides(self.args.calib)
        clash = {k: v for k, v in over.items() if k in ('max_tps', 'kf', 'start_l', 'start_r', 'slope_l', 'slope_r', 'enc_mask')}
        if clash:
            self.find('ВНИМАНИЕ', f'В {os.path.join(self.args.calib, "pid.json")} записано {clash}: robot_main и Test_4 '
                      'отправят это на Uno при запуске поверх замера из EEPROM.',
                      'При записи (--save) эти строки уберу из pid.json сам (копия — pid.json.bak).')
        return True

    # ---------- 2. покой ----------
    def step_rest(self):
        self.say('=== 2. Энкодеры в покое (1 с, моторы стоят) ===')
        rows = self.run_for(1.2, 0, 0, pid=False, label='покой')
        c0, c1 = rows[2]['cnt'], rows[-1]['cnt']
        bad = [i for i in range(4) if abs(c1[i] - c0[i]) > 4]
        if bad:
            for i in bad:
                self.find('ВНИМАНИЕ', f'Энкодер {WHEEL_FULL[i]} считает, когда колесо стоит ({c1[i] - c0[i]:+d} имп. за 1 с).',
                          'Помеха или дребезг контакта: проверьте разъём, отведите провод от силовых M+/M−, '
                          'скрутите сигнальный провод с чёрным GND.')
        else:
            self.say('  Все 4 энкодера стоят — помех нет.')

    # ---------- 3. каждый борт отдельно ----------
    def step_sides(self):
        pwm = self.args.pwm
        self.say(f'=== 3. Каждый борт отдельно БЕЗ регулятора (ШИМ {pwm} %, вперёд) ===')
        self.say('  Смотрите на колёса: должен крутиться ВПЕРЁД только названный борт.')
        M = []
        for s in (0, 1):
            self.say(f'  … крутится {SIDE_NAME[s].upper()} борт')
            rows = self.run_for(1.8, pwm if s == 0 else 0, pwm if s == 1 else 0, pid=False, label=f'борт {s}')
            last = self.tail(rows, 0.8)
            M.append([statistics.mean(r['w'][i] for r in last) for i in range(4)])
            self.run_for(0.7, 0, 0, pid=False)
        self.say('  Скорость колёс, имп/с:      ' + ''.join(f'{n:>8s}' for n in WHEEL_NAMES))
        for s in (0, 1):
            self.say(f'    крутится {SIDE_NAME[s]:6s} борт:   ' + ''.join(f'{v:+8.0f}' for v in M[s]))
        self.M = M
        # разбор
        crossed = []
        for i in range(4):
            own, other = i & 1, 1 - (i & 1)
            a_own, a_oth = abs(M[own][i]), abs(M[other][i])
            if max(a_own, a_oth) < MOVE_TPS:
                self.wheel_ok[i] = False
                self.find('ПРОБЛЕМА', f'Энкодер {WHEEL_FULL[i]} молчит (ни один борт не даёт импульсов).',
                          f'Проверьте провода энкодера ({WHEEL_PINS[i]}, синий V и чёрный G на ряду G-V-S шилда), '
                          'гнёзда дюпонов. Если колесо при этом не крутилось — проверьте мотор.')
                continue
            if a_own >= MOVE_TPS and a_oth < MOVE_TPS:
                self.wheel_side[i] = own
                val = M[own][i]
            elif a_oth >= MOVE_TPS and a_own < MOVE_TPS:
                self.wheel_side[i] = other
                crossed.append(i)
                val = M[other][i]
            else:
                self.find('ВНИМАНИЕ', f'Энкодер {WHEEL_FULL[i]} отзывается на оба борта ({M[0][i]:+.0f} / {M[1][i]:+.0f}).',
                          'Робот стоит на полу (борта тянут друг друга)? Поставьте на подставку и повторите.')
                self.wheel_side[i] = own if a_own >= a_oth else other
                val = M[self.wheel_side[i]][i]
            self.wheel_flip[i] = val < 0
        # перепутаны борта?
        ok_wheels = [i for i in range(4) if self.wheel_ok[i]]
        self.swap = False
        if crossed:
            if set(crossed) == set(ok_wheels) and {i & 1 for i in crossed} == {0, 1}:
                self.swap = True
                self.find('ПРОБЛЕМА', 'Энкодеры бортов перепутаны: левые колёса стоят на выводах правых и наоборот. '
                          'С ver_6 это выключало борт.', 'Исправлю записью в EEPROM (бит 4 маски). Или переставьте разъёмы энкодеров между бортами.')
            else:
                for i in crossed:
                    self.wheel_ok[i] = False
                    self.find('ПРОБЛЕМА', f'Энкодер на выводах колеса {WHEEL_FULL[i]} на самом деле от {SIDE_NAME[1 - (i & 1)]} борта.',
                              'Переставьте разъёмы энкодеров так, чтобы каждый стоял на выводах своего колеса (таблица 3.3 README).')
        # знаки (при перепутанных бортах знаки меняются у всех — это часть той же ошибки)
        if self.swap and any(self.wheel_flip[i] for i in ok_wheels):
            self.say('  Знаки энкодеров при перепутанных бортах тоже другие — исправлю вместе с бортами.')
        for i in ([] if self.swap else ok_wheels):
            if self.wheel_flip[i]:
                self.find('ПРОБЛЕМА', f'Энкодер {WHEEL_FULL[i]} считает НАЗАД при езде вперёд (знак). С ver_6 это выключало борт.',
                          'Исправлю записью знака в EEPROM (маска энкодеров). Или поменяйте местами жёлтый и зелёный провод.')
        cur = self.mask if self.mask is not None else V6_MASK
        nm = cur & 0x0F
        for i in range(4):
            if self.wheel_ok[i] and self.wheel_flip[i]:
                nm ^= (1 << i)
        self.new_mask = nm | (0x10 if (self.swap ^ bool(cur & 0x10)) else 0)
        # перед/зад
        for s in (0, 1):
            ws = [i for i in ok_wheels if self.wheel_side[i] == s]
            if len(ws) == 2:
                a, b = (abs(M[s][i]) for i in ws)
                if max(a, b) > MOVE_TPS and abs(a - b) / max(a, b) > 0.15:
                    self.find('ВНИМАНИЕ', f'{SIDE_NAME[s].capitalize()} борт: колёса отличаются на {abs(a - b) / max(a, b) * 100:.0f} % '
                              f'({a:.0f} и {b:.0f} имп/с) на подставке.',
                              'Энкодер теряет импульсы (контакт, канал B) или колесо туго крутится/трётся.')
            if not ws:
                self.find('ПРОБЛЕМА', f'У {SIDE_NAME[s]}о борта нет ни одного рабочего энкодера: регулятор на нём работать не будет, '
                          'борт поедет без обратной связи.', 'Сначала почините энкодеры (см. выше).')
        if all(self.wheel_ok) and not crossed and not any(self.wheel_flip):
            self.say('  Все энкодеры на своих местах и считают в нужную сторону.')

    def side_tps(self, w):
        """Скорость бортов по колёсам с учётом найденных знаков и принадлежности."""
        out = []
        for s in (0, 1):
            v = [(-w[i] if self.wheel_flip[i] else w[i]) for i in range(4) if self.wheel_ok[i] and self.wheel_side[i] == s]
            out.append(statistics.mean(v) if v else 0.0)
        return out

    # ---------- 4. замер моторов ----------
    def step_sweep(self):
        self.say('=== 4. Замер моторов: ШИМ 0…100 % обоими бортами без регулятора ===')
        levels = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90, 100]
        pts = [[], []]
        for p in levels:
            rows = self.run_for(0.55, p, p, pid=False, label=f'замер {p}')
            last = self.tail(rows, 0.25)
            sp = [statistics.mean(self.side_tps(r['w'])[s] for r in last) for s in (0, 1)]
            for s in (0, 1):
                pts[s].append((p, sp[s]))
        self.run_for(0.8, 0, 0, pid=False)
        self.say('  ШИМ, %         ' + ''.join(f'{p:6d}' for p in levels))
        for s in (0, 1):
            self.say(f'  {SIDE_NAME[s]:6s}, имп/с  ' + ''.join(f'{v:6.0f}' for _, v in pts[s]))
        res = {}
        for s in (0, 1):
            k = 'l' if s == 0 else 'r'
            mv = [(p, v) for p, v in pts[s] if v > 40]
            if not mv:
                self.find('ПРОБЛЕМА', f'{SIDE_NAME[s].capitalize()} борт не дал скорости ни на одном ШИМ (по энкодерам).',
                          'Если колёса крутились — энкодеры борта не работают; если нет — проверьте моторы и клеммник.')
                return None
            start = mv[0][0]
            fit = [(p, v) for p, v in mv if p >= start + 5] or mv
            if len(fit) >= 3:
                n = len(fit)
                mp, mvv = sum(p for p, _ in fit) / n, sum(v for _, v in fit) / n
                a = sum((p - mp) * (v - mvv) for p, v in fit) / max(1e-9, sum((p - mp) ** 2 for p, _ in fit))
                b = mvv - a * mp
                p0 = -b / a if a > 0 else start
            else:
                a, p0 = mv[-1][1] / max(1, 100 - start), start
            p0 = max(0.0, min(float(start), p0))
            vmax = pts[s][-1][1]
            res[f'start_{k}'] = round(p0, 1)
            res[f'slope_{k}'] = round(max(1.0, a), 1)
            res[f'trog_{k}'] = start
            res[f'vmax_{k}'] = vmax
            self.say(f'  {SIDE_NAME[s]:6s} борт: трогается с {start} % ШИМ, упреждение: старт {p0:.1f} %, '
                     f'наклон {a:.1f} имп/с на 1 %, при 100 % — {vmax:.0f} имп/с ({vmax / 469 * 60:.0f} об/мин колеса)')
            if start >= 45:
                self.find('ВНИМАНИЕ', f'{SIDE_NAME[s].capitalize()} борт трогается только с {start} % ШИМ.',
                          'Тугой редуктор/колесо или низкое напряжение АКБ. Регулятор справится (упреждение это учтёт), '
                          'но медленная езда будет рывками.')
        mt = int(0.8 * min(res['vmax_l'], res['vmax_r']) // 10 * 10)
        res['max_tps'] = mt
        diff = abs(res['vmax_l'] - res['vmax_r']) / max(res['vmax_l'], res['vmax_r'])
        self.say(f'  MAX_TPS (скорость при команде 100 %) = 0,8 × медленного борта = {mt} имп/с '
                 f'(запас на нагрузку пола). Борта отличаются на {diff * 100:.0f} %.')
        if self.cfg and abs(self.cfg['max_tps'] - mt) > 0.15 * mt:
            self.say(f'  Сейчас на Uno MAX_TPS {self.cfg["max_tps"]:.0f}: команда 100 % '
                     + ('недостижима — регулятор упирался бы в 100 % ШИМ.' if self.cfg['max_tps'] > mt else 'заметно медленнее возможного.'))
        self.calib = res
        return res

    # ---------- 5. запись ----------
    def params_to_send(self):
        c = self.calib or {}
        p = {'enc_mask': self.new_mask}
        for k in ('start_l', 'start_r', 'slope_l', 'slope_r', 'max_tps'):
            if k in c:
                p[k] = c[k]
        return p

    def apply(self, save):
        link = self.link
        p = self.params_to_send()
        for _ in range(2):
            link.send_params(p)
            self.run_for(0.1, 0, 0, pid=True)
        if save:
            link.send_raw_param(PAR_ACTION, ACT_SAVE)
            self.run_for(0.2, 0, 0, pid=True)
        cfg = link.request_config(1.5)
        if cfg is None:
            self.find('ПРОБЛЕМА', 'Uno не прислала настройки после записи.', 'Повторите pid_diag --save.')
            return False
        bad = [k for k, v in p.items() if abs(cfg[k] - v) > (0.11 if k != 'max_tps' else 1)]
        if bad:
            self.find('ПРОБЛЕМА', f'Uno не приняла: {bad}.', 'Повторите; если снова — пришлите отчёт.')
            return False
        self.cfg = cfg
        if save:
            if cfg['eeprom']:
                self.say(f'  Записано в EEPROM Uno: {p}. Перепрошивать не нужно, настройки переживут перезагрузку.')
                self.findings = [('ИСПРАВЛЕНО', t, 'записано в EEPROM Uno') if todo.startswith('Исправлю') else (l, t, todo)
                                 for l, t, todo in self.findings]
                self.fix_pid_json()
            else:
                self.find('ПРОБЛЕМА', 'Uno не подтвердила запись в EEPROM.', 'Повторите pid_diag --save.')
        else:
            self.say(f'  Применено до перезагрузки Uno (не в EEPROM): {p}')
        return True

    def fix_pid_json(self):
        path = os.path.join(self.args.calib, 'pid.json')
        if not os.path.exists(path):
            return
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
        drop = [k for k in ('max_tps', 'deadband', 'kf', 'start_l', 'start_r', 'slope_l', 'slope_r', 'enc_mask') if k in d]
        if not drop:
            return
        with open(path + '.bak', 'w', encoding='utf-8') as f:
            json.dump(d, f, ensure_ascii=False, indent=1)
        for k in drop:
            d.pop(k)
        with open(path, 'w', encoding='utf-8') as f:
            json.dump(d, f, ensure_ascii=False, indent=1)
        self.say(f'  Из {path} убрано {drop} (копия — pid.json.bak): теперь их берут из EEPROM Uno.')

    # ---------- 6. регулятор ----------
    def step_closed(self, floor):
        link = self.link
        mt = self.cfg['max_tps']
        self.say(f'=== 6. Проверка регулятора {"НА ПОЛУ" if floor else "на подставке"} (MAX_TPS {mt:.0f} имп/с) ===')
        if floor:
            tests = [('вперёд 20 %', 20, 20, 1.5), ('вперёд 40 %', 40, 40, 1.2), ('назад 30 %', -30, -30, 1.2),
                     ('разворот 30 %', 30, -30, 1.5), ('медленно 8 %', 8, 8, 2.0)]
        else:
            tests = [('вперёд 20 %', 20, 20, 2.0), ('вперёд 50 %', 50, 50, 2.0), ('вперёд 90 %', 90, 90, 2.0),
                     ('назад 40 %', -40, -40, 2.0), ('разворот 40 %', 40, -40, 2.0), ('дуга 50/25 %', 50, 25, 2.0),
                     ('медленно 6 %', 6, 6, 2.5)]
        self.reset_flags()
        self.say('  Тест              борт  цель  скорость  ошибка  разгон до 90 %  качание  ШИМ   регулятор')
        all_ok = True
        for name, vl, vr, dur in tests:
            rows = self.run_for(dur, vl, vr, pid=True, label=name)
            last = self.tail(rows, 0.6)
            for s, pct in ((0, vl), (1, vr)):
                key = 'spd_l' if s == 0 else 'spd_r'
                tgt = pct * mt / 100
                mean = statistics.mean(r[key] for r in last)
                sd = statistics.pstdev(r[key] for r in last)
                pwm = statistics.mean(r['pwm_l' if s == 0 else 'pwm_r'] for r in last)
                fbs = [r['fb_l' if s == 0 else 'fb_r'] for r in rows]
                fb = max(fbs, key=fbs.count) if fbs else 0
                fb_any = max(fbs) if fbs else 0
                t90 = next((r['t'] - rows[0]['t'] for r in rows if abs(r[key]) >= 0.9 * abs(tgt) and r[key] * tgt > 0), None)
                err = (mean - tgt) / max(abs(tgt), 0.05 * mt) * 100
                ok = abs(err) < 10 and fb == 0 and t90 is not None and t90 < 1.0 and sd < 0.15 * abs(tgt) + 15
                all_ok &= ok
                self.say(f'  {name:16s}  {SIDE_NAME[s][:4]:4s} {tgt:+6.0f} {mean:+8.0f} {err:+7.1f} %  '
                         f'{(f"{t90:.2f} с" if t90 is not None else "не вышел"):>12s}  {sd:6.0f}  {pwm:+4.0f} %  '
                         f'{FB_TEXT[fb] if fb else ("OK" if not fb_any else "OK (был сбой)")}' + ('' if ok else '   ← !'))
                if fb == 1:
                    self.find('ПРОБЛЕМА', f'«{name}», {SIDE_NAME[s]} борт: энкодеры не подтвердили движение — борт ехал без регулятора.',
                              'Энкодеры борта молчат или колёса не крутятся (см. шаг 3). Ручной режим при этом работает как с P.')
                elif fb == 2:
                    self.find('ПРОБЛЕМА', f'«{name}», {SIDE_NAME[s]} борт: энкодер считает не в ту сторону — борт ехал без регулятора.',
                              'Запустите pid_diag_ver_13.py --save (на подставке): он запишет верные знаки.')
                elif t90 is None or abs(err) >= 10:
                    if abs(pwm) >= 97:
                        self.find('ВНИМАНИЕ', f'«{name}», {SIDE_NAME[s]} борт: не хватает мотора (ШИМ 100 %, скорость {mean:+.0f} из {tgt:+.0f}).',
                                  'MAX_TPS больше, чем моторы дают под нагрузкой: pid_diag --save на подставке его уменьшит; '
                                  'на полу можно ещё уменьшить в calib/pid.json (max_tps). Или зарядите АКБ.')
                    elif abs(pct) < 10:
                        self.find('ВНИМАНИЕ', f'«{name}», {SIDE_NAME[s]} борт: на очень малой скорости ошибка {err:+.0f} %.',
                                  'Для JGA25 по два на борт это нормально (трение на старте); ехать медленнее 10 % не стоит.')
                    else:
                        self.find('ПРОБЛЕМА', f'«{name}», {SIDE_NAME[s]} борт: скорость {mean:+.0f} вместо {tgt:+.0f} ({err:+.0f} %).',
                                  'Пришлите этот отчёт.')
                elif t90 >= 1.0:
                    self.find('ВНИМАНИЕ', f'«{name}», {SIDE_NAME[s]} борт: медленный разгон ({t90:.1f} с).',
                              'Проверьте разгон (accel) и замер упреждения (pid_diag --save).')
                elif sd >= 0.15 * abs(tgt) + 15:
                    self.find('ВНИМАНИЕ', f'«{name}», {SIDE_NAME[s]} борт: скорость качается (±{sd:.0f} имп/с).',
                              'Уменьшите kp и ki (calib/pid.json, например kp 0.3, ki 1.5) или проверьте контакты энкодеров.')
            self.run_for(0.6, 0, 0, pid=True, label='стоп')
        if all_ok:
            self.say('  Регулятор держит скорость на всех ступеньках.')
        return all_ok

    # ---------- итог ----------
    def summary(self):
        self.say('=== ИТОГ ===')
        if not getattr(self, 'fw7', True):          # ver_6: в EEPROM записать нельзя
            self.findings = [(l, t, 'После прошивки robot_uno_usb_ver_8 это исправит pid_diag_ver_13.py --save.'
                              + todo.split('.', 1)[1] if todo.startswith('Исправлю') else todo) for l, t, todo in self.findings]
        probs = [f for f in self.findings if f[0] == 'ПРОБЛЕМА']
        warns = [f for f in self.findings if f[0] == 'ВНИМАНИЕ']
        fixed = [f for f in self.findings if f[0] == 'ИСПРАВЛЕНО']
        if not probs and not warns:
            self.say('  Всё в порядке: энкодеры, моторы и регулятор работают.')
        for n, (lvl, text, todo) in enumerate(probs + warns + fixed, 1):
            self.say(f'  {n}. [{lvl}] {text}' + (f' → {todo}' if todo else ''))

    def save_report(self):
        d = os.path.join(LOG_DIR, 'pid_diag')
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, 'pid_diag_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + '.txt')
        with open(path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(self.lines) + '\n\n')
            f.write('# Сырая телеметрия (20 Гц): t;тест;команда Л;команда П;регулятор;скорость Л;скорость П;ШИМ Л;ШИМ П;'
                    'обр.связь Л;обр.связь П;статус;' + ';'.join(f'скорость {n}' for n in WHEEL_NAMES) + ';'
                    + ';'.join(f'имп. {n}' for n in WHEEL_NAMES) + ';исправность\n')
            for r in self.rows:
                f.write(f'{r["t"]:.2f};{r["label"]};{r["vl"]};{r["vr"]};{r["pid"]};{r["spd_l"]};{r["spd_r"]};{r["pwm_l"]};'
                        f'{r["pwm_r"]};{r["fb_l"]};{r["fb_r"]};{r["status"]};' + ';'.join(str(v) for v in r['w']) + ';'
                        + ';'.join(str(v) for v in r['cnt']) + f';{r["health"]}\n')
        return path


def open_link(args):
    if args.sim:
        sys.path.append(os.path.dirname(HERE))
        from sim_ver_13 import SimSerial, SimWorld
        w = SimWorld(1, obstacles=False)
        with w.lock:
            w.x, w.z, w.th = 3.0, 2.5, 0.0
            w.boxes = []
        w.no_sonars = True
        if args.sim_dead:
            w.dead_wheel = WHEEL_NAMES.index(args.sim_dead)
        return Link(SimSerial(w))
    return Link.open_real(args.port)


def ask(text, args):
    if args.yes or not sys.stdin.isatty():
        return True
    try:
        return input(text).strip().lower() in ('д', 'да', 'y', 'yes', 'l')
    except EOFError:
        return False


def main():
    ap = argparse.ArgumentParser(description='Диагностика и калибровка регулятора колёс (комплекс 12)')
    ap.add_argument('port', nargs='?', help='порт Uno (по умолчанию ищется сам)')
    ap.add_argument('--save', action='store_true', help='записать найденное в EEPROM Uno без вопроса')
    ap.add_argument('--floor', action='store_true', help='только проверка регулятора, короткие ступеньки на полу')
    ap.add_argument('--show', action='store_true', help='показать настройки Uno и выйти')
    ap.add_argument('--reset', action='store_true', help='стереть настройки в EEPROM Uno')
    ap.add_argument('--yes', action='store_true', help='не задавать вопросов (подставка проверена)')
    ap.add_argument('--pwm', type=int, default=50, help='ШИМ проверки бортов в шаге 3, %% (по умолчанию 50)')
    ap.add_argument('--calib', default=CALIB_DATA_DIR, help='папка калибровок (pid.json)')
    ap.add_argument('--sim', action='store_true', help='на модели, без робота')
    ap.add_argument('--sim-dead', choices=WHEEL_NAMES, help='модель: энкодер этого колеса молчит')
    args = ap.parse_args()

    if not (args.show or args.reset):
        if args.floor:
            msg = 'Робот НА ПОЛУ: освободите 1,5 м впереди и по бокам. Enter — начать, Ctrl+C — отмена. '
        else:
            msg = 'Робот НА ПОДСТАВКУ, колёса в воздухе (моторы будут крутиться до 100 %). Enter — начать, Ctrl+C — отмена. '
        if not args.yes and sys.stdin.isatty() and not args.sim:
            input(msg)
    link = open_link(args)
    d = Diag(link, args)
    d.say(f'pid_diag_ver_13 — {datetime.datetime.now():%d.%m.%Y %H:%M}' + (' [МОДЕЛЬ]' if args.sim else ''))
    try:
        if not d.step_link():
            d.summary()
            return
        if args.show:
            return
        if args.reset:
            if not d.fw7:
                d.say('Стирать нечего: прошивка не ver_7/8.')
                return
            link.send_raw_param(PAR_ACTION, ACT_ERASE)
            d.run_for(0.2)
            cfg = link.request_config(1.5)
            d.say('EEPROM стёрт, на Uno значения по умолчанию.' if cfg and not cfg['eeprom'] else 'Не удалось стереть — повторите.')
            return
        if not args.floor:
            d.step_rest()
            d.step_sides()
            res = d.step_sweep()
            if d.fw7 and res:
                d.say('=== 5. Запись найденного в Uno ===')
                changed = (d.new_mask != d.mask or any(abs(d.cfg[k] - res[k]) > 0.15 * max(abs(res[k]), 1)
                                                       for k in ('start_l', 'start_r', 'slope_l', 'slope_r', 'max_tps')))
                if not changed and d.cfg['eeprom']:
                    d.say('  В EEPROM уже записано то же самое — записывать не нужно.')
                    d.apply(save=False)
                else:
                    save = args.save or ask('  Записать знаки энкодеров и замер моторов в EEPROM Uno? [д/Н] ', args)
                    d.apply(save=save)
                    if not save:
                        d.find('ВНИМАНИЕ', 'Найденное НЕ записано в EEPROM: после перезагрузки Uno вернутся старые настройки.',
                               'Запустите pid_diag_ver_13.py --save.')
        if d.fw7:
            d.step_closed(args.floor)
        d.summary()
    except KeyboardInterrupt:
        d.say('Прервано.')
    finally:
        link.flags = 0
        for _ in range(3):
            link.send(0, 0, HOME)
            time.sleep(0.05)
        if not (args.show or args.reset):
            path = d.save_report()
            print(f'\nОтчёт: {path}\nПришлите этот файл, если что-то не так.')


if __name__ == '__main__':
    main()
