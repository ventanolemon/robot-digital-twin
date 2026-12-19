#!/usr/bin/env python3
"""
gamepad_ver_13.py — пульт 8BitDo Ultimate 2.4G (USB-приёмник в Pi) для robot_main_ver_13.py.

Почему без библиотек: Linux сам понимает этот пульт (драйвер xpad, приёмник в режиме X-input)
и создаёт /dev/input/js0. Файл читается напрямую: каждое событие — 8 байт
(время, значение, тип, номер). Ничего ставить не нужно, работает и без экрана.

Проверка пульта (сначала включите пульт, переключатель режимов — X-input, приёмник в USB Pi):
    python3 gamepad_ver_13.py          # печатает, что нажато и куда наклонены стики
Если кнопки названы не так (другой режим пульта или другой драйвер) — запишите номера из
вывода этой программы в calib/gamepad.json, например:
    {"buttons": {"A": 0, "B": 1, "X": 3, "Y": 4, "LB": 6, "RB": 7, "BACK": 10, "START": 11, "HOME": 12},
     "axes": {"LX": 0, "LY": 1, "RX": 2, "RY": 3, "HATX": 6, "HATY": 7}}

Раскладка в robot_main_ver_13.py (README_ver_13.md, п. «Пульт»):
  левый стик — езда (плавно), правый стик: ↔ поворот основания руки, ↕ нижний сустав,
  крестовина ↑↓ — средний сустав, A — открыть захват, B — закрыть, X — рука домой,
  Y — что видит зрение, LB/RB — скорость −/+, START — авто, BACK — ручной + стоп, HOME — стоп.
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

import glob
import json
import os
import struct
import threading
import time

JS_EVENT = struct.Struct('<IhBB')          # время мс, значение, тип, номер
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80

# xpad (X-input) — так приёмник 8BitDo определяется в Linux по умолчанию
DEFAULT_MAP = {
    'buttons': {'A': 0, 'B': 1, 'X': 2, 'Y': 3, 'LB': 4, 'RB': 5, 'BACK': 6, 'START': 7, 'HOME': 8,
                'LS': 9, 'RS': 10},
    'axes': {'LX': 0, 'LY': 1, 'LT': 2, 'RX': 3, 'RY': 4, 'RT': 5, 'HATX': 6, 'HATY': 7},
}
DEADZONE = 0.12                             # стики с датчиками Холла почти не «плывут», но всё же


def find_device():
    """Первый /dev/input/js*. Если их несколько — предпочитаем тот, в имени которого 8BitDo/X-Box."""
    devs = sorted(glob.glob('/dev/input/js*'))
    for d in devs:
        try:
            with open(f'/sys/class/input/{os.path.basename(d)}/device/name', encoding='utf-8') as f:
                name = f.read().lower()
            if '8bitdo' in name or 'x-box' in name or 'xbox' in name:
                return d
        except OSError:
            pass
    return devs[0] if devs else None


def device_name(dev):
    try:
        with open(f'/sys/class/input/{os.path.basename(dev)}/device/name', encoding='utf-8') as f:
            return f.read().strip()
    except OSError:
        return '?'


class Gamepad:
    """Фоновое чтение пульта. Состояние: axis(name) −1…1, held(name), pressed(name) — нажали с
    прошлого вызова (каждое нажатие отдаётся один раз). connected — пульт на связи."""

    def __init__(self, calib_dir=None, device=None):
        self.map = {k: dict(v) for k, v in DEFAULT_MAP.items()}
        p = os.path.join(calib_dir or '', 'gamepad.json')
        if calib_dir and os.path.exists(p):
            with open(p, encoding='utf-8') as f:
                user = json.load(f)
            for k in ('buttons', 'axes'):
                self.map[k].update(user.get(k, {}))
        self.device = device
        self.name = ''
        self.connected = False
        self.axes, self.buttons = {}, {}
        self._presses = []
        self._lock = threading.Lock()
        self._run = False
        self.last_event = 0.0

    def start(self):
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
        return self

    def stop(self):
        self._run = False

    def _loop(self):
        while self._run:
            dev = self.device or find_device()
            if dev is None:
                self.connected = False
                time.sleep(1.0)
                continue
            try:
                with open(dev, 'rb', buffering=0) as f:
                    self.name, self.connected = device_name(dev), True
                    while self._run:
                        data = f.read(JS_EVENT.size)
                        if not data or len(data) < JS_EVENT.size:
                            break
                        self._event(*JS_EVENT.unpack(data))
            except OSError:
                pass
            with self._lock:                    # пульт пропал (выключили, приёмник вынули)
                self.connected = False
                self.axes.clear()
                self.buttons.clear()
            time.sleep(1.0)

    def _event(self, t_ms, value, typ, num):
        init = bool(typ & JS_INIT)
        typ &= ~JS_INIT
        with self._lock:
            self.last_event = time.monotonic()
            if typ == JS_AXIS:
                self.axes[num] = value / 32767.0
            elif typ == JS_BUTTON:
                was = self.buttons.get(num, False)
                self.buttons[num] = bool(value)
                if value and not was and not init:
                    self._presses.append(num)

    # ---------- чтение по именам ----------
    def axis(self, name):
        n = self.map['axes'].get(name)
        with self._lock:
            v = self.axes.get(n, 0.0)
        if name in ('LT', 'RT'):                  # курки: −1 отпущен … 1 нажат → 0…1
            return max(0.0, (v + 1) / 2) if n in self.axes else 0.0
        if abs(v) < DEADZONE:
            return 0.0
        return max(-1.0, min(1.0, (v - DEADZONE * (1 if v > 0 else -1)) / (1 - DEADZONE)))

    def held(self, name):
        n = self.map['buttons'].get(name)
        with self._lock:
            return self.buttons.get(n, False)

    def pressed(self):
        """Имена кнопок, нажатых с прошлого вызова (по порядку)."""
        inv = {v: k for k, v in self.map['buttons'].items()}
        with self._lock:
            out, self._presses = [inv.get(n, f'кнопка{n}') for n in self._presses], []
        return out

    def raw(self):
        with self._lock:
            return dict(self.axes), dict(self.buttons)


def main():
    import argparse
    ap = argparse.ArgumentParser(description='Проверка пульта: печатает кнопки и стики')
    ap.add_argument('--device', help='например /dev/input/js0')
    ap.add_argument('--calib', default=CALIB_DATA_DIR)
    a = ap.parse_args()
    dev = a.device or find_device()
    if dev is None:
        raise SystemExit('Пульт не найден: нет /dev/input/js*. Включите пульт (режим X-input), '
                         'вставьте приёмник в USB Pi и проверьте: ls /dev/input/')
    print(f'Пульт: {dev} — {device_name(dev)}. Ctrl+C — выход.')
    pad = Gamepad(a.calib, dev).start()
    inv_b = {v: k for k, v in pad.map['buttons'].items()}
    inv_a = {v: k for k, v in pad.map['axes'].items()}
    last = None
    try:
        while True:
            for name in pad.pressed():
                print(f'нажата {name}')
            axes, buttons = pad.raw()
            line = ' '.join(f'{inv_a.get(n, "ось" + str(n))}={v:+.2f}' for n, v in sorted(axes.items())
                            if abs(v) > 0.2 and inv_a.get(n) not in ('LT', 'RT') or
                            inv_a.get(n) in ('LT', 'RT') and v > -0.8)
            held = ' '.join(f'{inv_b.get(n, "кнопка" + str(n))}(№{n})' for n, v in sorted(buttons.items()) if v)
            cur = f'стики: {line or "—"} | держат: {held or "—"}'
            if cur != last:
                print(cur)
                last = cur
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
