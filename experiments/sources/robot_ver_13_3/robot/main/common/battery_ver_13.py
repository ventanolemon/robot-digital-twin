#!/usr/bin/env python3
"""
battery_ver_13.py — напряжение и уровень заряда АКБ (комплекс 13, прошивка Uno robot_uno_usb_ver_8).

Uno меряет A0 относительно своего опорного 1,1 В и шлёт среднее значение АЦП (кадр 0x5E).
Здесь это переводится в вольты и проценты:

    U_АКБ = АЦП / 1023 · vref · (r1 + r2) / r2 · k

    r1 — резистор от «+» АКБ к A0 (100 кОм), r2 — от A0 к GND (8,2 кОм), vref — опорное Uno (1,1 В,
    у конкретной платы 1,0…1,2 В), k — поправка, которую находит calib/power/calibrate_battery_ver_13.py
    по мультиметру (тогда разброс опорного и резисторов не важен).

Уровень заряда — по разрядной кривой Li-ion (напряжение одной банки → %), АКБ 3S = 3 банки.
Под нагрузкой напряжение проседает, поэтому:
  • вольты сглаживаются ещё раз (≈ 3 с);
  • решения «вернуться» (≤ 20 %) и «отключить» (≤ 5 %) принимаются, только если уровень держится
    ниже порога дольше hold_s (5 с) — разгон или упор колеса решения не вызовут.

calib/data/battery.json (всё необязательно, ниже — значения по умолчанию):
  {"r1": 100000, "r2": 8200, "vref": 1.1, "k": 1.0, "cells": 3,
   "return_pct": 20, "off_pct": 5, "hold_s": 5,
   "curve": [[3.27, 0], [3.61, 5], [3.69, 10], ... [4.20, 100]]}
"""
import json
import os
import time

# Разрядная кривая банки Li-ion 18650 (напряжение покоя, В → %), типовая
DEFAULT_CURVE = [(3.27, 0), (3.61, 5), (3.69, 10), (3.71, 15), (3.73, 20), (3.75, 25), (3.77, 30),
                 (3.79, 35), (3.80, 40), (3.82, 45), (3.84, 50), (3.85, 55), (3.87, 60), (3.91, 65),
                 (3.95, 70), (3.98, 75), (4.02, 80), (4.08, 85), (4.11, 90), (4.15, 95), (4.20, 100)]
DEFAULTS = {'r1': 100000.0, 'r2': 8200.0, 'vref': 1.1, 'k': 1.0, 'cells': 3,
            'return_pct': 20.0, 'off_pct': 5.0, 'hold_s': 5.0}


def soc_from_cell(v, curve=DEFAULT_CURVE):
    """Напряжение банки → % по кривой (линейно между точками)."""
    if v <= curve[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(curve, curve[1:]):
        if v <= v1:
            return p0 + (p1 - p0) * (v - v0) / (v1 - v0)
    return 100.0


class Battery:
    """update(adc, now) каждый цикл; volts, pct (None — нет данных); low_return, low_off."""

    def __init__(self, calib_dir=None):
        self.cfg = dict(DEFAULTS)
        self.curve = list(DEFAULT_CURVE)
        self.path = os.path.join(calib_dir, 'battery.json') if calib_dir else None
        if self.path and os.path.exists(self.path):
            try:
                with open(self.path, encoding='utf-8') as f:
                    d = json.load(f)
                for k in DEFAULTS:
                    if k in d:
                        self.cfg[k] = float(d[k])
                if d.get('curve'):
                    self.curve = sorted((float(a), float(b)) for a, b in d['curve'])
            except (OSError, ValueError, TypeError):
                pass
        self.volts = None
        self.pct = None
        self._below = {'return': None, 'off': None}
        self.low_return = self.low_off = False

    @property
    def ratio(self):
        c = self.cfg
        return c['vref'] * (c['r1'] + c['r2']) / c['r2'] * c['k'] / 1023.0

    def volts_from_adc(self, adc):
        return adc * self.ratio

    def update(self, adc, now=None):
        now = time.monotonic() if now is None else now
        if adc is None or adc <= 5:              # нет кадра / делитель не подключён
            self.volts = self.pct = None
            self.low_return = self.low_off = False
            return
        v = self.volts_from_adc(adc)
        self.volts = v if self.volts is None else self.volts + 0.017 * (v - self.volts)   # ≈ 3 с при 20 Гц
        self.pct = soc_from_cell(self.volts / max(1.0, self.cfg['cells']), self.curve)
        self.low_return = self._hold('return', self.pct <= self.cfg['return_pct'], now)
        self.low_off = self._hold('off', self.pct <= self.cfg['off_pct'], now)

    def _hold(self, key, cond, now):
        if not cond:
            self._below[key] = None
            return False
        if self._below[key] is None:
            self._below[key] = now
        return now - self._below[key] >= self.cfg['hold_s']

    def text(self):
        if self.volts is None:
            return 'АКБ: нет данных'
        return f'АКБ {self.volts:5.2f} В {self.pct:3.0f} %'

    def save_k(self, k):
        """calibrate_battery: записать поправку k (остальное в файле не трогать)."""
        d = {}
        if self.path and os.path.exists(self.path):
            try:
                with open(self.path, encoding='utf-8') as f:
                    d = json.load(f)
            except (OSError, ValueError):
                d = {}
        for key in ('r1', 'r2', 'vref', 'cells'):
            d.setdefault(key, self.cfg[key])
        d['k'] = round(float(k), 4)
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        with open(self.path, 'w', encoding='utf-8') as f:
            json.dump(d, f, ensure_ascii=False, indent=2)
        self.cfg['k'] = d['k']
