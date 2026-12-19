#!/usr/bin/env python3
"""
calibrate_battery_ver_13.py — калибровка замера напряжения АКБ по мультиметру (комплекс 13).

Нужно: прошивка Uno robot_uno_usb_ver_8, делитель на A0 (100 кОм от «+» АКБ к A0, 8,2 кОм от A0 к GND,
GND делителя — общий с Uno), мультиметр.

Что делает: 3 с слушает Uno (кадр 0x5E — среднее значение АЦП A0), показывает, какое напряжение
программа считает сейчас, и спрашивает, что показывает мультиметр на клеммах АКБ. Отношение
«мультиметр / программа» записывается поправкой k в calib/data/battery.json — после этого разброс
опорного напряжения Uno (1,0…1,2 В) и резисторов (±5 %) не важен.

Мерить на стоящем роботе (моторы не крутятся): под нагрузкой напряжение проседает.

    python3 calibrate_battery_ver_13.py              # порт Uno найдётся сам
    python3 calibrate_battery_ver_13.py /dev/ttyACM0
    python3 calibrate_battery_ver_13.py --show       # только смотреть В и % (Ctrl+C — выход)
    python3 calibrate_battery_ver_13.py --sim        # без робота (нужен sim_ver_13.py)
"""
# --- комплекс 13: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common',):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')
_os.makedirs(CALIB_DATA_DIR, exist_ok=True)
# --- конец вставки ---

import argparse
import time

from robot_common_ver_13 import HOME, LOOP_HZ, Link
from battery_ver_13 import Battery


def listen(link, seconds):
    """Слать «стоп» (watchdog Uno) и собирать АЦП АКБ. → список значений."""
    vals, t0 = [], time.monotonic()
    while time.monotonic() - t0 < seconds:
        link.send(0, 0, HOME)
        link.poll()
        if link.bat_adc is not None and time.monotonic() - link.last_bat < 0.2:
            vals.append(link.bat_adc)
        time.sleep(1 / LOOP_HZ)
    return vals


def main():
    ap = argparse.ArgumentParser(description='Калибровка замера АКБ по мультиметру')
    ap.add_argument('port', nargs='?', help='порт Uno (по умолчанию ищется сам)')
    ap.add_argument('--show', action='store_true', help='только показывать напряжение и заряд')
    ap.add_argument('--sim', action='store_true', help='без робота')
    args = ap.parse_args()
    calib = CALIB_DATA_DIR
    if args.sim:
        from sim_ver_13 import open_sim
        _, ser, calib = open_sim()
        link = Link(ser)
    else:
        link = Link.open_real(args.port)
    bat = Battery(calib)
    c = bat.cfg
    print(f'Делитель: r1 {c["r1"]:.0f} Ом, r2 {c["r2"]:.0f} Ом, опорное {c["vref"]} В, k {c["k"]}, банок {c["cells"]:.0f}')
    vals = listen(link, 3.0)
    if not vals:
        if link.bat_frames == 0:
            raise SystemExit('Uno не шлёт кадр АКБ (0x5E): на Uno не прошивка robot_uno_usb_ver_8. '
                             'Залейте firmware_uno/robot_uno_usb_ver_8.')
        raise SystemExit('Кадр АКБ приходит, но значение «нет данных»: проверьте, что USE_VBAT = true в прошивке.')
    adc = sum(vals) / len(vals)
    if adc <= 5:
        raise SystemExit(f'АЦП A0 = {adc:.1f}: делитель не подключён (на A0 ноль). Проверьте провода: '
                         '«+» АКБ → 100 кОм → A0 → 8,2 кОм → GND Uno.')
    if adc >= 1015:
        raise SystemExit(f'АЦП A0 = {adc:.0f} (упор): напряжение на A0 выше 1,1 В — резисторы перепутаны '
                         'или другой номинал. Отключите АКБ и проверьте делитель!')
    if args.show:
        print('Ctrl+C — выход.')
        try:
            while True:
                for v in listen(link, 0.5):
                    bat.update(v)
                print(f'\rАЦП {link.bat_adc or 0:7.1f}   {bat.text()}   ', end='', flush=True)
        except KeyboardInterrupt:
            print()
        return
    v_prog = bat.volts_from_adc(adc)
    print(f'АЦП A0 (среднее за 3 с, {len(vals)} кадров): {adc:.1f} из 1023')
    print(f'Программа считает: {v_prog:.2f} В')
    s = input('Что показывает мультиметр на клеммах АКБ, В (Enter — не менять): ').strip().replace(',', '.')
    if not s:
        print('Поправка не изменена.')
        return
    try:
        v_meter = float(s)
    except ValueError:
        raise SystemExit(f'«{s}» — не число.')
    if not 6.0 <= v_meter <= 17.0:
        raise SystemExit('Для АКБ 3S ожидается 9…12,6 В — проверьте, что вы мерили.')
    ratio = v_meter / v_prog
    if not 0.8 <= ratio <= 1.25:
        print(f'ВНИМАНИЕ: расхождение {100 * (ratio - 1):+.0f} % — больше, чем даёт разброс опорного и резисторов. '
              'Проверьте номиналы делителя (r1, r2 в battery.json) и общий GND.')
        if input('Всё равно записать? (д/н): ').strip().lower() not in ('д', 'y', 'да', 'yes'):
            return
    k_new = c['k'] * ratio
    bat.save_k(k_new)
    print(f'Записано: k = {bat.cfg["k"]} в {bat.path}. Теперь программа покажет {bat.volts_from_adc(adc):.2f} В.')


if __name__ == '__main__':
    main()
