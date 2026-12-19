#!/usr/bin/env python3
"""
calibrate_motion_ver_13.py — калибровка движения для навигации.

v10 (2026-11-13): с прошивкой robot_uno_usb_ver_5 (энкодеры) дополнительно пишет
  m_per_tick — метров пути на импульс энкодера (по сонару до стены: путь / импульсы),
  wheel_d_m  — диаметр колеса, вычисленный из m_per_tick и ticks_per_rev,
  track_m    — эффективная колея для поворота (разность путей бортов / угол по гироскопу).
Нужен MPU-6050 (шаги 1–3 и колея); без него — только скорость и m_per_tick.

Меряет и пишет в calib/motion.json:
  gyro_bias_dps  — дрейф MPU-6050 на стоянке, °/с;
  gyro_sign      — знак: навигации нужно «+ = поворот вправо (по часовой сверху)»;
  turn_dead_pct  — с какой команды робот начинает крутиться на месте, %;
  k_m_s_per_pct, dead_pct — скорость прямо: v = k · (|%| − dead), м/с (по HC-SR04 до стены).

Как запускать (на Raspberry Pi, Uno с прошивкой robot_uno_usb_версия_2.ino по USB):
    python3 calibrate_motion_ver_13.py            # порт Uno найдётся сам
    python3 calibrate_motion_ver_13.py --port /dev/ttyACM0
Нужно: ровный пол, перед роботом стена (или коробка) в 1.2–1.8 м, сзади ~1 м свободно.
Рука встаёт в исходную позу HOME. Ctrl+C — стоп в любой момент.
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
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'common')]

from robot_common_ver_13 import GYRO_LSB_PER_DPS, HOME, LOOP_HZ, TICKS_PER_REV, Link  # noqa: E402


def hold(link, vl, vr, seconds, until=None):
    """Слать команду LOOP_HZ раз в секунду (watchdog Uno 300 мс). → список (t, dist_cm, gz_dps)."""
    out, t0 = [], time.monotonic()
    while time.monotonic() - t0 < seconds:
        link.send(vl, vr, HOME)
        link.poll()
        s = (time.monotonic() - t0, link.dist, link.gz / GYRO_LSB_PER_DPS)
        out.append(s)
        if until and until(s):
            break
        time.sleep(1.0 / LOOP_HZ)
    return out


def mean(v):
    return sum(v) / len(v) if v else 0.0


def sonar_now(link, seconds=0.6):
    d = [s[1] for s in hold(link, 0, 0, seconds) if 0 < s[1] < 999]
    d.sort()
    return d[len(d) // 2] if d else None


def ask(q):
    try:
        return input(q + ' [Д/н] ').strip().lower() in ('', 'д', 'да', 'y', 'yes')
    except EOFError:
        return True


def main():
    ap = argparse.ArgumentParser(description='Калибровка движения (навигация v7)')
    ap.add_argument('--port', default=None)
    ap.add_argument('--out', default=os.path.join(CALIB_DATA_DIR, 'motion.json'))
    ap.add_argument('--speeds', default='35,50,65', help='команды для замера скорости, %%')
    a = ap.parse_args()
    link = Link.open_real(a.port)
    res = {}
    try:
        # 1. Дрейф гироскопа
        print('1/4. Стою 3 с — меряю дрейф гироскопа. Не трогайте робота.')
        g = [s[2] for s in hold(link, 0, 0, 3.0)]
        bias = mean(g)
        noise = math.sqrt(mean([(x - bias) ** 2 for x in g]))
        res['gyro_bias_dps'] = round(bias, 3)
        print(f'    дрейф {bias:+.2f} °/с, шум {noise:.2f} °/с')
        if link.last_tlm == 0:
            raise SystemExit('Нет телеметрии от Uno — проверьте прошивку и кабель.')
        if link.enc_ok and not link.imu_ok:
            print('    MPU-6050 не отвечает — шаги с гироскопом пропускаю (будут значения по умолчанию).')

        # 2. Знак гироскопа
        print('2/4. Поворачиваю на месте ВПРАВО (по часовой, если смотреть сверху) 1.5 с.')
        e0 = (link.enc_l, link.enc_r)
        tr = hold(link, 45, -45, 1.5)
        hold(link, 0, 0, 0.8)
        e_turn = (link.enc_l - e0[0], link.enc_r - e0[1])
        integ = sum((s[2] - bias) for s in tr) / LOOP_HZ
        right = ask(f'    Гироскоп насчитал {integ:+.0f}°. Робот повернул ВПРАВО (по часовой)?')
        if not right:
            print('    ВНИМАНИЕ: команда «вправо» крутит влево — перепутаны борта (провода моторов или '
                  'DIR_L/DIR_R). Навигация будет поворачивать не туда — сначала исправьте это.')
        sign = (1.0 if integ > 0 else -1.0) * (1 if right else -1)
        res['gyro_sign'] = sign
        print(f'    gyro_sign = {sign:+.0f}')

        # 3. Мёртвая зона поворота
        print('3/4. Ищу, с какой команды робот начинает крутиться на месте.')
        turn_dead = None
        for pct in range(10, 72, 3):
            r = hold(link, pct, -pct, 0.6)
            rate = mean([sign * (s[2] - bias) for s in r[-6:]])
            if rate > 8:
                turn_dead = pct
                break
        hold(link, 0, 0, 0.8)
        res['turn_dead_pct'] = turn_dead
        print(f'    крутится с {turn_dead} %' if turn_dead else '    не закрутился до 70 % — проверьте питание моторов')

        # 4. Скорость прямо — по дальномеру до стены
        print('4/4. Скорость прямо. Поставьте робота НОСОМ К СТЕНЕ в 1.2–1.8 м, сзади ~1 м свободно.')
        ask('    Готово?')
        pts, mpt_pts = [], []
        for pct in [int(x) for x in a.speeds.split(',')]:
            d0 = sonar_now(link)
            ea = (link.enc_l, link.enc_r)
            if d0 is None or d0 < 80:
                print(f'    до стены {d0} см — мало (нужно ≥ 80). Отодвиньте робота и запустите снова.')
                break
            T = 1.5
            run = hold(link, pct, pct, T, until=lambda s: 0 < s[1] < 45)
            hold(link, 0, 0, 0.8)
            d1 = sonar_now(link)
            if link.enc_ok and d1:
                ticks = ((link.enc_l - ea[0]) + (link.enc_r - ea[1])) / 2
                if ticks > 200:
                    mpt_pts.append((d0 - d1) / 100 / ticks)
            t_run = run[-1][0] if run else T
            v = (d0 - d1) / 100 / max(0.2, t_run) if d1 else 0.0
            pts.append((pct, v))
            print(f'    {pct:3d} %: {d0} → {d1} см за {t_run:.2f} с → {v:.3f} м/с')
            hold(link, -pct, -pct, t_run)                    # вернуться назад
            hold(link, 0, 0, 0.8)
        if len(pts) >= 2:
            mx, my = mean([p for p, _ in pts]), mean([v for _, v in pts])
            sxx = sum((p - mx) ** 2 for p, _ in pts)
            k = sum((p - mx) * (v - my) for p, v in pts) / sxx if sxx else 0
            dead = mx - my / k if k > 0 else 18.0
            dead = max(5.0, min(40.0, dead))
            res['k_m_s_per_pct'] = round(k, 5)
            res['dead_pct'] = round(dead, 1)
            res['speed_points'] = pts
            print(f'    v = {k:.4f} · (|%| − {dead:.1f}) м/с; при 50 % — {k * (50 - dead):.2f} м/с '
                  f'(камера на ходу смазывает кадры выше ~0.2 м/с: при большем уменьшите cruise в calib/nav.json)')
        else:
            print('    скорость не измерена — останутся значения по умолчанию (0.006 м/с на %, 18 %)')
        # v10: энкодеры
        if mpt_pts:
            mpt = sorted(mpt_pts)[len(mpt_pts) // 2]
            old_tpr = TICKS_PER_REV
            if os.path.exists(a.out):
                with open(a.out, encoding='utf-8') as f:
                    old_tpr = float(json.load(f).get('ticks_per_rev', TICKS_PER_REV))
            res['m_per_tick'] = round(mpt, 7)
            res['wheel_d_m'] = round(mpt * old_tpr / math.pi, 4)
            print(f'    энкодеры: {mpt * 1000:.3f} мм на импульс → колесо Ø {res["wheel_d_m"] * 1000:.0f} мм '
                  f'(при {old_tpr:.0f} имп/об)')
            if link.imu_ok and abs(integ) > 20:
                dth = math.radians(abs(integ))
                track = abs(e_turn[0] - e_turn[1]) * mpt / dth
                if 0.1 < track < 0.8:
                    res['track_m'] = round(track, 3)
                    print(f'    эффективная колея для поворота: {track * 100:.1f} см')
    except KeyboardInterrupt:
        print('\nПрервано.')
    finally:
        hold(link, 0, 0, 0.3)
    if res:
        os.makedirs(os.path.dirname(a.out) or '.', exist_ok=True)
        old = {}
        if os.path.exists(a.out):
            with open(a.out, encoding='utf-8') as f:
                old = json.load(f)
        old.update(res)
        old['date'] = time.strftime('%Y-%m-%d %H:%M')
        with open(a.out, 'w', encoding='utf-8') as f:
            json.dump(old, f, ensure_ascii=False, indent=2)
        print(f'Записано в {a.out}')


if __name__ == '__main__':
    main()
