# -*- coding: utf-8 -*-
"""Демонстрация цифрового двойника: движение, нагрузка на питание, сравнение вариантов v6 и ont.

Запуск:
    python run_demo.py            # номинальный сценарий и стресс-тест (≈10 с)
    python run_demo.py --long     # ещё и 10-минутный прогон на нагрев (≈2 мин)

Результаты: out/*.csv, out/*.png, out/summary.json
"""
import csv
import json
import os
import sys
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from twin.twin import Twin, load_model

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')


def scenario_nominal(tw, t):
    """Движение вперёд, разворот на месте, снова вперёд, работа манипулятора, обрыв связи."""
    pi = tw.pi
    if 0.5 <= t < 3.0:
        pi.vl = pi.vr = 50
    elif 3.0 <= t < 4.5:
        pi.vl, pi.vr = -30, 30
    elif 4.5 <= t < 6.0:
        pi.vl = pi.vr = 60
    else:
        pi.vl = pi.vr = 0
    if 4.5 <= t < 5.2:
        pi.angles = [115, 30, 150, 90]
    elif 5.2 <= t < 6.0:
        pi.angles = [115, 150, 30, 20]
    elif 6.0 <= t < 7.0:
        pi.angles = [115, 90, 90, 0]
    else:
        pi.angles = [115, 90, 90, 90]
    tw.servos[3].load_frac = 0.3 if 6.0 <= t < 7.0 else 0.0
    pi.mute = 7.0 <= t < 8.0
    tw.pi_current = 0.8 if t < 6.5 else 1.3


def scenario_stress(tw, t):
    """Худший случай из схемы v6: все четыре сервопривода в упоре одновременно."""
    tw.pi.vl = tw.pi.vr = 40 if 0.2 <= t < 2.0 else 0
    for s in tw.servos:
        s.load_frac = 1.0 if 1.0 <= t < 1.5 else 0.0
    tw.pi_current = 0.8


def scenario_long(tw, t):
    """Непрерывное движение 10 минут: проверка тепловых требований (phy029, phy106, phy178)."""
    tw.pi.vl = tw.pi.vr = 50
    tw.pi.angles = [115, 90, 90, 90]      # поворот в положении «стоп» (115), остальные суставы неподвижны
    tw.pi_current = 0.8


def write_csv(path, rec):
    keys = list(rec)
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(keys)
        for row in zip(*(rec[k] for k in keys)):
            w.writerow(['%.6g' % v for v in row])


def plot_nominal(path, rec, title):
    t = rec['t']
    fig, ax = plt.subplots(6, 1, figsize=(11, 14), sharex=True)
    ax[0].plot(t, rec['v_bus'], label='шина АКБ')
    for name in rec:
        if name.startswith('v_5V1'):
            ax[0].plot(t, rec[name], label=name)
    ax[0].plot(t, rec['v_pi'], label='5 В на Pi')
    ax[0].set_ylabel('В'); ax[0].legend(loc='lower left', fontsize=8); ax[0].grid(alpha=0.3)
    ax[1].plot(t, rec['i_bat'], label='ток АКБ')
    for k in range(4):
        if 'i_buck%d' % k in rec:
            ax[1].plot(t, rec['i_buck%d' % k], label='LM2596 #%d' % (k + 1))
    ax[1].set_ylabel('А'); ax[1].legend(loc='upper right', fontsize=8); ax[1].grid(alpha=0.3)
    ax[2].plot(t, [v * 100 / 0.968 for v in rec['v_l']], label='левый борт, %')
    ax[2].plot(t, [v * 100 / 0.968 for v in rec['v_r']], label='правый борт, %')
    ax[2].plot(t, rec['sp_l'], 'k--', lw=0.8, label='уставка')
    ax[2].set_ylabel('% от v_max'); ax[2].legend(loc='upper right', fontsize=8); ax[2].grid(alpha=0.3)
    ax[3].plot(t, rec['i_m1'], label='ток канала M1')
    ax[3].plot(t, rec['i_m2'], label='ток канала M2')
    ax[3].axhline(2.0, color='r', ls=':', lw=0.8, label='предел L298P 2 А')
    ax[3].set_ylabel('А'); ax[3].legend(loc='upper right', fontsize=8); ax[3].grid(alpha=0.3)
    for k in range(4):
        ax[4].plot(t, rec['servo%d' % k], label=['поворот', 'нижний', 'средний', 'захват'][k])
    ax[4].set_ylabel('градусы'); ax[4].legend(loc='upper right', fontsize=8); ax[4].grid(alpha=0.3)
    ax[5].plot(t, rec['t_drv'], label='L298P')
    for k in range(4):
        if 't_buck%d' % k in rec:
            ax[5].plot(t, rec['t_buck%d' % k], label='LM2596 #%d' % (k + 1))
    ax[5].plot(t, rec['t_mlf'], label='мотор')
    ax[5].set_ylabel('°C'); ax[5].set_xlabel('время, с'); ax[5].legend(loc='upper right', fontsize=8); ax[5].grid(alpha=0.3)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_stress(path, runs):
    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for name, rec in runs.items():
        t = rec['t']
        line = [k for k in rec if k.startswith('v_5V1')][0]
        ax[0].plot(t, rec[line], label='%s: %s' % (name, line))
        ax[0].plot(t, rec['v_pi'], ls='--', label='%s: 5 В на Pi' % name)
        ax[1].plot(t, rec['i_buck0'], label='%s: ток LM2596 #1' % name)
    for name, rec in runs.items():
        off = [t for t, on in zip(rec['t'], rec['pi_on']) if not on]
        if off:
            ax[0].axvspan(min(off), max(off), color='tab:blue' if name == 'v6' else 'tab:green', alpha=0.15,
                           label='%s: Pi отключён по провалу питания' % name)
    ax[0].axhline(4.63, color='r', ls=':', lw=0.8, label='4,63 В — предупреждение Pi')
    ax[0].set_ylabel('В'); ax[0].legend(fontsize=8); ax[0].grid(alpha=0.3)
    ax[1].axhline(3.0, color='r', ls=':', lw=0.8, label='предел LM2596 3 А')
    ax[1].set_ylabel('А'); ax[1].set_xlabel('время, с'); ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)
    fig.suptitle('Стресс-тест: четыре сервопривода в упоре одновременно (t = 1,0…1,5 с)')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    os.makedirs(OUT, exist_ok=True)
    model = load_model()
    result = {'nominal': {}, 'stress': {}, 'long': {}}
    path = os.path.join(OUT, 'summary.json')
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            old = json.load(f)
        result['long'] = old.get('long', {})
    stress_rec = {}
    for variant in ('v6', 'ont'):
        t0 = time.time()
        tw = Twin(model, variant)
        s = tw.run(9.0, scenario_nominal)
        s['wall_s'] = round(time.time() - t0, 1)
        result['nominal'][variant] = s
        write_csv(os.path.join(OUT, 'nominal_%s.csv' % variant), tw.rec)
        plot_nominal(os.path.join(OUT, 'nominal_%s.png' % variant), tw.rec, 'Номинальный сценарий, вариант %s' % variant)
        tw = Twin(model, variant)
        result['stress'][variant] = tw.run(2.5, scenario_stress)
        stress_rec[variant] = tw.rec
        print(variant, 'номинальный и стресс-тест готовы, %.1f с' % (time.time() - t0))
    plot_stress(os.path.join(OUT, 'stress.png'), stress_rec)
    if '--long' in sys.argv:
        for variant in ('v6', 'ont'):
            t0 = time.time()
            tw = Twin(model, variant, dt=0.001)
            result['long'][variant] = tw.run(600.0, scenario_long, rec_every=1000)
            result['long'][variant]['wall_s'] = round(time.time() - t0, 1)
            write_csv(os.path.join(OUT, 'long_%s.csv' % variant), tw.rec)
            print(variant, '10-минутный прогон готов, %.1f с' % (time.time() - t0))
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    for kind in result:
        for variant, s in result[kind].items():
            if s:
                print(kind, variant, json.dumps(s, ensure_ascii=False))


if __name__ == '__main__':
    main()
