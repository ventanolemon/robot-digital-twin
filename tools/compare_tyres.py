"""Парные заезды по стендам MuJoCo. Запуск из корня проекта: python tools/compare_tyres.py"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import product
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_viewer import Sim
from twin.stands import LANES
from twin.tyres import BELT_FRACTION, DAMPING, RADIAL_INERTANCE, SECTORS, STIFFNESS, TRAVEL

TRACKS = dict(empty='Ровный пол', hill='Горка', slope='Подъём', stairs='Лесенка',
              rough='Неровности', curbs='Поребрики')
TYRES = dict(rigid='Цилиндр', tread='Протектор')
SETTLE, TIMEOUT, FINISH, POWER, WINDOW = 1., 10., 2., 42, .020


def sample(br):
    wheels = br.tyre_state().values()
    load = sum(w['load_n'] for w in wheels)
    # Contact-point velocities include the loaded tyre radius and local ground angle.
    slip = sum(w['load_n'] * w['slip_m_s'] for w in wheels if w['load_n'] > 0)
    return load, slip * 1000, max(w['compression_mm'] for w in wheels), max(w['load_n'] for w in wheels)


def run(lane, tyres):
    s = Sim(stand='empty' if lane == 'empty' else 'terrain',
            lane='hill' if lane == 'empty' else lane, tyres=tyres, adaptive=False)
    b = s.br
    m, d, dt = b.m, b.d, b.mj_dt
    dimensions = dict(wheel_d_mm=b.geo['shared']['wheel_d'] * 1000,
                      wheel_w_mm=b.geo['params']['wheel_w']['v'] * 1000,
                      vehicle_kg=m.body('chassis').subtreemass[0], step_s=dt)
    names = [m.geom(g).name for g in range(m.ngeom)]
    parts = {g for g, name in enumerate(names) if name.startswith(lane+'_')}
    walls = {g for g, name in enumerate(names) if name.startswith('perimeter_')}
    # End of the top platform. Check both rear hubs, independent of tyre type.
    crest, crest_t = None, None
    if lane in ('hill', 'slope', 'stairs'):
        top = m.geom(lane + ('_4' if lane == 'stairs' else '_1'))
        crest = top.pos[0] + top.size[0]
    if lane != 'empty' and not parts:
        raise ValueError(f'Нет рельефа на дорожке {lane}')

    def step():
        s.step()
        if s.command_error or any(d.warning.number) or not np.isfinite(d.qvel).all():
            raise RuntimeError(f'{lane}/{tyres} t={b.t}: {s.command_error or d.warning.number}')

    for _ in range(round(SETTLE/dt)):
        step()
    static = np.mean([w['compression_mm'] for w in b.tyre_state().values()])
    s._apply(dict(cmd='drive', vl=POWER, vr=POWER))
    hits, trace = set(), []
    stride = round(WINDOW/dt)
    vz = [float(d.qvel[2])]
    pitch_max = roll_max = dy_max = deflection_max = load_max = 0.
    total_force = total_slip = az2 = 0.
    status, min_cmd = 'timeout', POWER
    steps = round(TIMEOUT/dt)
    for k in range(1, steps + 1):
        step()
        t = k*dt
        x, y = d.qpos[:2]
        dy = (y - LANES.get(lane, 0.))*1000
        r = d.body('chassis').xmat
        pitch = math.degrees(math.atan2(r[6], math.hypot(r[7], r[8])))
        roll = math.degrees(math.atan2(r[7], r[8]))
        load, slip, compression, peak = sample(b)
        load_max, deflection_max = max(load_max, peak), max(deflection_max, compression)
        pitch_max, roll_max = max(pitch_max, abs(pitch)), max(roll_max, abs(roll))
        dy_max = max(dy_max, abs(dy))
        total_force += load
        total_slip += slip
        min_cmd = min(min_cmd, b.tw.pi.vl, b.tw.pi.vr)
        vz.append(float(d.qvel[2]))
        # Moving mean of world-frame vertical acceleration, excluding the settling transient.
        az = (vz[k] - vz[max(0, k-stride)])/(min(k, stride)*dt)
        if k >= stride:
            az2 += az*az
        if crest is not None and crest_t is None:
            if min(d.body(w).xpos[0] for w in ('wheel_lr', 'wheel_rr')) >= crest:
                crest_t = t
        for c in d.contact:
            a, z = c.geom
            if a in walls or z in walls:
                status = 'wall'
            if c.efc_address >= 0 and d.efc_force[c.efc_address] > 0:
                if a in parts and names[z].startswith('wheel_'):
                    hits.add(a)
                if z in parts and names[a].startswith('wheel_'):
                    hits.add(z)
        if status != 'wall' and x >= FINISH:
            status = 'ok' if hits == parts and (crest is None or crest_t is not None) else 'missed'
        if k % stride == 0 or k == steps or status != 'timeout':
            trace.append(dict(lane=lane, tyres=tyres, t_s=t, x_m=x, vx_m_s=d.qvel[0],
                              compression_mm=compression, slip_mm_s=slip/load if load else None,
                              pitch_deg=pitch, roll_deg=roll, az_m_s2=az, y_error_mm=dy))
        if status != 'timeout':
            break
    if not total_force or k < stride:
        raise RuntimeError(f'Не удалось измерить колёса на {lane}/{tyres}')
    row = dict(lane=lane, tyres=tyres, status=status, x_m=x, time_s=t, crest_s=crest_t,
               max_compression_mm=deflection_max, static_compression_mm=static,
               slip_mm_s=total_slip/total_force, rms_az_m_s2=math.sqrt(az2/(k-stride+1)),
               max_pitch_deg=pitch_max, max_roll_deg=roll_max, max_y_error_mm=dy_max,
               peak_load_n=load_max, hits=len(hits), parts=len(parts), min_command_pct=min_cmd)
    return rounded(row), list(map(rounded, trace)), rounded(dimensions)


def rounded(row):
    return {k: round(float(v), 6) if isinstance(v, (float, np.floating)) else v for k, v in row.items()}


def write_csv(path, rows):
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def calibration():
    return dict(sectors=SECTORS, stiffness_n_m=STIFFNESS, damping_ns_m=DAMPING,
                radial_inertance_kg=RADIAL_INERTANCE, travel_mm=TRAVEL*1000,
                belt_mass_fraction=BELT_FRACTION)


def report(rows, setup):
    status = dict(ok='Финиш', timeout='Лимит времени', wall='Стена', missed='Пропуск элемента')
    compression = ', '.join(f"{TYRES[r['tyres']].lower()} {r['static_compression_mm']:.2f} мм"
                            for r in rows if r['lane'] == rows[0]['lane']).replace('.', ',')
    text = [f"""# Заезды на стендах 4WD

MuJoCo {mj.__version__}, шаг {setup['step_s']*1000:g} мс, шасси v6, масса {setup['vehicle_kg']:g} кг,
колёса Ø{setup['wheel_d_mm']:g} × {setup['wheel_w_mm']:g} мм. Каждая строка — отдельный расчёт с исходной позой руки.
После осадки в течение {SETTLE:g} с подаётся одинаковая команда {POWER}% на оба борта.
Средний прогиб четырёх шин перед стартом на первой дорожке — {compression}.
Штатное замедление по сонарам включено. Лимит заезда {TIMEOUT:g} с.
Зачёт требует достижения центром шасси X = {FINISH:g} м, контакта колёс со всеми
элементами дорожки и отсутствия касаний стен. На подъёме в этой точке задние
колёса ещё на спуске. В столбце «Вершина» указано время выхода обеих задних
ступиц за дальний край верхней площадки. Время дано с момента подачи команды.

| Дорожка | Шины | Итог | X, м | Время, с | Вершина, с | Скольжение, мм/с | Тряска, м/с² | Тангаж, ° | Крен, ° | Прогиб, мм | Увод, мм |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"""]
    for r in rows:
        crest = '—' if r['crest_s'] is None else f"{r['crest_s']:.3f}"
        text.append(f"| {TRACKS[r['lane']]} | {TYRES[r['tyres']]} | {status[r['status']]} | "
                    f"{r['x_m']:.3f} | {r['time_s']:.3f} | {crest} | {r['slip_mm_s']:.2f} | "
                    f"{r['rms_az_m_s2']:.3f} | {r['max_pitch_deg']:.2f} | {r['max_roll_deg']:.2f} | "
                    f"{r['max_compression_mm']:.2f} | {r['max_y_error_mm']:.1f} |".replace('.', ','))
    good = {(r['lane'], r['tyres']): r for r in rows if r['status'] == 'ok'}
    pairs = [lane for lane in TRACKS if all((lane, tyre) in good for tyre in TYRES)]
    if pairs:
        text.append("""
## Изменение с упругой шиной

Для пар с двумя финишами приведена разность «протектор − цилиндр».
Отрицательные числа означают более быстрый заезд, меньшее скольжение или меньшую тряску.

| Дорожка | Время, с | Скольжение, мм/с | Тряска, м/с² |
|---|---:|---:|---:|""")
        for lane in pairs:
            old, new = good[lane, 'rigid'], good[lane, 'tread']
            text.append(f"| {TRACKS[lane]} | {new['time_s']-old['time_s']:+.3f} | "
                        f"{new['slip_mm_s']-old['slip_mm_s']:+.2f} | "
                        f"{new['rms_az_m_s2']-old['rms_az_m_s2']:+.4f} |".replace('.', ','))
    text.append("""
Скольжение — средний модуль продольной скорости точек контакта относительно
поверхности, взвешенный по нормальной реакции. Он включает локальное движение
шашек при деформации шины. Тряска — среднеквадратичное
значение вертикального ускорения шасси после скользящего усреднения за 20 мс.
Увод измеряется от продольной оси стартовой дорожки. Для него, тангажа,
крена и прогиба показаны максимумы по модулю за заезд. В таблице приведены
экстремумы на шаге физики, поэтому отдельные пики могут находиться между
точками 20-миллисекундной записи. Поле `peak_load_n` в данных содержит
мгновенную реакцию решателя на одном шаге. Для оценки прочности эти
неотфильтрованные импульсы применять нельзя.

Сравнение относится к двум моделям в сборе. Оно не разделяет вклад упругости и
рисунка протектора. Параметры шин требуют проверки на реальном роботе.

[Результаты](results.csv) · [Условия и результаты](results.json) · [Ряды через 20 мс и последний шаг](timeseries.csv)
""")
    return '\n'.join(text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--lanes', nargs='+', choices=TRACKS, default=list(TRACKS))
    parser.add_argument('--tyres', nargs='+', choices=TYRES, default=list(TYRES))
    parser.add_argument('--out', type=Path, default=ROOT/'out'/'tyres')
    parser.add_argument('--jobs', type=int, default=1, help='Число параллельных расчётов')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs должен быть положительным')
    runs = list(product(dict.fromkeys(args.lanes), dict.fromkeys(args.tyres)))
    results, series, setup = [], [], None
    with ProcessPoolExecutor(max_workers=min(args.jobs, len(runs))) as pool:
        for row, trace, dimensions in pool.map(run, *zip(*runs)):
            if setup is not None and setup != dimensions:
                raise RuntimeError('Для сравнения нужны одинаковые масса, размер колёс и шаг расчёта')
            setup = dimensions
            results.append(row)
            series.extend(trace)
            print(row['lane'], row['tyres'], row['status'], f"{row['x_m']:.3f} m, {row['time_s']:.3f} s", flush=True)
    args.out.mkdir(exist_ok=True, parents=True)
    write_csv(args.out/'results.csv', results)
    write_csv(args.out/'timeseries.csv', series)
    data = dict(mujoco=mj.__version__, variant='v6', power_pct=POWER, settle_s=SETTLE,
                timeout_s=TIMEOUT, finish_m=FINISH, window_s=WINDOW, tread=calibration(), results=results, **setup)
    (args.out/'results.json').write_text(json.dumps(data, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    (args.out/'comparison.md').write_text(report(results, setup), encoding='utf-8')


if __name__ == '__main__':
    main()
