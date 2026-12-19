"""Торможение 4WD с заданным и оценённым сцеплением. Пример: python tools/compare_braking.py --jobs 3"""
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
from scipy.optimize import linprog

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_viewer import Sim
from twin.sonars import NO_ECHO_MM, _halt
from twin.stands import SURFACES

SETTLE, ACCEL, LIMIT = .5, 1.35, 7.
SLOPE_LIMIT, SLOPE_HOLD = 14., 2.
STOP_SPEED, HOLD = .005, .2
BLOCK_X = 1.65
OFFSETS = dict(free=None, center=0., left=.095, right=-.095)
CASES = dict(free='Принудительно', center='Центр', left='Левый', right='Правый', slope='Спуск')
MODES = dict(legacy='Исходный', known='Заданный μ', adaptive='Оценка μ')
FLOORS = dict(dry='Сухое', smooth='Гладкое', slick='Скользкое')
STATUS = dict(ok='Остановка', contact='Касание', wall='Стена', missed='В стороне от куба',
              no_lock='Без блокировки', early='Ранняя блокировка', timeout='Лимит времени')


def nose_gap(br, original, half):
    """Signed longitudinal gap to the original cube face, ignoring any cube motion.

    Intersect each physical bumper hull with the original Y/Z footprint. A convex
    combination of its vertices can represent every point in the collision hull.
    """
    m, d = br.m, br.d
    front = []
    for name in ('sonar_mount', 'sonar_c_guard', 'sonar_l_guard', 'sonar_r_guard'):
        g = m.geom(name)
        if g.type[0] == mj.mjtGeom.mjGEOM_BOX:
            vertices = np.array(list(product((-1, 1), repeat=3))) * g.size
        else:
            mesh = g.dataid[0]
            start = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
        points = vertices @ d.geom_xmat[g.id].reshape(3, 3).T + d.geom_xpos[g.id] - original
        yz = points[:, 1:].T
        if np.any(yz.min(axis=1) > half[1:]) or np.any(yz.max(axis=1) < -half[1:]):
            continue
        result = linprog(-points[:, 0], np.vstack((yz, -yz)), np.tile(half[1:], 2),
                         np.ones((1, len(points))), [1.], method='highs')
        if result.success:
            front.append(-result.fun)
        elif result.status != 2:  # Infeasible means the box misses this particular guard.
            raise RuntimeError(result.message)
    return (-half[0] - max(front))*1000 if front else None


def trial(spec):
    mode, surface, case, power = spec
    slope = case == 'slope'
    sim = Sim(stand='terrain' if slope else 'empty', lane='slope', tyres='tread',
              surface=surface, adaptive=mode != 'legacy', estimate_grip=mode == 'adaptive')
    br = sim.br
    m, d, dt, uno = br.m, br.d, br.mj_dt, br.tw.uno
    automatic = case != 'free'
    wheel_dofs = [w['dof'] for w in br.wheels]
    radius = br.geo['shared']['wheel_d'] / 2
    walls = {m.geom(f'perimeter_{i}').id for i in range(4)}
    robot = m.body_rootid[m.geom_bodyid] == m.body('chassis').id
    if slope:
        obstacle = m.geom('perimeter_1').id
        original = d.geom_xpos[obstacle].copy()
    elif automatic:
        # The regular blocks stand also has a partition crossing the drive line.
        br.course.move(0, BLOCK_X, OFFSETS[case])
        obstacle = m.geom('block_0').id
        original = d.geom_xpos[obstacle].copy()
        if not np.allclose(original[:2], [BLOCK_X, OFFSETS[case]]):
            raise RuntimeError('Кубик не установлен в контрольную точку')
    for _ in range(round(SETTLE/dt)):
        sim.step()
    sim._apply(dict(cmd='drive', vl=power, vr=power))
    event, quiet, samples = None, 0, []
    peak_speed = peak_x = shift = 0.
    contact = wall = False
    slow_t = slow_mm = stop_t = None
    confirm = round((SLOPE_HOLD if slope else HOLD)/dt)
    for i in range(round((SLOPE_LIMIT if slope else LIMIT)/dt)):
        # Protection runs in br._sync(), before the MuJoCo integration step.
        # Preserve the velocity and pose entering that step.
        x0, v0 = float(d.qpos[0]), float(d.qvel[0])
        if not automatic and i == round(ACCEL/dt):
            _halt(br.tw)
            sim.manual.update(vl=0, vr=0)
        sim.step()
        if sim.command_error or any(d.warning.number) or not np.isfinite(d.qvel).all():
            raise RuntimeError(f'{spec} t={br.t}: {sim.command_error or d.warning.number}')
        peak_speed = max(peak_speed, float(d.qvel[0]))
        for a, b in d.contact.geom:
            if robot[a]:
                a, b = b, a
            if robot[b]:
                wall |= a in walls
                contact |= automatic and a == obstacle
        if automatic and not slope:
            shift = max(shift, math.dist(original[:2], d.geom_xpos[obstacle, :2]))
        if event is None:
            if not uno.drive_locked:
                if slow_t is None and br.tw.pi.vl < power:
                    slow_t = i*dt
                    slow_mm = (br.course.status().get('braking') or {}).get('distance_mm', min(uno.sonar_mm))
                continue
            guard = br.course.status().get('braking') or {}
            detail = guard.get('trigger') or guard
            # Save what the controller knew at the instant of lock, not a
            # revised estimate from later in the braking manoeuvre.
            lock_mu = detail.get('mu', guard.get('mu') if mode == 'known' else None)
            if mode == 'adaptive' and lock_mu is None:
                raise RuntimeError(f'{spec} Нет оценки сцепления при срабатывании тормоза')
            sensor = detail.get('sensor')
            threshold = detail.get('threshold_mm')
            if not sensor and automatic:
                # Legacy lock has no path estimator. Keep its actual threshold.
                channel = min(range(3), key=lambda j: uno.sonar_mm[j] - br.course.limits[j])
                sensor, threshold = 'CLR'[channel], br.course.limits[channel]
            event = dict(lock_s=i*dt, lock_x_m=x0, lock_speed_m_s=v0,
                         center_mm=uno.sonar_mm[0], left_mm=uno.sonar_mm[1], right_mm=uno.sonar_mm[2],
                         phase=guard.get('phase'), sensor=sensor, threshold_mm=threshold,
                         lock_mu=lock_mu, confidence=detail.get('confidence'),
                         lock_slip_m_s=detail.get('slip_m_s'),
                         approach_mm_s=detail.get('speed_mm_s'), estimate_mm=detail.get('path_mm'),
                         nearest_mm=min(uno.sonar_mm))
            peak_x = x0
        peak_x = max(peak_x, float(d.qpos[0]))
        tyres = br.tyre_state().values()
        samples.append((sum(w['load_n']*w['slip_m_s'] for w in tyres), sum(w['load_n'] for w in tyres)))
        speed = max(math.hypot(*d.qvel[:2]), radius * np.max(np.abs(d.qvel[wheel_dofs])))
        quiet = quiet+1 if speed <= STOP_SPEED else 0
        if quiet >= confirm:
            # Confirmation time is not part of the reported braking interval.
            samples = samples[:len(samples)-confirm+1]
            stop_t = len(samples)*dt
            break

    coast = slip = gap = None
    if event is not None:
        coast = (peak_x - event['lock_x_m'])*1000
        weighted, force = np.sum(samples, axis=0)
        slip = 1000*weighted/force if force else None
    if automatic:
        gap = nose_gap(br, original, m.geom_size[obstacle])
    status = ('wall' if wall else 'contact' if contact else 'no_lock' if not event else
              'early' if not automatic and event['lock_s'] < ACCEL - dt/2 else
              'timeout' if stop_t is None else 'missed' if automatic and gap is None else 'ok')
    final = br.course.status().get('braking') or {}
    row = dict(mode=mode, surface=surface, mu=SURFACES[surface], case=case, power_pct=power,
               status=status, peak_speed_m_s=peak_speed, slowdown_s=slow_t, slowdown_mm=slow_mm,
               lock_s=None, lock_x_m=None, lock_speed_m_s=None, center_mm=None, left_mm=None, right_mm=None,
               lock_mu=None, mu_error=None, confidence=None, lock_slip_m_s=None, path_reserve_mm=None,
               phase=None, sensor=None, threshold_mm=None, approach_mm_s=None, estimate_mm=None, nearest_mm=None,
               last_mm=final.get('last_mm'), delay_ms=final.get('delay_ms'),
               runout_mm=coast, stop_s=stop_t, slip_mm_s=slip, end_x_m=d.qpos[0],
               gap_mm=gap, cube_shift_mm=1000*shift if automatic and not slope else None,
               contact=bool(contact), wall=bool(wall), step_s=dt)
    row.update(event or {})
    if row['lock_mu'] is not None:
        row['mu_error'] = row['lock_mu'] - row['mu']
    if status == 'ok' and row['estimate_mm'] is not None:
        row['path_reserve_mm'] = row['estimate_mm'] - coast
    for key, value in row.items():
        if isinstance(value, np.generic):
            value = value.item()
        row[key] = round(value, 6) if isinstance(value, float) else value
    return row


def fmt(value, places=1):
    return '—' if value is None else f'{value:.{places}f}'.replace('.', ',')


def grip_report(rows):
    estimated = [r for r in rows if r['mode'] == 'adaptive']
    if not estimated:
        return []
    def key(r):
        return r['surface'], r['case'], r['power_pct']

    control = {key(r): r for r in rows if r['mode'] == 'known'}
    lines = ['## Что видел контроллер в момент блокировки', '',
             'В таблице приведены только заезды с оценкой μ. Разность μ равна значению контроллера '
             'минус коэффициент пола в симуляторе. Отрицательная разность означает более осторожную оценку. '
             'Уверенность и скорость скольжения получены от контроллера в момент блокировки. '
             'Запас прогноза равен разности прогноза с задержкой и фактического выбега. '
             'Для заездов с касанием или без подтверждённой остановки запас не рассчитывается. '
             'Последний столбец показывает изменение зазора относительно парного заезда с заданным μ. '
             'Положительное значение означает, что робот остановился дальше от препятствия. '
             'Сравниваются только пары с подтверждённой остановкой без касания. '
             'Изменение зазора отражает совместное влияние всех различий регуляторов. '
             'Выделить вклад одной только оценки μ из этих заездов нельзя.', '',
             '| Покрытие | Опыт | μ в модели | μ в расчёте | Разность μ | Уверенность | Скольжение, м/с | Запас прогноза, мм | Изменение зазора, мм |',
             '|---|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in estimated:
        label = f"Разгон {r['power_pct']}%" if r['case'] == 'free' else CASES[r['case']]
        ref = control.get(key(r))
        gap_change = None
        if ref and r['case'] != 'free' and r['status'] == ref['status'] == 'ok':
            gap_change = r['gap_mm'] - ref['gap_mm']
        lines.append(f"| {FLOORS[r['surface']]} | {label} | {fmt(r['mu'],2)} | {fmt(r['lock_mu'],3)} | "
                     f"{fmt(r['mu_error'],3)} | {fmt(r['confidence'],2)} | {fmt(r['lock_slip_m_s'],3)} | "
                     f"{fmt(r['path_reserve_mm'])} | {fmt(gap_change)} |")
    return lines + ['']


def report(rows):
    floors = ', '.join(f"{FLOORS[key].lower()} μ = {fmt(value, 2)}" for key, value in SURFACES.items()
                       if any(row['surface'] == key for row in rows))
    lines = [f"""# Торможение 4WD в MuJoCo {mj.__version__}

Прямолинейное движение с упругим протектором. Перед разгоном
даётся {fmt(SETTLE)} с для осадки. Все времена приведены в секундах модели.
Покрытия — {floors}. Коэффициент пола в модели фиксирован в течение заезда.

- **Исходный** сохраняет исходный привод и алгоритм управления на сухом полу.
- **Заданный μ** использует электрическое торможение, адаптивные пороги,
  расширенное поле обзора сонаров и заранее известный коэффициент покрытия.
  Продольная и угловая скорости, а также наклон шасси берутся из состояния MuJoCo.
- **Оценка μ** использует тот же тормоз. Скорости, уклон и доступное сцепление
  регулятор оценивает по датчикам. Для выбора дистанции торможения он
  использует консервативную оценку μ. Она может отличаться
  от фактического коэффициента, особенно при слабом скольжении.

Выбег — максимальное перемещение центра шасси вперёд от точки блокировки.
Остановка подтверждается, когда скорость шасси и окружные скорости четырёх
колёс не превышают {STOP_SPEED*1000:g} мм/с на протяжении {fmt(HOLD)} с. Эти {fmt(HOLD)} с
не включены во время торможения. Скольжение в испытаниях с принудительной
блокировкой — средний модуль продольной скорости точек контакта по данным
MuJoCo за всё торможение, взвешенный по нормальной реакции.
Прогноз пути включает запас на задержку управления. Фактический выбег измеряется
сразу после команды. Лимит опыта на ровном полу {LIMIT:g} с. Результаты относятся к симуляции.
"""]
    lines.extend(grip_report(rows))
    free = [r for r in rows if r['case'] == 'free']
    auto = [r for r in rows if r['case'] in ('center', 'left', 'right')]
    descent = [r for r in rows if r['case'] == 'slope']
    if free:
        lines.extend([f'## Принудительная блокировка через {fmt(ACCEL, 2)} с разгона', '',
                      'Порог показывает, на какой дистанции сработала бы защита при этой '
                      'скорости без предварительного замедления. В этих опытах кубика нет.', '',
                      '| Метод | Покрытие | Команда, % | Скорость при блокировке, м/с | Порог, мм | Прогноз, мм | Выбег, мм | Время, с | Скольжение, мм/с | Итог |',
                      '|---|---|---:|---:|---:|---:|---:|---:|---:|---|'])
        for r in free:
            lines.append(f"| {MODES[r['mode']]} | {FLOORS[r['surface']]} | {r['power_pct']} | "
                         f"{fmt(r['lock_speed_m_s'],3)} | {fmt(r['threshold_mm'],0)} | {fmt(r['estimate_mm'])} | {fmt(r['runout_mm'])} | {fmt(r['stop_s'],3)} | "
                         f"{fmt(r['slip_mm_s'],2)} | {STATUS[r['status']]} |")
    if auto:
        lines.extend(['', '## Остановка по сонарам при команде 100%', '',
                      'Центр кубика расположен на X = 1,65 м, по оси или со смещением на 95 мм. '
                      'Первый предел тяги указан по эху в момент снижения команды. '
                      'Момент блокировки отсчитывается от начала разгона. '
                      'Эхо указано при блокировке в порядке центр / левый / правый. '
                      'Зазор измерен вдоль X до исходной грани кубика по геометрии бампера '
                      'и датчиков в пределах ширины и высоты кубика. Касание проверяется на каждом шаге.', '',
                      '| Метод | Покрытие | Кубик | Первый предел тяги, мм | Блокировка, с | Скорость, м/с | Эхо, мм | Порог, мм | Выбег, мм | Зазор, мм | Итог |',
                      '|---|---|---|---:|---:|---:|---|---:|---:|---:|---|'])
        for r in auto:
            echoes = ' / '.join('—' if r[k] == NO_ECHO_MM else fmt(r[k], 0)
                                for k in ('center_mm','left_mm','right_mm'))
            lines.append(f"| {MODES[r['mode']]} | {FLOORS[r['surface']]} | {CASES[r['case']]} | "
                         f"{fmt(r['slowdown_mm'],0)} | {fmt(r['lock_s'],3)} | {fmt(r['lock_speed_m_s'],3)} | {echoes} | "
                         f"{fmt(r['threshold_mm'],0)} | {fmt(r['runout_mm'])} | {fmt(r['gap_mm'])} | {STATUS[r['status']]} |")
    if descent:
        lines.extend(['', '## Спуск к стене на дорожке с подъёмом 115 мм', '',
                      'Команда 100% от старта. Перепад 115 мм на 720 мм по горизонтали. '
                      'Измеряем зазор до торцевой стены. Для зачёта скорость должна оставаться '
                      f'ниже {STOP_SPEED*1000:g} мм/с в течение {SLOPE_HOLD:g} с. Лимит {SLOPE_LIMIT:g} с.', '',
                      '| Метод | Покрытие | Скорость, м/с | Эхо центра, мм | Прогноз, мм | Выбег, мм | Зазор, мм | Итог |',
                      '|---|---|---:|---:|---:|---:|---:|---|'])
        for r in descent:
            lines.append(f"| {MODES[r['mode']]} | {FLOORS[r['surface']]} | {fmt(r['lock_speed_m_s'],3)} | "
                         f"{fmt(r['center_mm'],0)} | {fmt(r['estimate_mm'])} | {fmt(r['runout_mm'])} | "
                         f"{fmt(r['gap_mm'])} | {STATUS[r['status']]} |")
    lines.extend(['', '[Таблица CSV](results.csv) · [Условия и измерения JSON](results.json)', ''])
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cases', choices=CASES, nargs='+', default=list(CASES))
    parser.add_argument('--surfaces', choices=SURFACES, nargs='+', default=list(SURFACES))
    parser.add_argument('--modes', choices=MODES, nargs='+', default=list(MODES))
    parser.add_argument('--power', type=int, choices=(30, 60, 100), nargs='+', default=[30,60,100],
                        help='Мощности только для принудительных остановок')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--out', type=Path, default=ROOT / 'out' / 'grip')
    args = parser.parse_args()
    specs = [(mode, surface, case, power)
             for mode, surface in product(args.modes, args.surfaces)
             if mode != 'legacy' or surface == 'dry'
             for case in args.cases for power in (args.power if case == 'free' else [100])]
    if args.jobs < 1 or not specs:
        parser.error('Нужен хотя бы один заезд и один процесс. Прежний привод проверяется на сухом полу.')
    rows = []
    with ProcessPoolExecutor(max_workers=min(args.jobs, len(specs))) as pool:
        for row in pool.map(trial, specs):
            rows.append(row)
            print(*(row[k] for k in ('mode','surface','case','power_pct','status','runout_mm','gap_mm')), flush=True)
    args.out.mkdir(exist_ok=True, parents=True)
    data = dict(mujoco=mj.__version__, tyres='tread', settle_s=SETTLE, accel_s=ACCEL,
                stop_speed_m_s=STOP_SPEED, hold_s=HOLD, timeout_s=LIMIT,
                slope_hold_s=SLOPE_HOLD, slope_timeout_s=SLOPE_LIMIT,
                block_x_m=BLOCK_X, block_y_m=OFFSETS, no_echo_mm=NO_ECHO_MM, results=rows)
    (args.out/'results.json').write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+'\n',
                                        encoding='utf-8')
    with (args.out/'results.csv').open('w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)
    (args.out/'comparison.md').write_text(report(rows), encoding='utf-8')


if __name__ == '__main__':
    main()
