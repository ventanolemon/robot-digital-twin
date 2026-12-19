"""Сбор и перевозка гофрированных колец в бортовом контейнере среди жёлтых препятствий."""
import argparse
import json
import math
from pathlib import Path
import sys

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from run_viewer import Sim, TYRES
from twin.stands import CUBES

SAMPLE, LIFT_START, MIN_RISE, HOLD = .05, .010, .040, .55
RESUME = 'Продолжение поиска'
PARTS = dict(wheel='Колёса', bumper='Бампер и сонары', chassis='Шасси', arm='Манипулятор')


def contact_monitor(br):
    """Loaded obstacles, gripper contacts and upward forces on each payload."""
    m, d = br.m, br.d
    obstacles, parts, pairs = {}, {}, {}
    pads = {m.geom('jaw_'+side+'_geom').id for side in 'lr'}
    bottom = m.geom('reservoir_bottom').id
    roots = m.body_rootid[m.geom_bodyid]
    owners = {g: i for i, root in enumerate(br.targets) for g in np.flatnonzero(roots == root)}
    for g in range(m.ngeom):
        name, body = m.geom(g).name, m.geom_bodyid[g]
        if name.startswith(('perimeter_', 'partition_', 'block_')):
            obstacles[g] = name
        elif m.body_rootid[body] == m.body('chassis').id:
            if name.startswith('sonar_'):
                parts[g] = 'bumper'
            elif name.startswith('wheel_'):
                parts[g] = 'wheel'
            elif m.body(body).name.startswith(('arm_base', 'link', 'jaw_', 'gripper')):
                parts[g] = 'arm'
            else:
                parts[g] = 'chassis'
    force = np.empty(6)

    def observe():
        grip = [set() for _ in br.targets]
        external = set()
        supports = [{} for _ in br.targets]
        up = d.body('chassis').xmat[2::3]
        for i, (a, b) in enumerate(d.contact.geom):
            if a in owners or b in owners:
                if owners.get(a) == owners.get(b):
                    continue
                mujoco.mj_contactForce(m, d, i, force)
                if force[0] <= 0:
                    continue
                # Force on geom2 in the instantaneous chassis vertical,
                # including friction. Geom1 receives its opposite.
                normal = d.contact[i].frame.reshape(3, 3)
                fz = float(force[:3] @ normal @ up)
                for g, other, vertical in ((a,b,-fz), (b,a,fz)):
                    if g not in owners:
                        continue
                    j = owners[g]
                    if other in pads:
                        grip[j].add(other)
                        continue
                    external.add(j)
                    lower = owners.get(other)
                    if vertical > 0 and (other == bottom or lower in getattr(br, 'cargo', ())):
                        key = 'bottom' if other == bottom else f'ring_{lower+1}'
                        supports[j][key] = supports[j].get(key, 0.) + vertical
                continue
            if b in obstacles:
                a, b = b, a
            if a not in obstacles or b not in parts:
                continue
            mujoco.mj_contactForce(m, d, i, force)
            if force[0] <= 0:
                continue
            name, part = obstacles[a], parts[b]
            key = (name, part)
            if key not in pairs:
                pairs[key] = dict(obstacle=name, part=part, first_s=round(br.t, 4),
                                  cube=br.course.block_ids.get(a), peak_n=0.)
            row = pairs[key]
            row['last_s'] = round(br.t, 4)
            row['peak_n'] = max(row['peak_n'], round(float(force[0]), 4))
        return grip, external, supports

    return observe, pairs


def navigation(sim):
    nav = sim.explorer.status()
    # Keep copies. The live navigator can mutate its memory and queue in place.
    return dict(t=round(sim.br.t, 4), phase=nav['phase'], mission=nav['mission'],
                active=nav['active'], pose=[round(x, 5) for x in nav['pose']],
                coverage_m2=float(nav['coverage']), travel_m=round(sim.br.course.travel, 4),
                memory=[dict(row) for row in nav['memory']], queue=list(nav['queue']),
                collected=list(nav['collected']), cargo=sorted(int(i)+1 for i in getattr(sim.br, 'cargo', ())))


def signature(event):
    return (event['active'], event['mission'], event['phase'], event['queue'], event['collected'], event['cargo'],
            [(r['id'], r['state']) for r in event['memory']])


def trace(sim, seconds):
    """Only gather and step affect the simulator. Ground truth stays in the scorer."""
    from twin.cargo import capsule_bounds, contained, in_bin
    from twin.corrugation import PATH

    br = sim.br
    barriers = br.d.mocap_pos.copy()
    if (barriers[:,2] > 0).sum() != len(CUBES) or br.object_kinds != ['flex', 'flex']:
        raise RuntimeError('Ожидались два гофрированных кольца и штатные жёлтые препятствия.')
    sections = np.array([[br.m.geom(f'target_{i}_geom_{j}').id for j in range(len(PATH))]
                         for i in range(br.n_targets)])
    body = br.d.body('chassis')
    held_time = np.zeros(br.n_targets)
    unchanged = True
    targets = []
    for i in range(br.n_targets):
        initial = br.d.xpos[br.targets[i]].tolist()
        targets.append(dict(target=i+1, kind=br.object_kinds[i], held_s=0., initial_m=initial,
                            peak_m=initial[2], memory_id=None, lifted_s=None, grip_verified_s=None,
                            received_s=None, loaded_s=None, support_n={}, outside_s=None))
    contacts, pairs = contact_monitor(br)
    sim._apply(dict(cmd='gather'))
    events = [navigation(sim)]
    error = None
    period = round(SAMPLE/br.mj_dt)
    limit = math.ceil(seconds/br.mj_dt)
    for step in range(1, limit+1):
        sim.step()
        grip, external, supports = contacts()
        t = round(br.t, 4)
        changed = False
        unchanged &= np.array_equal(barriers, br.d.mocap_pos)
        centers = br.d.geom_xpos[sections].mean(axis=1)
        local = (centers - body.xpos) @ body.xmat.reshape(3,3)
        for i, row in enumerate(targets):
            z = float(centers[i,2])
            if br.object_kinds[i] != row['kind'] or z < 0:
                error = f"Кольцо №{i+1} исчезло из физической сцены."
            if len(grip[i]) == 2 and i not in external and z >= row['initial_m'][2] + MIN_RISE:
                held_time[i] += br.mj_dt
                row['held_s'] = max(row['held_s'],round(held_time[i],4))
                if row['held_s'] >= HOLD and row['grip_verified_s'] is None:
                    row['grip_verified_s'] = t
                    changed = True
            else:
                held_time[i] = 0.
            row['peak_m'] = max(z, row['peak_m'])
            if z >= row['initial_m'][2] + LIFT_START and row['lifted_s'] is None:
                row['lifted_s'] = t
                changed = True
            if (z <= row['initial_m'][2] and row['lifted_s'] is not None and
                    row['loaded_s'] is None):
                # A cancelled lift returns to the floor. Never carry evidence over to a retry.
                row.update(lifted_s=None, memory_id=None, peak_m=z, hits=None, held_s=0.,
                           grip_verified_s=None, received_s=None, support_n={})
                changed = True
            # Observe seating independently of the controller's acknowledgement.
            if row['received_s'] is None and supports[i] and not grip[i] and in_bin(br, i, first_rest=True):
                row['received_s'] = t
                row['support_n'] = {k: round(f, 6) for k, f in supports[i].items()}
                row['received_local_m'] = local[i].round(6).tolist()
                changed = True
            if i in getattr(br, 'cargo', ()) and row['loaded_s'] is None:
                row['loaded_s'] = t
                row['loaded_path_m'] = round(br.course.travel, 4)
                changed = True
            if row['loaded_s'] is not None:
                # Relative geometry is valid even as the rover moves. A world
                # speed test here would reject properly carried rings.
                inside = contained(br, i)
                xyz, extent, _, high = capsule_bounds(br, sections[i])
                protrusion = round(float(np.max(xyz[:,2]+extent[:,2])-high[2])*1000, 3)
                row['max_above_rim_mm'] = max(0., row.get('max_above_rim_mm', 0.), protrusion)
                row['inside'] = inside
                if not inside and row['outside_s'] is None:
                    row['outside_s'] = t
                    changed = True
                if i not in getattr(br, 'cargo', ()):
                    error = f"Кольцо №{i+1} потеряно из списка груза."
                height = round(float(local[i,2]), 6)
                row['min_z_m'] = min(row.get('min_z_m', height), height)
                row['max_z_m'] = max(row.get('max_z_m', height), height)
        if sim.command_error or br.d.warning.number.any():
            error = sim.command_error or f'Предупреждение MuJoCo {br.d.warning.number.tolist()}'
        done = bool(error or step == limit or not sim.explorer.active)
        if changed or done or step % period == 0 or events[-1]['phase'] != sim.explorer.phase:
            nav = navigation(sim)
            if changed or done or signature(nav) != signature(events[-1]):
                events.append(nav)
                if nav['phase'] != events[-2]['phase'] or nav['collected'] != events[-2]['collected']:
                    print(t, nav['phase'], nav['queue'], 'собрано', nav['collected'],
                          'в памяти', len(nav['memory']), 'поза', nav['pose'],
                          'контакты', list(pairs), flush=True)
            if changed:
                held = [r for r in nav['memory'] if r['state'] == 'pickup']
                for row in targets:
                    if row['lifted_s'] == t and len(held) == 1:
                        item = held[0]
                        row['memory_id'] = item['id']
                        row['memory_xy_m'] = [item['x'], item['y']]
                        row['hits'] = item['hits']
            if done:
                break
    for i, row in enumerate(targets):
        row['inside'] = contained(br, i)
        row['fully_inside'] = row['inside']
        row['final_local_m'] = local[i].round(6).tolist()
        row['final_support_n'] = {k: round(f, 6) for k, f in supports[i].items()}
    return dict(stand='blocks', tyres=br.tyres, surface=br.surface, mujoco=mujoco.__version__,
                limit_s=seconds, step_s=br.mj_dt, sample_s=SAMPLE, lift_start_m=LIFT_START,
                minimum_lift_m=MIN_RISE, minimum_hold_s=HOLD,
                obstacles_unchanged=unchanged, obstacle_count=len(CUBES),
                error=error, events=events, targets=targets, contacts=list(pairs.values()))


def evaluate(result):
    events, targets = result['events'], result['targets']
    final = events[-1]
    loaded = sorted((r for r in targets if r['loaded_s'] is not None), key=lambda r: r['loaded_s'])
    ids = [r['memory_id'] for r in loaded]
    collected = final['collected']
    order_ok = (bool(ids) and None not in ids and len(ids) == len(set(ids)) and ids == collected and
                all(e['collected'] == collected[:len(e['collected'])] for e in events))
    def consistent(e):
        queue, memory = e['queue'], e['memory']
        known = {m['id'] for m in memory}
        chosen = [m['id'] for m in memory if m['state'] in ('selected', 'pickup')]
        return (len(known) == len(memory) and len(set(queue)) == len(queue)
                and set(queue) <= known - set(e['collected'])
                and (not chosen or chosen == queue[:1])
                and {m['id'] for m in memory if m['state'] == 'collected'} == set(e['collected']))

    memory_ok = all(consistent(e) for e in events)
    confirmed, resumed = [], []
    locations_ok = bool(ids)
    for row in targets:
        uid = row['memory_id']
        if uid is None or 'memory_xy_m' not in row:
            continue
        first = next(m for e in events for m in e['memory'] if m['id'] == uid)
        row['first_seen_s'] = first['last_seen']
        row['first_xy_m'] = [first['x'], first['y']]
        for key in ('first', 'memory'):
            point = row[key+'_xy_m']
            row[key+'_error_mm'] = round(1000*math.dist(point, row['initial_m'][:2]), 1)
            nearest = min(targets, key=lambda c: math.dist(point, c['initial_m'][:2]))
            locations_ok &= nearest['target'] == row['target'] and first['kind'] == row['kind']
    for k, row in enumerate(loaded):
        uid = row['memory_id']
        ack = next((e for e in events if len(e['collected']) > k), None)
        if not ack:
            continue
        if uid != ack['collected'][k] or row['loaded_s'] > ack['t']:
            order_ok = False
            continue
        row['confirmed_s'] = ack['t']
        if (row['lifted_s'] is not None and row['grip_verified_s'] is not None and
                row['received_s'] is not None and row['support_n'] and
                row['lifted_s'] < row['grip_verified_s'] < row['received_s'] <= row['loaded_s']):
            confirmed.append(row['target'])
        # A phase label alone does not prove the search moved on.
        follow = [e for e in events if e['t'] >= ack['t'] and e['active'] and e['mission']
                  and len(e['collected']) == k+1]
        restart = next((e for e in follow if e['phase'] == RESUME), None)
        if restart:
            row['restart_s'] = restart['t']
            for e in follow:
                if e['t'] > restart['t'] and e['phase'] != RESUME and (
                    e['phase'].startswith(('Осмотр', 'К границе карты', 'Выезд для осмотра')) or
                    any(m['id'] != uid and m['state'] in ('selected', 'pickup') for m in e['memory'])
                ):
                    row['resumed_s'] = e['t']
                    row['resumed_phase'] = e['phase']
                    resumed.append(row['target'])
                    break
    # Every yellow cube is an obstacle, including during pickup.
    wall = [p for p in result['contacts'] if p['cube'] is None]
    hits = [p for p in result['contacts'] if p['cube'] is not None]
    inside = [r['target'] for r in targets if r['inside']]
    for row in loaded:
        row['after_s'] = round(final['t'] - row['loaded_s'], 4)
        row['after_m'] = round(final['travel_m'] - row['loaded_path_m'], 4)
    between = None
    if len(loaded) >= 2 and loaded[1]['lifted_s'] is not None:
        next_lift = next(e for e in events if e['t'] == loaded[1]['lifted_s'])
        between = round(next_lift['travel_m'] - loaded[0]['loaded_path_m'], 4)
    checks = dict(two_distinct=len(set(confirmed)) >= 2 and len(set(collected)) >= 2,
                  resumed=bool(confirmed) and resumed == confirmed, order=order_ok,
                  memory=memory_ok, locations=locations_ok,
                  obstacles=result['obstacles_unchanged'],
                  held=bool(loaded) and all(r['held_s'] >= HOLD for r in loaded),
                  seated=bool(loaded) and all(r['received_s'] is not None and r['support_n']
                                              and r['received_s'] <= r['loaded_s'] for r in loaded),
                  retained=bool(loaded) and inside == final['cargo'] and
                           all(r['fully_inside'] and r['outside_s'] is None and
                               r['max_above_rim_mm'] == 0. for r in loaded),
                  driving=between is not None and between > .05,
                  no_wall=not wall, no_cube_collision=not hits, no_error=not result['error'])
    checks['complete'] = len(confirmed) == len(targets) == len(final['memory']) == len(inside)
    cleared = next((e for e in events if len(e['collected']) == len(targets)), None)
    checks['exploration'] = bool(cleared and final['travel_m'] > cleared['travel_m']+.05
                                 and final['coverage_m2'] > cleared['coverage_m2'])
    result.update(confirmed=confirmed, resumed_after=resumed, loaded=[r['target'] for r in loaded],
                  final_inside=inside, final_count=len(inside), between_m=between,
                  checks=checks, passed=all(checks.values()))


def numbers(values):
    return ', '.join(map(str, values)) or 'нет'


def timeline(r):
    """Render only measured transitions. The x axis is simulation time."""
    events = r['events']
    last = events[-1]
    seconds = last['t']
    tracks = last['memory']
    height = 152 + 38*len(tracks)
    def x(t):
        return round(106 + 750*t/seconds, 1)

    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="1020" height="{height}" '
           f'viewBox="0 0 1020 {height}" font-family="Segoe UI,Arial,sans-serif" fill="#16394d">',
           '<title>От обнаружения до перевозки по номерам в памяти робота</title>',
           '<rect width="100%" height="100%" fill="#f7fafb"/>',
           '<text x="24" y="32" font-size="21" font-weight="bold">Поиск, перенос и перевозка</text>',
           '<text x="24" y="59" font-size="14">Номер</text>',
           '<text x="887" y="59" font-size="14">Опора</text>']
    for step in range(7):
        t = seconds*step/6
        svg.extend([f'<path d="M{x(t)} 68 V{height-62}" stroke="#cedbe3"/>',
                    f'<text x="{x(t)}" y="59" font-size="14" text-anchor="middle">{t:.1f} с</text>'])
    colors = dict(seen='#9eafbd', deferred='#bc6319', selected='#2460bd', pickup='#6744b1')
    for n,item in enumerate(tracks):
        uid, y = item['id'], 89+n*38
        svg.append(f'<text x="24" y="{y+5}" font-size="16" font-weight="bold">№ {uid}</text>')
        for event,after in zip(events, events[1:]):
            state = next((m['state'] for m in event['memory'] if m['id'] == uid), None)
            a, b = x(event['t']), x(after['t'])
            if state in colors:
                svg.append(f'<path d="M{a} {y} H{b}" stroke="{colors[state]}" stroke-width="10"/>')
        ring = next((r0 for r0 in r['targets'] if r0['memory_id'] == uid), None)
        if ring and ring['received_s'] is not None:
            at = ring['received_s']
            if ring['loaded_s'] is not None:
                a, b = x(ring['loaded_s']), x(ring['outside_s'] or seconds)
                svg.append(f'<path d="M{a} {y} H{b}" stroke="#08734c" stroke-width="10"/>')
            svg.append(f'<circle cx="{x(at)}" cy="{y}" r="7" fill="#08734c"/>')
            svg.append(f'<text x="887" y="{y+5}" font-size="15">{at:.2f} с</text>')
    for i,(color,label) in enumerate([(colors['seen'],'В памяти'),(colors['deferred'],'Подход отложен'),
                                      (colors['selected'],'Текущая цель'), (colors['pickup'],'Захват и перенос'),
                                      ('#08734c','В контейнере')]):
        svg.append(f'<circle cx="{32+i*194}" cy="{height-28}" r="6" fill="{color}"/>')
        svg.append(f'<text x="{47+i*194}" y="{height-23}" font-size="15">{label}</text>')
    return '\n'.join(svg+['</svg>', ''])


def report(r):
    last, targets = r['events'][-1], r['targets']
    first = next((e['queue'] for e in r['events'] if e['queue']), [])
    verdict = 'пройдена' if r['passed'] else 'не пройдена'
    queue = 'Очередь в конце — '+numbers(last['queue'])+'.' if last['queue'] else 'В конце очередь пуста.'
    lines = ['# Сбор и перевозка гофрированных колец', '',
             f"Проверка сбора и продолжения поиска **{verdict}**. "
             f"Засчитано укладок **{len(r['confirmed'])} из {len(targets)}**. "
             f"На последнем шаге в контейнере **{r['final_count']} из {len(targets)}**. "
             f"За {last['t']:.2f} с робот проехал {last['travel_m']:.2f} м и отметил на карте {last['coverage_m2']:.2f} м² наблюдаемых ячеек.",
             '', f"Шины `{r['tyres']}`, покрытие `{r['surface']}`, MuJoCo {r['mujoco']}. "
             f"Последняя фаза «{last['phase']}»." + (' Достигнут лимит времени.' if last['active'] and not r['error'] else ''),
             '', f"Порядок загрузки по номерам стенда — {numbers(r['loaded'])}. "
             f"Подтверждённые записи памяти — {numbers(last['collected'])}. "
             f"Номера в памяти назначаются по наблюдениям и могут отличаться от номеров на стенде. "
             f"Первая очередь — {numbers(first)}. {queue}", '',
             '![Поиск, захват и перевозка каждого кольца](timeline.svg)', '',
             '| Кольцо | Запись | Наблюдения | Подъём, мм | В губках, с | Начало подъёма, с | Первая опора, с | Подтверждение, с | Следующая фаза поиска |',
             '|---:|---:|---:|---:|---:|---:|---:|---:|---|']
    for row in sorted(targets, key=lambda c: c['loaded_s'] or math.inf):
        delta = 1000*(row['peak_m']-row['initial_m'][2])
        search = f"{row['resumed_phase']} ({row['resumed_s']:.3f} с)" if 'resumed_s' in row else '—'
        fields = [row['target'], row['memory_id'], row.get('hits'), f'{delta:.1f}', row['held_s'],
                  row['lifted_s'], row['received_s'], row.get('confirmed_s'), search]
        lines.append('| ' + ' | '.join('—' if x is None else str(x) for x in fields) + ' |')
    lines.extend(['', '## Перевозка', ''])
    loaded = sorted((c for c in targets if c['loaded_s'] is not None), key=lambda c: c['loaded_s'])
    if loaded:
        first_load = loaded[0]
        lines.append(f"После подтверждения загрузки №{first_load['target']} прошло "
                     f"{first_load['after_s']:.2f} с. За это время робот прошёл {first_load['after_m']:.3f} м.")
        if r['between_m'] is not None:
            lines.append(f"До начала подъёма второго кольца он прошёл {r['between_m']:.4f} м.")
    else:
        lines.append('Подтверждения загрузки не было.')
    for row in loaded:
        support = ', '.join('дно' if key == 'bottom' else f"кольцо №{key.split('_')[1]}"
                            for key in row['support_n']) or 'не подтверждена'
        retained = ('в контейнере до конца заезда' if row['outside_s'] is None else
                    f"первый выход за границы на {row['outside_s']:.3f} с")
        lines.append(f"\n- №{row['target']}. Опора при укладке — {support}. "
                     f"Высота центра в системе шасси {1000*row['min_z_m']:.1f}–{1000*row['max_z_m']:.1f} мм, "
                     f"{retained}. Максимальный выступ над бортом после подтверждения — "
                     f"{row['max_above_rim_mm']:.2f} мм.")
    if loaded:
        lines.extend(['', f"Полностью ниже борта в конце заезда — {sum(t['fully_inside'] for t in loaded)} из {len(targets)}."])
    lines.extend(['', '## Координаты в памяти', '',
                  'Координаты даны в метрах от старта. Ошибка измерена в плоскости пола '
                  'относительно центра именно того ЦО, который был поднят. В неё входят '
                  'ошибка дальности по камере и накопленный дрейф одометрии.', '',
                  '| Запись | Первый раз подтверждена, с | X, Y при обнаружении | Ошибка, мм | X, Y при подъёме | Ошибка, мм |',
                  '|---:|---:|---:|---:|---:|---:|'])
    for row in sorted((c for c in targets if 'first_xy_m' in c), key=lambda c: c['memory_id']):
        lines.append(f"| {row['memory_id']} | {row['first_seen_s']} | {numbers(row['first_xy_m'])} | "
                     f"{row['first_error_mm']} | {numbers(row['memory_xy_m'])} | {row['memory_error_mm']} |")
    cleared = next((e for e in r['events'] if len(e['collected']) == len(targets)), None)
    if cleared:
        lines.extend(['', '## После последнего кольца', '',
                      f"Последний сбор подтверждён на {cleared['t']:.3f} с. Далее робот прошёл "
                      f"{last['travel_m']-cleared['travel_m']:.2f} м. Площадь ячеек с наблюдениями "
                      f"изменилась с {cleared['coverage_m2']:.2f} до {last['coverage_m2']:.2f} м². "
                      "Это площадь на карте одометрии. Погрешности положения и ширина лучей "
                      "могут смещать контуры стен."])
    lines.extend(['', '## Проверки', ''])
    criteria = dict(two_distinct='Подтверждены как минимум два разных кольца', resumed='После каждой подтверждённой укладки начался новый поиск',
                    order='Порядок загрузки совпал с памятью', memory='Очередь и статусы согласованы',
                    locations='При обнаружении и подъёме ближайший к записи ЦО совпал с поднятым',
                    held='Обе губки удерживали каждое поднятое кольцо минимум 0,55 с',
                    seated='После разжима подтверждена опора на дно или на ранее загруженное кольцо',
                    retained='После подтверждения все секции оставались внутри и ниже края на каждом шаге',
                    driving='С первым кольцом робот проехал более 5 см до подъёма следующего',
                    obstacles='Все жёлтые кубики остались на исходных местах',
                    no_wall='Нет контактов со стенами комнаты и перегородками',
                    no_cube_collision='Робот не задевал жёлтые кубики',
                    no_error='Нет ошибок симуляции и навигации',
                    complete='Все кольца в контейнере, в памяти по одной записи на каждое',
                    exploration='После последнего сбора робот продолжил движение и расширил карту')
    for key, passed in r['checks'].items():
        lines.append(f"- {criteria[key]} — {'да' if passed else 'нет'}")
    if r['error']:
        lines.extend(['', r['error']])
    for p in r['contacts']:
        lines.append(f"- {PARTS[p['part']]} и `{p['obstacle']}` с {p['first_s']} с. "
                     f"Максимальная нормальная сила в точке контакта {p['peak_n']:.2f} Н.")
    lines.extend(['', '## Методика', '',
                  'Стандартный стенд «Кубики и стенки», одна команда `gather`. Состояние навигатора '
                  'проверяется каждые 50 мс и при смене фазы. Положения колец, препятствия и силы контактов '
                  'проверяются на каждом физическом шаге независимо от навигатора. Пол исключён. '
                  'В исходной сцене десять жёлтых препятствий и два красных кольца из гофры.', '',
                  'При подъёме кольца на 10 мм фиксируется активная запись памяти. '
                  'Контрольная программа проверяет подъём на 40 мм и одновременную ненулевую силу '
                  'на обеих губках минимум 0,55 с. Кольцо состоит из 16 упругих секций. '
                  'Высота измеряется по среднему положению центров секций. Первая опора отмечает '
                  'момент, когда после раскрытия пальцев гофра удерживается на дне или нижнем кольце. '
                  'Верхний обод затем дополнительно прижимается. Для зачёта укладки '
                  'нужны разжим губок, остановка внутри контейнера и положительная вертикальная '
                  'сила от дна или ранее загруженного кольца. В движении границы проверяются '
                  'на каждом шаге в системе шасси. Временная потеря опоры при тряске допускается. '
                  'Продолжение поиска засчитывается после перехода от фазы «Продолжение поиска» '
                  'к осмотру, исследованию или выбору другой цели.', '',
                  f"Повторить командой `python tools/verify_memory.py --seconds {r['limit_s']:g} --tyres {r['tyres']}`.",
                  '', '[События и измерения](results.json)', ''])
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=58.)
    parser.add_argument('--out', type=Path, default=ROOT/'out/memory')
    parser.add_argument('--tyres', choices=TYRES, default='tread')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('Длительность должна быть положительной.')
    sim = Sim(stand='blocks', tyres=args.tyres)
    try:
        result = trace(sim, args.seconds)
    finally:
        if sim.monitor:
            sim.monitor.close()
    evaluate(result)
    args.out.mkdir(exist_ok=True, parents=True)
    (args.out/'results.json').write_text(json.dumps(result, ensure_ascii=False, allow_nan=False,
                                                   indent=2)+'\n', encoding='utf8')
    (args.out/'timeline.svg').write_text(timeline(result), encoding='utf8')
    (args.out/'comparison.md').write_text(report(result), encoding='utf8')
    print(result['confirmed'], result['checks'], result['error'] or '', flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
