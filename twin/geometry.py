# -*- coding: utf-8 -*-
"""Геометрическая модель: загрузка, проверки, кинематика манипулятора, поля зрения камер."""
import json
import math
import os

DEFAULT_GEOMETRY = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'model', 'geometry.json')


def load_geometry(path=DEFAULT_GEOMETRY):
    with open(path, encoding='utf-8') as f:
        return json.load(f)


def aabb(part):
    (x, y, z), (sx, sy, sz) = part['pos'], part['size']
    return (x - sx / 2, y - sy / 2, z - sz / 2), (x + sx / 2, y + sy / 2, z + sz / 2)


def find_overlaps(geo, tol=1e-4):
    """Пары неподвижных частей, чьи габаритные коробки пересекаются глубже tol."""
    out = []
    parts = geo['parts']
    for i in range(len(parts)):
        for j in range(i + 1, len(parts)):
            a, b = aabb(parts[i]), aabb(parts[j])
            # The angled board fits on the holder, inside its bounding box.
            if {parts[i]['name'], parts[j]['name']} == {'cam_mount', 'cam_near_body'}:
                continue
            depth = [min(a[1][k], b[1][k]) - max(a[0][k], b[0][k]) for k in range(3)]
            if min(depth) > tol:
                out.append((parts[i]['name'], parts[j]['name'], round(min(depth), 5)))
    return out


def arm_mass(geo):
    a = geo['arm']
    return (0.009 + a['link1']['servo_mass'] + a['link1']['link_mass'] + a['link2']['servo_mass'] + a['link2']['link_mass']
            + a['gripper']['palm_mass'] + a['gripper']['servo_mass'] + 2 * a['gripper']['jaw_mass'])


def suspension_mass(geo):
    prm = geo['params']
    return len(geo['wheels']) * (prm['swing_mass']['v'] + prm['shock_mass']['v'])


def total_mass(geo):
    fixed = sum(p['mass'] for p in geo['parts']) + suspension_mass(geo)
    wheels = sum(w['mass'] for w in geo['wheels'])
    arm = arm_mass(geo)
    return {'parts': fixed, 'wheels': wheels, 'arm': arm, 'sum': fixed + wheels + arm,
            'unaccounted': geo['shared']['mass'] - fixed - wheels - arm}


def angles_to_joints(geo, angles, max_deg_s=None):
    """Команды сервоприводов θ1…θ4 (0…180°) → скорость поворота (°/с), углы суставов (рад), раскрытие (м)."""
    sh = geo['shared']
    if max_deg_s is None:
        max_deg_s = sh['servo360_max_deg_s']
    return {'yaw_rate': (angles[0] - sh['stop_deg']) * max_deg_s / 90.0,
            'q1': math.radians(angles[1] - geo['arm']['link1']['zero_deg']),
            'q2': math.radians(180.0 - angles[2]),
            'opening': angles[3] / 180.0 * geo['arm']['gripper']['open_max']}


def joints_to_angles(geo, yaw, q1, q2, opening):
    """Обратное отображение: положение манипулятора → эквивалентные углы сервоприводов (для потенциометров)."""
    return [90.0 + math.degrees(yaw), geo['arm']['link1']['zero_deg'] + math.degrees(q1), 180.0 - math.degrees(q2),
            opening / geo['arm']['gripper']['open_max'] * 180.0]


def arm_fk(geo, yaw=0.0, q1=0.0, q2=0.0):
    """Прямая кинематика манипулятора в системе координат шасси."""
    a = geo['arm']
    bx, by, bz = a['base']['pos']
    c, s = math.cos(yaw), math.sin(yaw)

    def pt(x, z):
        return (bx + c * x, by + s * x, bz + z)

    hs, l1, l2 = a['shoulder_h'], a['link1']['len'], a['link2']['len']
    lg = a['gripper']['jaw_len']
    dx = a['gripper']['offset_x']
    a1, a2 = q1, q1 + q2
    return {'base': (bx, by, bz), 'shoulder': pt(0.0, hs),
            'elbow': pt(l1 * math.sin(a1), hs + l1 * math.cos(a1)),
            'wrist': pt(l1 * math.sin(a1) + l2 * math.sin(a2) + dx * math.cos(a2), hs + l1 * math.cos(a1) + l2 * math.cos(a2) - dx * math.sin(a2)),
            'tip': pt(l1 * math.sin(a1) + (l2 + lg) * math.sin(a2) + dx * math.cos(a2), hs + l1 * math.cos(a1) + (l2 + lg) * math.cos(a2) - dx * math.sin(a2))}


def center_of_mass(geo, angles=None):
    """Центр масс робота в позе манипулятора angles (по умолчанию «дом»)."""
    if angles is None:
        angles = geo['arm']['poses']['home']['angles']
    j = angles_to_joints(geo, angles)
    fk = arm_fk(geo, 0.0, j['q1'], j['q2'])
    a = geo['arm']
    acc = [0.0, 0.0, 0.0]
    total = 0.0

    def add(m, p):
        nonlocal total
        total += m
        for k in range(3):
            acc[k] += m * p[k]

    for p in geo['parts']:
        add(p['mass'], p['pos'])
    for w in geo['wheels']:
        add(w['mass'], w['pos'])
        x, y, z = w['pos']
        side = math.copysign(1, y)
        add(geo['params']['swing_mass']['v'], (x, side * 0.043, z + 0.005))
        add(geo['params']['shock_mass']['v'], (x, side * 0.040, z + 0.042))
    mid = lambda p, q: tuple((p[k] + q[k]) / 2.0 for k in range(3))
    S, E, W = fk['shoulder'], fk['elbow'], fk['wrist']
    add(0.009, (fk['base'][0], fk['base'][1], fk['base'][2] + 0.0114))
    add(a['link1']['servo_mass'], S)
    add(a['link1']['link_mass'], mid(S, E))
    add(a['link2']['servo_mass'], E)
    add(a['link2']['link_mass'], mid(E, W))
    add(a['gripper']['palm_mass'] + a['gripper']['servo_mass'], W)
    add(2 * a['gripper']['jaw_mass'], mid(W, fk['tip']))
    tm = total_mass(geo)
    if tm['unaccounted'] > 0:
        add(tm['unaccounted'], (0.0, 0.0, geo['params']['tier1_z']['v']))
    return tuple(v / total for v in acc), total


def stability_margin(geo, angles=None):
    """Запас устойчивости: расстояние от проекции центра масс до края опорного прямоугольника колёс."""
    com, _ = center_of_mass(geo, angles)
    wb, tr = geo['params']['wheelbase']['v'], geo['shared']['track']
    return min(wb / 2.0 - abs(com[0]), tr / 2.0 - abs(com[1]))


def reach_at_floor(geo, z_max=0.02, step=1.0):
    """Максимальный вылет кончика захвата на уровне пола (z ≤ z_max) от переднего края робота."""
    best = None
    lo, hi = math.degrees(geo['arm']['link1']['range'][0]), math.degrees(geo['arm']['link1']['range'][1])
    rlo, rhi = math.degrees(geo['arm']['link2']['range'][0]), math.degrees(geo['arm']['link2']['range'][1])
    q = lo
    while q <= hi + 1e-9:
        r = rlo
        while r <= rhi + 1e-9:
            tip = arm_fk(geo, 0.0, math.radians(q), math.radians(r))['tip']
            if tip[2] <= z_max and (best is None or tip[0] > best[0]):
                best = tip
            r += step
        q += step
    if best is None:
        return None
    return {'x': best[0], 'z': best[2], 'reach_from_front': best[0] - geo['params']['front_edge_x']['v']}


def pose_for_target(geo, target, step=1.0):
    """Ближайшая поза (q1, q2) без поворота основания к точке target; возвращает невязку."""
    best = None
    bx, by, _ = geo['arm']['base']['pos']
    yaw = math.atan2(target[1] - by, target[0] - bx)
    ylo, yhi = geo['arm']['base']['range']
    if not (ylo <= yaw <= yhi):
        yaw = max(ylo, min(yhi, yaw))
    lo, hi = math.degrees(geo['arm']['link1']['range'][0]), math.degrees(geo['arm']['link1']['range'][1])
    rlo, rhi = math.degrees(geo['arm']['link2']['range'][0]), math.degrees(geo['arm']['link2']['range'][1])
    q = lo
    while q <= hi + 1e-9:
        r = rlo
        while r <= rhi + 1e-9:
            tip = arm_fk(geo, yaw, math.radians(q), math.radians(r))['tip']
            d = math.sqrt(sum((tip[k] - target[k]) ** 2 for k in range(3)))
            if best is None or d < best['dist']:
                best = {'dist': d, 'q1': q, 'q2': r, 'tip': tip}
            r += step
        q += step
    best['yaw_deg'] = math.degrees(yaw)
    best['angles'] = [115, geo['arm']['link1']['zero_deg'] + best['q1'], 180.0 - best['q2'], 0]
    return best


def camera_ground_coverage(geo, cam):
    """Отрезок пола, попадающий в вертикальное поле зрения камеры: (ближний, дальний) от проекции камеры."""
    h = cam['pos'][2]
    pitch = -cam['pitch_deg']
    half = cam['fovy_deg'] / 2.0
    lo, hi = pitch + half, pitch - half
    near = h / math.tan(math.radians(lo)) if lo > 0 else 0.0
    far = h / math.tan(math.radians(hi)) if hi > 0 else float('inf')
    return near, far


def check(geo):
    """Сводка проверок геометрии: словарь с результатами."""
    front = geo['params']['front_edge_x']['v']
    res = {'overlaps': find_overlaps(geo)}
    res['mass'] = total_mass(geo)
    res['com'], res['mass_total'] = center_of_mass(geo)
    res['stability_margin_m'] = stability_margin(geo)
    res['reach_floor'] = reach_at_floor(geo)
    res['reach_required_m'] = geo['params']['reach_req']['v']
    res['cameras'] = {}
    for cam in geo['cameras']:
        near, far = camera_ground_coverage(geo, cam)
        x0 = cam['pos'][0]
        res['cameras'][cam['name']] = {'near_from_front': near + x0 - front, 'far_from_front': far + x0 - front}
    resv = next(p for p in geo['parts'] if p['name'] == 'reservoir')
    res['place'] = pose_for_target(geo, (resv['pos'][0], resv['pos'][1], resv['pos'][2] + resv['size'][2] / 2.0 + 0.03))
    return res


def report(geo):
    """Текстовый отчёт о геометрии (markdown)."""
    r = check(geo)
    L = ['# Геометрическая модель робота', '', geo['meta']['frame'] + '. Единицы: ' + geo['meta']['units'] + '.', '',
         'Источники размеров: ' + geo['meta']['sources'] + '.', '', '## Параметры', '', '| Параметр | Значение | Источник | Примечание |', '|---|---|---|---|']
    for k, p in geo['params'].items():
        v = p['v']
        L.append('| %s | %s %s | %s | %s |' % (k, v if not isinstance(v, tuple) else '–'.join(str(x) for x in v), p['u'], p['source'], p['note']))
    L += ['', '## Габариты оборудования в исходной позе', '', '| Часть | Размер (x, y, z), м | Центр (x, y, z), м | Масса, кг | Узел онтологии |', '|---|---|---|---|---|']
    for p in geo['parts']:
        L.append('| %s | %s | %s | %.3f | %s |' % (p['name'], ', '.join('%.3f' % x for x in p['size']), ', '.join('%.3f' % x for x in p['pos']), p['mass'], p['onto'] or '—'))
    L += ['', '## Проверки', '',
          '- Пересечения габаритов из таблицы: %s' % ('нет' if not r['overlaps'] else r['overlaps']),
          '- Масса: детали с подвеской %.3f + колёса %.3f + манипулятор %.3f = %.3f кг; неучтённая масса %.3f кг (отнесена к шасси)' % (
              r['mass']['parts'], r['mass']['wheels'], r['mass']['arm'], r['mass']['sum'], r['mass']['unaccounted']),
          '- Центр масс: (%.3f, %.3f, %.3f) м; запас устойчивости %.3f м' % (r['com'][0], r['com'][1], r['com'][2], r['stability_margin_m']),
          '- Вылет на уровне пола: %.3f м от переднего края при требовании %.3f м' % (r['reach_floor']['reach_from_front'], r['reach_required_m'])]
    for name, c in r['cameras'].items():
        L.append('- Камера %s: пол в поле зрения от %.3f м до %s м от переднего края' % (name, c['near_from_front'], ('%.3f' % c['far_from_front']) if c['far_from_front'] != float('inf') else 'горизонта'))
    L.append('- Поза «Размещение» над резервуаром: невязка %.4f м при углах %s (поворот основания %.0f°)' % (r['place']['dist'], r['place']['angles'], r['place']['yaw_deg']))
    return '\n'.join(L) + '\n'
