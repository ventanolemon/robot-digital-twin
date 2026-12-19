# -*- coding: utf-8 -*-
"""Генерация MJCF (MuJoCo XML) из геометрической модели.

Вариант v6 — без обратной связи манипулятора; ont — с датчиками положения (потенциометрами).
sonars=True включает полигон, '13_3' воспроизводит опыт Test с лучами MuJoCo.
"""
import math
import xml.etree.ElementTree as ET

from .suspension import add_platform, mesh_data, vector


def quat_from_axes(x, y, z):
    """Кватернион (w, x, y, z) по ортонормированным осям — столбцам матрицы поворота."""
    m00, m01, m02 = x[0], y[0], z[0]
    m10, m11, m12 = x[1], y[1], z[1]
    m20, m21, m22 = x[2], y[2], z[2]
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2.0
        return (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    if m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        return ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    if m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        return ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
    return ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)


def camera_quat(yaw_deg=0.0, pitch_deg=0.0):
    """Кватернион камеры MuJoCo (смотрит вдоль −z, +y — вверх): направление «вперёд» с поворотом и наклоном вниз."""
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    d = (math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch))
    z = (-d[0], -d[1], -d[2])
    x = (d[1], -d[0], 0.0)                      # d × (0, 0, 1)
    n = math.sqrt(x[0] * x[0] + x[1] * x[1])
    x = (x[0] / n, x[1] / n, 0.0)
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    return quat_from_axes(x, y, z)


def look_at_xyaxes(pos, target):
    """Атрибут xyaxes камеры, смотрящей из pos на target."""
    d = [target[k] - pos[k] for k in range(3)]
    n = math.sqrt(sum(c * c for c in d))
    d = [c / n for c in d]
    x = (d[1], -d[0], 0.0)
    nx = math.sqrt(x[0] * x[0] + x[1] * x[1]) or 1.0
    x = (x[0] / nx, x[1] / nx, 0.0)
    z = (-d[0], -d[1], -d[2])
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    return ' '.join('%.6g' % c for c in (x + y))


def f(v):
    return ' '.join('%.6g' % c for c in v)


def add_pop_tube(root, i, spec, params):
    """Жёсткое кольцо по обмерам. STL виден, а контактные капсулы оставляют отверстие."""
    assets = root.find('asset')
    if assets.find("mesh[@name='pop_tube']") is None:
        vertices, faces = mesh_data('pop_tube.stl')
        ET.SubElement(assets, 'mesh', name='pop_tube', vertex=vertices, face=faces, scale='.001 .001 .001')
    body = root.find(f"./worldbody/body[@name='target_{i}']")
    cross = spec.get('axis') == 'y'
    color = '.85 .15 .15 1' if spec.get('color') == 'red' else '.12 .78 .29 1'
    ET.SubElement(body, 'geom', name=f'target_{i}_geom', type='mesh', mesh='pop_tube', rgba=color,
                  euler=vector((0, 0, math.pi / 2 if cross else 0)), mass='0', contype='0', conaffinity='0')
    a, b = params['ring_axes']['v']
    if cross:
        a, b = b, a
    points = [(a / 2 * math.cos(math.tau * k / 32), b / 2 * math.sin(math.tau * k / 32), 0)
              for k in range(32)]
    segments = list(zip(points, points[1:] + points[:1]))
    mass_per_m = spec.get('mass', .05) / sum(math.dist(p, q) for p, q in segments)
    for k, (p, q) in enumerate(segments):
        ET.SubElement(body, 'geom', name=f'target_{i}_rib_{k}', type='capsule', fromto=vector(p + q),
                      size=str(params['pop_tube_d']['v'] / 2), mass=str(mass_per_m * math.dist(p, q)),
                      rgba='0 0 0 0', friction='0.6 0.005 0.0001')


def build_mjcf(geo, model, variant='v6', sonars=None, timestep=0.002, marks=False, contacts=False, targets=(), bump=False,
                grip_kp=400.0, stand=None, tyres='rigid', partitions=None):
    """contacts=True: полый резервуар, сталкивающиеся губки и свободные цилиндры и кольца."""
    P = lambda n: model['params'][n]['v']
    sh, prm, arm = geo['shared'], geo['params'], geo['arm']
    if sonars is None:
        sonars = geo.get('sonars_installed', False)
    wheel_r = sh['wheel_d'] / 2.0
    motors = {w['motor'] for w in geo['wheels']}
    gear = sh['gear']
    armature = P('motor.j') * gear * gear
    damping = P('motor.b') * gear * gear
    tau_roll = sh['mu_roll'] * (sh['mass'] * 9.81 / 4.0) * wheel_r
    L, W, T = prm['plate_len']['v'], prm['plate_wid']['v'], prm['plate_th']['v']
    from .geometry import total_mass
    unacc = total_mass(geo)['unaccounted']

    out = []
    add = out.append
    add('<mujoco model="robot_%s">' % variant)
    add('  <compiler angle="radian" autolimits="true"/>')
    add('  <option timestep="%.6g" integrator="implicitfast"%s/>' % (timestep, ' cone="elliptic" impratio="10"' if contacts else ''))
    add('  <size memory="32M"/>')
    add('  <visual>')
    add('    <global offwidth="1280" offheight="960"/>')
    add('  </visual>')
    add('  <default>')
    add('    <geom friction="0.9 0.02 0.001" condim="4" solref="0.01 1" solimp="0.95 0.99 0.001"/>')
    add('    <joint damping="0.002" armature="1e-5"/>')
    add('  </default>')
    add('  <worldbody>')
    add('    <light name="top" pos="0 0 1.5" dir="0 0 -1" diffuse="0.9 0.9 0.9"/>')
    add('    <geom name="floor" type="plane" contype="3" size="3 3 0.05" rgba="0.82 0.84 0.86 1"/>')
    if marks:
        # проверочные отметки на полу: 7, 10, 25, 30 см (ближняя камера) и 90, 150 см (дальняя)
        front = prm['front_edge_x']['v']
        for dist, rgba in ((0.07, '1 0 0 1'), (0.10, '1 0.5 0 1'), (0.25, '0 0.7 0 1'), (0.30, '0 0.3 1 1'),
                           (0.90, '0.6 0 0.6 1'), (1.50, '0.3 0.3 0.3 1')):
            add('    <geom name="mark_%d" type="box" pos="%.6g 0 0.001" size="0.002 0.30 0.001" rgba="%s" contype="0" conaffinity="0"/>' % (
                int(round(dist * 100)), front + dist, rgba))
        add('    <geom name="target" type="capsule" fromto="%.6g -0.03 0.01 %.6g 0.03 0.01" size="0.01" rgba="0.9 0.2 0.2 1"/>' % (
            front + 0.10, front + 0.10))
    add('    <camera name="view_iso" pos="0.50 -0.42 0.36" xyaxes="%s"/>' % look_at_xyaxes((0.50, -0.42, 0.36), (0.03, 0.0, 0.07)))
    add('    <camera name="view_side" pos="0.02 -0.75 0.14" xyaxes="%s"/>' % look_at_xyaxes((0.02, -0.75, 0.14), (0.02, 0.0, 0.09)))
    add('    <camera name="view_top" pos="0.0 0.0 0.85" xyaxes="0 1 0 -1 0 0"/>')
    add('    <camera name="view_grasp" pos="0.46 -0.32 0.27" xyaxes="%s"/>' % look_at_xyaxes((0.46, -0.32, 0.27), (0.15, 0.0, 0.10)))
    add('    <body name="chassis" pos="0 0 0">')
    add('      <freejoint name="root"/>')
    for p in geo['parts']:
        if p['name'] in motors or p['name'].startswith(('tier', 'standoff', 'bin_post_')):
            continue
        if p['name'] in ('reservoir', 'yaw_plate', 'cam_mount', 'cam_near_body'):
            continue
        half = [s / 2.0 for s in p['size']]
        # Keep board inertia in the box. The detailed PCB and ports are visual only.
        rgba = '0 0 0 0' if p['name'] in ('pi', 'uno_shield', 'pca9685') else f(p['rgba'])
        add('      <geom name="%s" type="box" pos="%s" size="%s" mass="%.6g" rgba="%s" contype="0" conaffinity="0"/>' % (
            p['name'], f(p['pos']), f(half), p['mass'], rgba))
    if contacts:
        resv = next(p for p in geo['parts'] if p['name'] == 'reservoir')
        rx, ry, rz = resv['pos']
        sx, sy, sz = resv['size']
        t = 0.003
        col = f(resv['rgba'])
        add('      <geom name="reservoir_bottom" type="box" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g" rgba="%s"/>' % (rx, ry, rz - sz / 2 + t / 2, sx / 2, sy / 2, t / 2, col))
        for nm, py in (('reservoir_wall_l', ry + sy / 2 - t / 2), ('reservoir_wall_r', ry - sy / 2 + t / 2)):
            add('      <geom name="%s" type="box" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g" rgba="%s"/>' % (nm, rx, py, rz, sx / 2, t / 2, sz / 2, col))
        for nm, px in (('reservoir_wall_f', rx + sx / 2 - t / 2), ('reservoir_wall_b', rx - sx / 2 + t / 2)):
            add('      <geom name="%s" type="box" pos="%.6g %.6g %.6g" size="%.6g %.6g %.6g" rgba="%s"/>' % (nm, px, ry, rz, t / 2, sy / 2 - t, sz / 2, col))
    if unacc > 0:
        add('      <geom name="ballast" type="box" pos="0 0 %.6g" size="%.6g %.6g %.6g" mass="%.6g" rgba="0 0 0 0" contype="0" conaffinity="0"/>' % (
            prm['tier1_z']['v'], L / 2.0, W / 2.0, T / 2.0, unacc))
    # манипулятор
    b, l1, l2, g = arm['base'], arm['link1'], arm['link2'], arm['gripper']
    mpu = next(p for p in geo['parts'] if p['name'] == 'mpu6050')
    add('      <site name="imu" pos="%s" size="0.004"/>' % f(mpu['pos']))
    if sonars == '13_3':
        for s in geo['sonars']:
            yaw = math.radians(s['yaw_deg'])
            add('      <site name="%s" pos="%s" zaxis="%.6g %.6g 0" size="0.004"/>' %
                (s['name'], f(s['pos']), math.cos(yaw), math.sin(yaw)))
    for cam in geo['cameras']:
        q = camera_quat(0.0, cam['pitch_deg'])
        add('      <camera name="%s" pos="%s" quat="%s" fovy="%.6g"/>' % (cam['name'], f(cam['pos']), vector(q), cam['fovy_deg']))
    add('    </body>')
    if bump:
        add('    <body name="bump" pos="0.25 0.09 0.003">')
        add('      <geom name="bump" type="box" contype="3" size="0.03 0.035 0.003" mass="0" rgba="1 0.55 0.03 1"/>')
        add('    </body>')
    target_poses = []
    for i, t in enumerate(targets):
        kind = t.get('kind')
        if kind == 'pop_tube':
            radius = prm['pop_tube_d']['v'] / 2
        elif kind == 'cube':
            radius = .036
        elif kind in ('ring','flex'):
            radius = t.get('tube_radius', 0.01)
        else:
            radius = prm['target_d']['v'] / 2
        pos = vector((*t['pos'][:2], radius + .0005))
        target_poses.append(pos)
        add(f'    <body name="target_{i}" pos="{pos}">')
        add(f'      <freejoint name="target_{i}"/>')
        if kind == 'cube':
            # A free purple payload is distinct from the yellow mocap barriers.
            add(f'      <geom name="target_{i}_geom" type="box" size=".036 .036 .036" '
                'group="1" mass=".05" rgba=".56 .10 .95 1"/>')
            add('    </body>')
            continue
        if kind in ('pop_tube','flex'):
            # Add the mesh after the platform assets are available.
            add('    </body>')
            continue
        if kind == 'ring':
            # Полуоси осевой линии заданы до захвата. Круг остаётся частным случаем.
            # soft = (solref τ, solimp d0, dwidth, width) — податливость силикона: губки вдавливаются в трубку.
            R, r, n = t.get('ring_radius', 0.0375), radius, int(t.get('segments', 20))
            minor = t.get('ring_minor', R)
            soft = (' solref="%.4g 1" solimp="%.4g %.4g %.4g"' % tuple(t['soft'])) if t.get('soft') else ''
            for k in range(n):
                a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
                add('      <geom name="target_%d_geom_%d" type="capsule" fromto="%.6g %.6g 0 %.6g %.6g 0" size="%.6g" '
                    'mass="%.6g" rgba="%s" friction="%s"%s/>' % (
                        i, k, R * math.cos(a0), minor * math.sin(a0), R * math.cos(a1), minor * math.sin(a1), r,
                        t.get('mass', 0.02) / n, t.get('rgba', '0.2 0.75 0.2 1'), t.get('friction', '0.6 0.005 0.0001'), soft))
            add('    </body>')
            continue
        length = t.get('length', 0.05)
        if t.get('yaw') is not None:                 # ось трубки под углом yaw (рад) к продольной оси робота
            euler = '0 1.5707963 %.6g' % t['yaw']
        else:
            euler = '0 1.5707963 0' if t.get('axis', 'x') == 'x' else '1.5707963 0 0'
        add('      <geom name="target_%d_geom" type="cylinder" size="%.6g %.6g" euler="%s" mass="%.6g" rgba="0.85 0.15 0.15 1" friction="0.6 0.005 0.0001"/>' % (
            i, radius, length / 2.0, euler, t.get('mass', 0.05)))
        add('    </body>')
    add('  </worldbody>')
    add('  <tendon>')
    add('    <fixed name="grip">')
    add('      <joint joint="jaw_l" coef="1"/>')
    add('      <joint joint="jaw_r" coef="1"/>')
    add('    </fixed>')
    add('  </tendon>')
    add('  <actuator>')
    for w in geo['wheels']:
        add('    <motor name="motor_%s" joint="%s" gear="1" ctrlrange="-1.5 1.5"/>' % (w['motor'], w['joint']))
    add('    <velocity name="servo_base" joint="%s" kv="0.1" forcerange="-%.6g %.6g"/>' % (b['joint'], b['stall_nm'], b['stall_nm']))
    add('    <position name="servo_lower" joint="%s" kp="1.5" kv="0.004" forcerange="-%.6g %.6g"/>' % (l1['joint'], l1['stall_nm'], l1['stall_nm']))
    add('    <position name="servo_middle" joint="%s" kp="1.5" kv="0.004" forcerange="-%.6g %.6g"/>' % (l2['joint'], l2['stall_nm'], l2['stall_nm']))
    if contacts:
        fmax = g['stall_nm'] / g.get('lever_m', 0.015)
        # Жёсткость серво захвата, Н/м: по умолчанию 400 — на ней считались тесты двойника. Профиль симуляции 13_3
        # ставит 4000: при 1500 за допустимые 4° набирается 1,7 Н, а кольцу 20 г нужно от 2,5 Н; при 8000 губки
        # раскачиваются. Момент упора — по паспорту MG90S.
        # Сохраняем демпфирование, с которым проверялся захват Ø27 мм в Test.
        grip_kv = 2 if sonars == '13_3' else 4
        add('    <position name="servo_gripper" tendon="grip" kp="%.6g" kv="%g" forcerange="-%.6g %.6g" ctrlrange="0 %.6g"/>' % (grip_kp, grip_kv, fmax, fmax, g['open_max']))
    else:
        add('    <position name="servo_gripper" tendon="grip" kp="30" kv="0.3" forcerange="-1.5 1.5" ctrlrange="0 %.6g"/>' % g['open_max'])
    add('  </actuator>')
    add('  <sensor>')
    for w in geo['wheels']:
        add('    <jointpos name="enc_%s" joint="%s"/>' % (w['motor'], w['joint']))
        add('    <jointvel name="encvel_%s" joint="%s"/>' % (w['motor'], w['joint']))
    add('    <gyro name="gyro" site="imu"/>')
    add('    <accelerometer name="accel" site="imu"/>')
    add('    <framepos name="tip" objtype="site" objname="grip_tip"/>')
    if sonars:
        for s in geo['sonars']:
            if sonars == '13_3':
                add('    <rangefinder name="%s" site="%s"/>' % (s['name'], s['name']))
            else:
                add('    <user name="%s" objtype="site" objname="%s" dim="1" needstage="pos"/>' % (s['name'], s['name']))
    if variant == 'ont':
        add('    <jointpos name="pot_base" joint="%s"/>' % b['joint'])
        add('    <jointpos name="pot_lower" joint="%s"/>' % l1['joint'])
        add('    <jointpos name="pot_middle" joint="%s"/>' % l2['joint'])
        add('    <tendonpos name="pot_gripper" tendon="grip"/>')
    add('  </sensor>')
    home = arm['poses']['home']['angles']
    if stand:
        from .stands import DRIVE_HOME
        home = DRIVE_HOME
    from .geometry import angles_to_joints
    hj = angles_to_joints(geo, home)
    add('  <keyframe>')
    # Free chassis, arm, then four coordinates per corner (arm, wheel, eye, rod).
    lift = wheel_r - min(w['pos'][2] for w in geo['wheels'])
    jaw = home[3] / 180 * g['angle_max']
    key_qpos = f([0, 0, lift, 1, 0, 0, 0, 0, hj['q1'], hj['q2'], jaw, jaw] + [0] * (4 * len(geo['wheels'])))
    for pos in target_poses:
        key_qpos += f'  {pos} 1 0 0 0'
    add('    <key name="home" qpos="%s" ctrl="0 0 0 0  0 %.6g %.6g %.6g"/>' % (key_qpos, hj['q1'], hj['q2'], hj['opening']))
    add('  </keyframe>')
    add('</mujoco>')
    root = ET.fromstring(''.join(out))
    motor = dict(armature=str(armature), damping=str(damping), frictionloss=str(tau_roll))
    from .assembly import add_accessories
    from .tyres import MODES, SECTORS
    if tyres not in MODES:
        raise ValueError('Неизвестная модель шин')
    add_platform(root, geo, motor, tyres)
    add_accessories(root, geo)
    home_key = root.find('./keyframe/key')
    home_values = home_key.get('qpos').split()
    extra = home_values[len(home_values)-7*len(targets):]
    home_values = home_values[:len(home_values)-len(extra)]
    if tyres == 'tread':
        # All suspension and tyre joints have zero reset coordinates.
        home_values.extend(['0'] * (SECTORS * len(geo['wheels'])))
    for i, spec in enumerate(targets):
        home_values.extend(extra[i*7:i*7+7])
        if spec.get('kind') == 'flex':
            from .corrugation import add_loop
            home_values.extend(map(str, add_loop(root, i, spec)))
        if spec.get('kind') == 'pop_tube':
            add_pop_tube(root, i, spec, prm)
    home_key.set('qpos',' '.join(home_values))
    # MuJoCo reads joints in document order. Keep arm DOFs ahead of the four suspensions.
    chassis = root.find("./worldbody/body[@name='chassis']")
    base = chassis.find("body[@name='arm_base']")
    chassis.remove(base)
    chassis.insert(list(chassis).index(chassis.find('body')), base)
    if contacts:
        # Keep the same bin mass when splitting it into bottom and walls.
        walls = root.findall('./worldbody/body/geom')
        bin_parts = [g for g in walls if g.get('name', '').startswith('reservoir_')]
        density = resv['mass'] / sum(8 * math.prod(map(float, g.get('size').split())) for g in bin_parts)
        for g in bin_parts:
            g.set('density', str(density))
    if sonars and sonars != '13_3':
        from .sonars import install
        install(root, geo)
    if stand:
        from .stands import add_room
        add_room(root, stand, partitions)
    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='unicode') + '\n'
