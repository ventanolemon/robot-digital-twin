# -*- coding: utf-8 -*-
"""Генерация MJCF (MuJoCo XML) из геометрической модели.

Вариант v6 — без обратной связи манипулятора; ont — с датчиками положения (потенциометрами).
Сонары по умолчанию не устанавливаются (решение владельца от 07.12.2026).
"""
import math
import xml.etree.ElementTree as ET

from .suspension import add_platform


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


def add_ring(root, body, i, spec, params):
    """Free corrugated ring. The convex hull of a torus would obstruct the hole."""
    from .suspension import mesh_data, vector
    assets = root.find('asset')
    if assets.find("mesh[@name='pop_tube']") is None:
        v,f = mesh_data('pop_tube.stl')
        ET.SubElement(assets,'mesh',name='pop_tube',vertex=v,face=f,scale='.001 .001 .001')
    cross = spec.get('axis','x') == 'y'
    color = '.12 .78 .29 1' if spec.get('color','green') == 'green' else '.85 .15 .15 1'
    ET.SubElement(body,'geom',name=f'target_{i}_geom',type='mesh',mesh='pop_tube',rgba=color,
                  euler='0 0 1.570796327' if cross else '0 0 0',mass='0',contype='0',conaffinity='0')
    a,b = params['ring_axes']['v']
    if cross:
        a,b = b,a
    def pt(k):
        return (a*.5*math.cos(math.tau*k/32),b*.5*math.sin(math.tau*k/32),0)
    segments = [(pt(j),pt(j+1)) for j in range(32)]
    perimeter = sum(math.dist(*seg) for seg in segments)
    for j,(p,q) in enumerate(segments):
        ET.SubElement(body,'geom',name=f'target_{i}_rib_{j}',type='capsule',fromto=vector(p+q),
                      size=str(params['target_d']['v']/2),mass=str(spec.get('mass',.05)*math.dist(p,q)/perimeter),
                      rgba='0 0 0 0',friction='0.6 0.005 0.0001')


def build_mjcf(geo, model, variant='v6', sonars=None, timestep=0.002, marks=False, contacts=False, targets=(), bump=False):
    """contacts=True: полый резервуар, сталкивающиеся губки и целевые объекты (свободные цилиндры)."""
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
        # Keep the original inertia boxes, display boards and connectors separately.
        if p['name'] in ('pi','uno_shield','pca9685'):
            add('      <geom name="%s" type="box" pos="%s" size="%s" mass="%.6g" rgba="0 0 0 0" contype="0" conaffinity="0"/>' % (
                p['name'], f(p['pos']), f(half), p['mass']))
            continue
        add('      <geom name="%s" type="box" pos="%s" size="%s" mass="%.6g" rgba="%s" contype="0" conaffinity="0"/>' % (
            p['name'], f(p['pos']), f(half), p['mass'], f(p['rgba'])))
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
    if sonars:
        for s in geo['sonars']:
            yaw = math.radians(s['yaw_deg'])
            add('      <site name="%s" pos="%s" zaxis="%.6g %.6g 0" size="0.004"/>' % (s['name'], f(s['pos']), math.cos(yaw), math.sin(yaw)))
    for cam in geo['cameras']:
        q = camera_quat(0.0, cam['pitch_deg'])
        add('      <camera name="%s" pos="%s" quat="%s" fovy="%.6g"/>' % (
            cam['name'], f(cam['pos']), ' '.join('%.12g' % value for value in q), cam['fovy_deg']))
    add('    </body>')
    if bump:
        add('    <body name="bump" pos="0.25 0.09 0.003">')
        add('      <geom name="bump" type="box" contype="3" size="0.03 0.035 0.003" mass="0" rgba="1 0.55 0.03 1"/>')
        add('    </body>')
    for i, t in enumerate(targets):
        length = t.get('length', 0.05)
        euler = '0 1.5707963 0' if t.get('axis', 'x') == 'x' else '1.5707963 0 0'
        z = .0105 if t.get('kind')=='reference' else prm['target_d']['v']/2+.0005
        add('    <body name="target_%d" pos="%.6g %.6g %.6g">' % (i, *t['pos'],z))
        add('      <freejoint name="target_%d"/>' % i)
        if t.get('kind')=='reference':
            add('      <geom name="target_%d_geom" type="cylinder" size="0.01 %.6g" euler="%s" mass="%.6g" rgba="0.85 0.15 0.15 1" friction="0.6 0.005 0.0001"/>' % (
                i, length / 2.0, euler, t.get('mass', 0.05)))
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
        add('    <position name="servo_gripper" tendon="grip" kp="400" kv="2" forcerange="-%.6g %.6g" ctrlrange="0 %.6g"/>' % (fmax, fmax, g['open_max']))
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
            add('    <rangefinder name="%s" site="%s"/>' % (s['name'], s['name']))
    if variant == 'ont':
        add('    <jointpos name="pot_base" joint="%s"/>' % b['joint'])
        add('    <jointpos name="pot_lower" joint="%s"/>' % l1['joint'])
        add('    <jointpos name="pot_middle" joint="%s"/>' % l2['joint'])
        add('    <tendonpos name="pot_gripper" tendon="grip"/>')
    add('  </sensor>')
    home = arm['poses']['home']['angles']
    from .geometry import angles_to_joints
    hj = angles_to_joints(geo, home)
    add('  <keyframe>')
    # Free chassis, arm, then four coordinates per corner (arm, wheel, eye, rod).
    lift = wheel_r - min(w['pos'][2] for w in geo['wheels'])
    key_qpos = f([0, 0, lift, 1, 0, 0, 0, 0, hj['q1'], hj['q2'], 0, 0] + [0] * (4 * len(geo['wheels'])))
    for t in targets:
        z = .0105 if t.get('kind')=='reference' else prm['target_d']['v']/2+.0005
        key_qpos += '  %.6g %.6g %.6g 1 0 0 0' % (*t['pos'],z)
    add('    <key name="home" qpos="%s" ctrl="0 0 0 0  0 %.6g %.6g %.6g"/>' % (key_qpos, hj['q1'], hj['q2'], hj['opening']))
    add('  </keyframe>')
    add('</mujoco>')
    root = ET.fromstring(''.join(out))
    motor = dict(armature=str(armature), damping=str(damping), frictionloss=str(tau_roll))
    from .assembly import add_accessories
    add_platform(root, geo, motor)
    add_accessories(root, geo)
    for i, t in enumerate(targets):
        if t.get('kind')!='reference':
            add_ring(root, root.find(f"./worldbody/body[@name='target_{i}']"),i,t,prm)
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
    ET.indent(root, space='  ')
    return ET.tostring(root, encoding='unicode') + '\n'
