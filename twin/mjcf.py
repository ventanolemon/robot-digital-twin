# -*- coding: utf-8 -*-
"""Генерация MJCF (MuJoCo XML) из геометрической модели.

Вариант v6 — без обратной связи манипулятора; ont — с датчиками положения (потенциометрами).
Сонары по умолчанию не устанавливаются (решение владельца от 07.12.2026).
"""
import math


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


def build_mjcf(geo, model, variant='v6', sonars=None, timestep=0.002, marks=False, contacts=False, targets=()):
    """contacts=True: полый резервуар, сталкивающиеся губки и целевые объекты (свободные цилиндры)."""
    P = lambda n: model['params'][n]['v']
    sh, prm, arm = geo['shared'], geo['params'], geo['arm']
    if sonars is None:
        sonars = geo.get('sonars_installed', False)
    wheel_r = sh['wheel_d'] / 2.0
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
    add('    <geom name="floor" type="plane" size="3 3 0.05" rgba="0.82 0.84 0.86 1"/>')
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
        if contacts and p['name'] == 'reservoir':
            continue
        half = [s / 2.0 for s in p['size']]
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
    for w in geo['wheels']:
        add('      <body name="%s" pos="%s">' % (w['name'], f(w['pos'])))
        add('        <joint name="%s" type="hinge" axis="0 1 0" armature="%.6g" damping="%.6g" frictionloss="%.6g"/>' % (w['joint'], armature, damping, tau_roll))
        add('        <geom name="%s_geom" type="cylinder" size="%.6g %.6g" euler="1.5707963 0 0" mass="%.6g" rgba="0.08 0.08 0.08 1"/>' % (
            w['name'], wheel_r, prm['wheel_w']['v'] / 2.0, w['mass']))
        add('      </body>')
    # манипулятор
    b, l1, l2, g = arm['base'], arm['link1'], arm['link2'], arm['gripper']
    add('      <body name="arm_base" pos="%s">' % f(b['pos']))
    add('        <joint name="%s" type="hinge" axis="0 0 1" range="%.6g %.6g"/>' % (b['joint'], b['range'][0], b['range'][1]))
    add('        <geom name="servo_base" type="box" pos="0 0 0.0114" size="0.01125 0.0061 0.0114" mass="0.009" rgba="0.20 0.35 0.80 1" contype="0" conaffinity="0"/>')
    add('        <body name="link1" pos="0 0 %.6g">' % arm['shoulder_h'])
    add('          <joint name="%s" type="hinge" axis="0 1 0" range="%.6g %.6g"/>' % (l1['joint'], l1['range'][0], l1['range'][1]))
    add('          <geom name="servo_lower" type="box" pos="0 -0.012 0" size="0.0114 0.0061 0.01425" mass="%.6g" rgba="0.20 0.35 0.80 1" contype="0" conaffinity="0"/>' % l1['servo_mass'])
    add('          <geom name="link1_geom" type="box" pos="0 0 %.6g" size="0.006 0.003 %.6g" mass="%.6g" rgba="0.85 0.45 0.10 1" contype="0" conaffinity="0"/>' % (l1['len'] / 2.0, l1['len'] / 2.0, l1['link_mass']))
    add('          <body name="link2" pos="0 0 %.6g">' % l1['len'])
    add('            <joint name="%s" type="hinge" axis="0 1 0" range="%.6g %.6g"/>' % (l2['joint'], l2['range'][0], l2['range'][1]))
    add('            <geom name="servo_middle" type="box" pos="0 0.012 0" size="0.0114 0.0061 0.01425" mass="%.6g" rgba="0.20 0.35 0.80 1" contype="0" conaffinity="0"/>' % l2['servo_mass'])
    add('            <geom name="link2_geom" type="box" pos="0 0 %.6g" size="0.006 0.003 %.6g" mass="%.6g" rgba="0.85 0.45 0.10 1" contype="0" conaffinity="0"/>' % (l2['len'] / 2.0, l2['len'] / 2.0, l2['link_mass']))
    add('            <body name="gripper" pos="0 0 %.6g">' % l2['len'])
    add('              <geom name="palm" type="box" pos="0 0 0.004" size="0.010 0.025 0.004" mass="%.6g" rgba="0.85 0.45 0.10 1"%s/>' % (
        g['palm_mass'], '' if contacts else ' contype="0" conaffinity="0"'))
    add('              <geom name="servo_gripper" type="box" pos="0 0.031 0" size="0.0114 0.0061 0.01425" mass="%.6g" rgba="0.20 0.35 0.80 1" contype="0" conaffinity="0"/>' % g['servo_mass'])
    add('              <site name="grip_tip" pos="0 0 %.6g" size="0.003"/>' % (0.008 + g['jaw_len']))
    for nm, sy in (('jaw_l', 1), ('jaw_r', -1)):
        add('              <body name="%s" pos="0 %.6g 0.008">' % (nm, sy * 0.002))
        add('                <joint name="%s" type="slide" axis="0 %d 0" range="0 %.6g" damping="0.01"/>' % (nm, sy, g['open_max'] / 2.0))
        add('                <geom name="%s_geom" type="box" pos="0 0 %.6g" size="0.006 0.002 %.6g" mass="%.6g" rgba="0.85 0.45 0.10 1"%s/>' % (
            nm, g['jaw_len'] / 2.0, g['jaw_len'] / 2.0, g['jaw_mass'], ' friction="1.0 0.005 0.0001"' if contacts else ' contype="0" conaffinity="0"'))
        add('              </body>')
    add('            </body>')
    add('          </body>')
    add('        </body>')
    add('      </body>')
    mpu = next(p for p in geo['parts'] if p['name'] == 'mpu6050')
    add('      <site name="imu" pos="%s" size="0.004"/>' % f(mpu['pos']))
    if sonars:
        for s in geo['sonars']:
            yaw = math.radians(s['yaw_deg'])
            add('      <site name="%s" pos="%s" zaxis="%.6g %.6g 0" size="0.004"/>' % (s['name'], f(s['pos']), math.cos(yaw), math.sin(yaw)))
    for cam in geo['cameras']:
        q = camera_quat(0.0, cam['pitch_deg'])
        add('      <camera name="%s" pos="%s" quat="%s" fovy="%.6g"/>' % (cam['name'], f(cam['pos']), f(q), cam['fovy_deg']))
    add('    </body>')
    for i, t in enumerate(targets):
        length = t.get('length', 0.05)
        euler = '0 1.5707963 0' if t.get('axis', 'x') == 'x' else '1.5707963 0 0'
        add('    <body name="target_%d" pos="%.6g %.6g 0.0105">' % (i, t['pos'][0], t['pos'][1]))
        add('      <freejoint name="target_%d"/>' % i)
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
    key_qpos = '0 0 0 1 0 0 0  0 0 0 0  0 %.6g %.6g 0 0' % (hj['q1'], hj['q2'])
    for t in targets:
        key_qpos += '  %.6g %.6g 0.0105 1 0 0 0' % (t['pos'][0], t['pos'][1])
    add('    <key name="home" qpos="%s" ctrl="0 0 0 0  0 %.6g %.6g %.6g"/>' % (key_qpos, hj['q1'], hj['q2'], hj['opening']))
    add('  </keyframe>')
    add('</mujoco>')
    return '\n'.join(out) + '\n'
