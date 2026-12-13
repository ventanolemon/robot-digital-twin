# -*- coding: utf-8 -*-
"""Сборка геометрической модели робота (model/geometry.json).

Система координат: x — вперёд, y — влево, z — вверх; начало координат — центр
колёсной базы на полу. Размеры, которых нет в онтологии или схеме, помечены как
допущения (source = assumed). Общие с электрической моделью величины (диаметр
колеса, колея, масса, стоп SG90 и т. д.) берутся из model/robot_model.json,
чтобы значения не дублировались.
"""
import json
import math
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(ROOT, 'model', 'robot_model.json')
OUT = os.path.join(ROOT, 'model', 'geometry.json')

COLORS = {
    'plate': [0.25, 0.27, 0.30, 1.0], 'board': [0.10, 0.45, 0.25, 1.0], 'power': [0.15, 0.30, 0.70, 1.0],
    'metal': [0.70, 0.72, 0.75, 1.0], 'wheel': [0.08, 0.08, 0.08, 1.0], 'sensor': [0.55, 0.20, 0.60, 1.0],
    'camera': [0.12, 0.12, 0.12, 1.0], 'bin': [0.85, 0.75, 0.30, 0.55], 'servo': [0.20, 0.35, 0.80, 1.0],
    'link': [0.85, 0.45, 0.10, 1.0], 'misc': [0.45, 0.45, 0.45, 1.0],
}


def main():
    with open(MODEL, encoding='utf-8') as f:
        model = json.load(f)
    P = lambda n: model['params'][n]['v']
    wheel_d, track = P('wheel.d'), P('chassis.track')
    wheel_r = wheel_d / 2.0

    def prm(v, u, source, note=''):
        return {'v': v, 'u': u, 'source': source, 'note': note}

    params = {
        'wheelbase': prm(0.150, 'м', 'assumed', 'расстояние между осями передних и задних колёс'),
        'wheel_w': prm(0.026, 'м', 'assumed', 'ширина колеса'),
        'plate_len': prm(0.200, 'м', 'assumed', 'длина пластин ярусов'),
        'plate_wid': prm(0.150, 'м', 'assumed', 'ширина пластин ярусов'),
        'plate_th': prm(0.003, 'м', 'assumed', 'толщина пластин'),
        'tier1_z': prm(0.052, 'м', 'assumed', 'высота центра первого яруса'),
        'tier2_z': prm(0.105, 'м', 'assumed', 'высота центра второго яруса; онтология: Pi на втором ярусе (phy165)'),
        'front_edge_x': prm(0.108, 'м', 'derived', 'передний край робота: ось передних колёс + радиус колеса'),
        'arm_base_x': prm(0.090, 'м', 'assumed', 'ось поворотного основания манипулятора на втором ярусе'),
        'shoulder_h': prm(0.026, 'м', 'assumed', 'высота оси нижнего сустава над вторым ярусом'),
        'link1': prm(0.100, 'м', 'assumed', 'длина нижнего звена'),
        'link2': prm(0.090, 'м', 'assumed', 'длина среднего звена'),
        'jaw_len': prm(0.040, 'м', 'assumed', 'длина губок захвата'),
        'jaw_open_max': prm(0.050, 'м', 'ontology', 'phy073: раскрытие захвата от 5 см'),
        'gripper_lever': prm(0.015, 'м', 'assumed', 'плечо рычага захвата: сила сжатия = момент упора / плечо'),
        'reach_req': prm(0.100, 'м', 'ontology', 'phy067: радиус зоны досягаемости 10 см от переднего края'),
        'near_cam_pitch': prm(-45.0, '°', 'ontology', 'phy151: наклон оптической оси ближней камеры 45° вниз'),
        'near_cam_fovy': prm(45.0, '°', 'assumed', 'вертикальный угол поля зрения Raspberry Pi Camera v2'),
        'far_cam_fovy': prm(40.0, '°', 'assumed', 'вертикальный угол поля зрения веб-камеры'),
        'stall_mg90s': prm(0.18, 'Н·м', 'assumed', 'момент упора MG90S при 5 В'),
        'stall_sg90': prm(0.15, 'Н·м', 'assumed', 'момент упора SG90 при 5 В'),
        'target_len': prm((0.05, 0.07), 'м', 'ontology', 'log144: длина целевого объекта 5–7 см'),
        'target_d': prm(0.02, 'м', 'ontology', 'диаметр целевого объекта 2 см'),
        'stop_range': prm((0.07, 0.10), 'м', 'ontology', 'log113: остановка в 7–10 см от ближайшей точки цели'),
    }

    z1 = params['tier1_z']['v'] + params['plate_th']['v'] / 2.0      # верх первого яруса
    z2 = params['tier2_z']['v'] + params['plate_th']['v'] / 2.0      # верх второго яруса
    parts = []

    def part(name, size, pos, mass, color, onto=None, source='assumed', note='', tier=1, collide=False):
        parts.append({'name': name, 'shape': 'box', 'size': [round(x, 5) for x in size], 'pos': [round(x, 5) for x in pos],
                      'mass': mass, 'rgba': COLORS[color], 'onto': onto, 'source': source, 'note': note, 'tier': tier,
                      'collide': collide})

    L, W, T = params['plate_len']['v'], params['plate_wid']['v'], params['plate_th']['v']
    part('tier1', (L, W, T), (0, 0, params['tier1_z']['v']), 0.100, 'plate', note='первый ярус', tier=1)
    part('tier2', (L, W, T), (0, 0, params['tier2_z']['v']), 0.100, 'plate', note='второй ярус', tier=2)
    for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        h = params['tier2_z']['v'] - params['tier1_z']['v'] - T
        part('standoff%d' % (i + 1), (0.006, 0.006, h), (sx * 0.090, sy * 0.065, params['tier1_z']['v'] + T / 2 + h / 2), 0.005, 'metal',
             note='винтовая стойка', tier=0)
    # первый ярус
    part('battery', (0.070, 0.058, 0.022), (-0.055, -0.012, z1 + 0.011), 0.170, 'power', onto='batteryPack',
         source='ontology', note='EV1865-3S1P; онтология: съёмная батарея (phy036)', tier=1)
    part('bms', (0.060, 0.040, 0.008), (-0.055, 0.047, z1 + 0.004), 0.030, 'board', onto='batteryProtection', tier=1)
    part('lm2596', (0.043, 0.021, 0.012), (0.0215, 0.050, z1 + 0.006), 0.025, 'board', onto='powerConverter', tier=1)
    part('uno_shield', (0.069, 0.053, 0.030), (0.0195, -0.040, z1 + 0.015), 0.065, 'board', onto='actuatorController',
         source='ontology', note='Uno R3 с надетым Motor Shield; онтология: крепление к ярусу стойками (phy019, phy022)', tier=1)
    part('term_left', (0.029, 0.013, 0.008), (0.070, 0.055, z1 + 0.004), 0.010, 'misc', onto='terminalBlockLeft', tier=1)
    part('term_right', (0.029, 0.013, 0.008), (0.070, -0.055, z1 + 0.004), 0.010, 'misc', onto='terminalBlockRight', tier=1)
    # моторы под первым ярусом
    wheels = []
    wb = params['wheelbase']['v']
    for name, x, side, onto, sigma in (('mlf', wb / 2, 1, 'motorFrontLeft', 1.0), ('mlr', -wb / 2, 1, 'motorRearLeft', 1.0),
                                       ('mrf', wb / 2, -1, 'motorFrontRight', -1.0), ('mrr', -wb / 2, -1, 'motorRearRight', -1.0)):
        y_w = side * track / 2.0
        y_m = side * (track / 2.0 - params['wheel_w']['v'] / 2.0 - 0.010 - 0.028)
        part(name, (0.025, 0.056, 0.025), (x, y_m, wheel_r), 0.095, 'metal', onto=onto,
             source='ontology', note='JGA25-370B; онтология: через подвеску к первому ярусу (phy108)', tier=0)
        wheels.append({'name': 'wheel_' + name[1:], 'motor': name, 'pos': [round(x, 5), round(y_w, 5), round(wheel_r, 5)],
                       'sigma': sigma, 'onto': onto, 'joint': 'wheel_' + name[1:], 'mass': 0.025})
    # второй ярус
    part('reservoir', (0.080, 0.060, 0.050), (0.035, 0.047, z2 + 0.025), 0.060, 'bin', onto='collectionBin',
         source='ontology', note='phy202: полезные размеры 8 × 6 × 5 см; за камерами сбоку от руки (E-12)', tier=2)
    part('pi', (0.085, 0.056, 0.020), (-0.0525, 0.036, z2 + 0.010), 0.045, 'board', onto='onboardComputer',
         source='ontology', note='Raspberry Pi 3 B+; онтология: второй ярус (phy165)', tier=2)
    part('pca9685', (0.062, 0.025, 0.012), (0.031, -0.0495, z2 + 0.006), 0.015, 'board', onto='servoController',
         source='ontology', note='онтология: крепление к ярусу стойками (phy053)', tier=2)
    part('mpu6050', (0.021, 0.016, 0.003), (0.030, -0.014, z2 + 0.0015), 0.005, 'sensor', onto='motionSensor6Axis', tier=2)
    part('rx_8bitdo', (0.025, 0.015, 0.008), (-0.075, -0.050, z2 + 0.004), 0.010, 'misc', note='USB-приёмник пульта', tier=2)
    part('cam_far_body', (0.030, 0.060, 0.025), (0.116, 0.050, 0.095), 0.050, 'camera', onto='farCamera',
         source='ontology', note='онтология: на передней части, по направлению движения (phy145, phy146)', tier=2)
    part('cam_near_mast', (0.006, 0.006, 0.070), (0.090, -0.060, z2 + 0.035), 0.010, 'metal', note='стойка ближней камеры', tier=2)
    part('cam_near_body', (0.025, 0.024, 0.006), (0.092, -0.060, z2 + 0.0735), 0.010, 'camera', onto='nearCamera',
         source='ontology', note='онтология: у передней кромки, наклон 45° вниз (phy151)', tier=2)

    arm = {
        'base': {'pos': [params['arm_base_x']['v'], 0.0, round(z2, 5)], 'joint': 'base_yaw', 'axis': [0, 0, 1],
                 'range': [-3 * math.pi / 4, 3 * math.pi / 4], 'servo': 'SG90 360', 'stall_nm': params['stall_sg90']['v'],
                 'range_note': 'ограничено диапазоном потенциометра обратной связи ±135° (допущение)'},
        'shoulder_h': params['shoulder_h']['v'],
        'link1': {'len': params['link1']['v'], 'joint': 'lower_joint', 'axis': [0, 1, 0], 'range': [-math.pi / 2, math.pi / 2],
                  'servo': 'MG90S', 'stall_nm': params['stall_mg90s']['v'], 'servo_mass': 0.013, 'link_mass': 0.012},
        'link2': {'len': params['link2']['v'], 'joint': 'middle_joint', 'axis': [0, 1, 0], 'range': [0.0, math.pi],
                  'servo': 'MG90S', 'stall_nm': params['stall_mg90s']['v'], 'servo_mass': 0.013, 'link_mass': 0.012},
        'gripper': {'jaw_len': params['jaw_len']['v'], 'open_max': params['jaw_open_max']['v'], 'servo': 'MG90S',
                    'stall_nm': params['stall_sg90']['v'], 'lever_m': params['gripper_lever']['v'],
                    'palm_mass': 0.010, 'servo_mass': 0.013, 'jaw_mass': 0.004},
        'mapping': {
            'base': 'скорость, °/с = (θ1 − стоп) · max_deg_s / 90; стоп = servo360.stop_deg',
            'lower': 'угол сустава, рад = (θ2 − 90°) · π/180; θ2 = 90° — звено вертикально',
            'middle': 'угол сустава, рад = (180° − θ3) · π/180',
            'gripper': 'раскрытие, м = θ4 / 180 · 0,05',
        },
        'poses': {
            'home': {'desc': 'Манипулятор сложен над платформой; захват закрыт', 'angles': [115, 60, 20, 0]},
            'grasp': {'desc': 'Захват раскрыт, находится у целевого объекта в зоне досягаемости', 'angles': [115, 100, 70, 180]},
            'carry': {'desc': 'Захват удерживает целевой объект над платформой', 'angles': [115, 45, 45, 60]},
            'place': {'desc': 'Захват находится над отверстием резервуара на борту', 'angles': [115, 50, 40, 60]},
        },
    }
    cameras = [
        {'name': 'cam_near', 'onto': 'nearCamera', 'pos': [0.092, -0.060, round(z2 + 0.0735, 5)], 'pitch_deg': params['near_cam_pitch']['v'],
         'fovy_deg': params['near_cam_fovy']['v'], 'source': 'наклон — phy151; положение и поле зрения — допущения'},
        {'name': 'cam_far', 'onto': 'farCamera', 'pos': [0.131, 0.050, 0.095], 'pitch_deg': 0.0,
         'fovy_deg': params['far_cam_fovy']['v'], 'source': 'положение и поле зрения — допущения'},
    ]
    sonars = [
        {'name': 'sonar_c', 'pos': [0.108, 0.0, 0.075], 'yaw_deg': 0.0, 'onto': 'ultrasonicCenter'},
        {'name': 'sonar_l', 'pos': [0.095, 0.060, 0.075], 'yaw_deg': 40.0, 'onto': 'ultrasonicLeft'},
        {'name': 'sonar_r', 'pos': [0.095, -0.060, 0.075], 'yaw_deg': -40.0, 'onto': 'ultrasonicRight'},
    ]
    geo = {
        'meta': {
            'frame': 'x — вперёд, y — влево, z — вверх; начало координат — центр колёсной базы на полу',
            'units': 'м, кг, рад',
            'sources': 'ontology — требование онтологии; assumed — допущение; derived — выведено; model — из robot_model.json',
            'decisions': '07.12.2026: шасси 4WD; сонары не установлены; измерение напряжения батареи не реализовано',
        },
        'shared': {'wheel_d': wheel_d, 'track': track, 'mass': P('chassis.mass'), 'mu_roll': P('chassis.mu_roll'),
                   'gear': P('motor.gear'), 'stop_deg': P('servo360.stop_deg'), 'slew_deg_s': P('servo.slew_deg_s'),
                   'servo360_max_deg_s': P('servo360.max_deg_s'), 'wheel_d_note': 'допущение; основание «Wild Thumper» отпало после решения о 4WD'},
        'params': params,
        'parts': parts,
        'wheels': wheels,
        'arm': arm,
        'cameras': cameras,
        'sonars': sonars,
        'sonars_installed': False,
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(geo, f, ensure_ascii=False, indent=1)
    fixed = sum(p['mass'] for p in parts)
    mobile = sum(w['mass'] for w in wheels)
    a = arm
    arm_mass = 0.009 + a['link1']['servo_mass'] + a['link1']['link_mass'] + a['link2']['servo_mass'] + a['link2']['link_mass'] + \
        a['gripper']['palm_mass'] + a['gripper']['servo_mass'] + 2 * a['gripper']['jaw_mass']
    print('частей:', len(parts), '| колёс:', len(wheels), '| масса частей %.3f кг, колёс %.3f кг, манипулятора %.3f кг' % (fixed, mobile, arm_mass))
    print('сумма %.3f кг при chassis.mass %.3f кг → неучтённая масса (провода, крепёж) %.3f кг' % (fixed + mobile + arm_mass, P('chassis.mass'), P('chassis.mass') - fixed - mobile - arm_mass))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
