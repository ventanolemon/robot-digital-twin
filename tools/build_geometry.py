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

    deck = .071
    front = .140
    params = {
        'wheelbase': prm(2*(front-wheel_r), 'м', 'derived', 'передний торец вровень с шиной'),
        'wheel_w': prm(0.035, 'м', 'cad', 'ширина по чертежу'),
        'plate_len': prm(0.280, 'м', 'cad', 'длина оснований'),
        'plate_wid': prm(0.090, 'м', 'cad', 'ширина оснований'),
        'plate_th': prm(0.002, 'м', 'cad', 'толщина пластин'),
        'tier1_z': prm(deck + 0.001, 'м', 'derived', 'центр нижней пластины'),
        'tier2_z': prm(deck + 0.063, 'м', 'derived', 'центр верхней пластины'),
        'front_edge_x': prm(front, 'м', 'derived', 'передний край платформы с колёсами'),
        'arm_base_x': prm(0.131, 'м', 'cad', 'середина передних отверстий, шаг 70 мм'),
        'post_h': prm(0.060, 'м', 'derived', 'стойки верхнего основания 2 × 30 мм'),
        'bin_post_h': prm(0.025, 'м', 'measured', 'чистый зазор до дна контейнера'),
        'eye_height': prm(.012, 'м', 'derived', 'ось верхнего пальца над нижней плитой'),
        'pocket_gap': prm(.005, 'м', 'measured', 'зазор MG90S плеча и локтя до дна кармана'),
        'shock_k': prm(2000.0, 'Н/м', 'assumed', 'жёсткость одной пружины'),
        'shock_c': prm(35.0, 'Н·с/м', 'assumed', 'вязкое демпфирование вдоль штока'),
        'shock_preload': prm(0.00425, 'м', 'assumed', 'поджатие пружины при номинальной длине'),
        'swing_limit': prm(0.15, 'рад', 'assumed', 'предел угла рычага в каждую сторону'),
        'swing_mass': prm(0.025, 'кг', 'assumed', 'рычаг с нижним пальцем'),
        'shock_mass': prm(0.016, 'кг', 'assumed', 'амортизатор с пружиной'),
        'shoulder_h': prm(0.04095, 'м', 'derived', 'Y плеча 39,95 от нуля сборки, подошва Y = −1 мм'),
        'link1': prm(0.113995, 'м', 'cad', 'ServoMiniArm, межосевое расстояние'),
        'link2': prm(0.07701, 'м', 'cad', 'до оси шестерён'),
        'jaw_len': prm(0.03615, 'м', 'cad', 'до конца губки от её оси'),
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
        'pop_tube_d': prm(.027, 'м', 'measured', 'диаметр гофры Pop Tube'),
        'ring_axes': prm((.070,.057), 'м', 'measured', 'оси эллипса по средней линии'),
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
    part('tier1', (L, W, T), (0, 0, params['tier1_z']['v']), 0.100, 'plate', source='cad', note='первый ярус', tier=1)
    part('tier2', (L, W, T), (0, 0, params['tier2_z']['v']), 0.100, 'plate', source='cad', note='второй ярус', tier=2)
    for i, x in enumerate((-0.131, -0.04925, 0.04925, 0.131)):
        for j, side in enumerate((-1, 1)):
            part('standoff%d' % (2*i+j+1), (0.00635, 0.0055, 0.060), (x, side*0.035, z1+0.030),
                 0.005, 'metal', source='cad', note='стойка 4WD', tier=0)
    # первый ярус
    part('battery', (.073,.060,.020), (.0485,0,z1+.015), .170, 'power', onto='batteryPack',
         source='measured', note='съёмная батарея 73 × 60 × 20 мм', tier=1)
    part('bms', (.040,.060,.008), (.0485,0,z1+.029), .030, 'board', onto='batteryProtection', tier=1)
    part('lm2596', (.021,.043,.012), (-.048,0,z2+.006), .025, 'board', onto='powerConverter', tier=2)
    part('uno_shield', (.069,.053,.030), (-.0475,0,z1+.0199), .065, 'board', onto='actuatorController',
         source='ontology', note='Uno R3 с надетым Motor Shield; онтология: крепление к ярусу стойками (phy019, phy022)', tier=1)
    part('term_left', (.013,.029,.008), (0,.016,z1+.004), .010, 'misc', onto='terminalBlockLeft', tier=1)
    part('term_right', (.013,.029,.008), (0,-.016,z1+.004), .010, 'misc', onto='terminalBlockRight', tier=1)
    # моторы под первым ярусом
    wheels = []
    wb = params['wheelbase']['v']
    for name, x, side, onto, sigma in (('mlf', wb / 2, 1, 'motorFrontLeft', 1.0), ('mlr', -wb / 2, 1, 'motorRearLeft', 1.0),
                                       ('mrf', wb / 2, -1, 'motorFrontRight', -1.0), ('mrr', -wb / 2, -1, 'motorRearRight', -1.0)):
        y_w = side * track / 2.0
        y_m = side * (track / 2.0 - params['wheel_w']['v'] / 2.0 - 0.0025 - 0.028)
        part(name, (0.025, 0.056, 0.025), (x, y_m, wheel_r), 0.095, 'metal', onto=onto,
             source='assumed', note='Схема v6, JGA25-370B 12 В 280 об/мин с энкодером. Габариты оценочные', tier=0)
        wheels.append({'name': 'wheel_' + name[1:], 'motor': name, 'pos': [round(x, 5), round(y_w, 5), round(wheel_r, 5)],
                       'sigma': sigma, 'onto': onto, 'joint': 'wheel_' + name[1:], 'mass': 0.025})
    # второй ярус
    bx = 0.021
    bin_floor = z2 + params['bin_post_h']['v']
    part('reservoir', (0.096, 0.060, 0.050), (bx, 0, bin_floor + 0.025), 0.060, 'bin', onto='collectionBin',
         source='cad', note='Резервуар.m3d, дно с ушами шириной 80 мм', tier=2)
    for i, dx in enumerate((-0.043, 0.043)):
        for j, dy in enumerate((-0.035, 0.035)):
            h = params['bin_post_h']['v']
            part('bin_post_%d' % (2*i+j+1), (.0088, .00762, h), (bx+math.copysign(.0425,dx), dy, z2+h/2),
                 0.005, 'metal', source='cad', note='стойка резервуара', tier=2)
    part('yaw_plate', (0.034641, 0.08875, 0.005), (0.131, 0, z2+0.0025), 0.010, 'plate',
         source='cad', note='база.m3d', tier=2)
    part('pi', (0.085, 0.056, 0.020), (.057, 0, z2 + .0149), 0.045, 'board', onto='onboardComputer',
         source='ontology', note='Raspberry Pi 3 B+; онтология: второй ярус (phy165)', tier=2)
    part('pca9685', (.025, .062, .012), (-.098, 0, z2 + .0109), 0.015, 'board', onto='servoController',
         source='ontology', note='онтология: крепление к ярусу стойками (phy053)', tier=2)
    part('mpu6050', (.021,.016,.003), (-.008,-.015,z2+.0015), .005, 'sensor', onto='motionSensor6Axis', tier=2)
    part('rx_8bitdo', (.025,.015,.008), (-.008,.014,z2+.004), .010, 'misc', note='USB-приёмник пульта', tier=2)
    part('cam_far_body', (0.030, 0.060, 0.025), (0.134, 0, z1+0.0175), 0.050, 'camera',
         onto='farCamera', note='нижний ряд', tier=1)
    part('cam_mount', (0.041213, 0.034, 0.024427), (0.1376065, 0, 0.1182135), 0.010, 'metal',
         source='cad', note='Fixed_45.stl', tier=1)
    # The camera board is part of the holder envelope. The lens lies on its Ø9 hole.
    part('cam_near_body', (0.0016, 0.025, 0.024), (0.1415, 0, 0.122), 0.010, 'camera',
         onto='nearCamera', note='плата Raspberry Pi за наклонной пластиной', tier=1)

    radius = 0.00921
    length = params['jaw_len']['v']
    # Gap at tips = 2 (r (1 - cos a) + L sin a).
    angle = math.asin((params['jaw_open_max']['v']/2 - radius)/math.hypot(radius,length)) + math.atan2(radius,length)
    arm = {
        'base': {'pos': [params['arm_base_x']['v'], 0.0, round(z2, 5)], 'joint': 'base_yaw', 'axis': [0, 0, 1],
                 'range': [-math.pi, math.pi], 'servo': 'SG90 360', 'stall_nm': params['stall_sg90']['v'],
                 'range_note': '±180° для центрального резервуара'},
        'shoulder_h': params['shoulder_h']['v'],
        # Mesh interference starts above 177° at base_attach and below 20°
        # at the elbow (first_arm_gap5 against the gripper servo).
        'link1': {'len': params['link1']['v'], 'joint': 'lower_joint', 'axis': [0, 1, 0], 'range': [math.radians(-40), math.radians(137)], 'zero_deg': 40.0,
                  'servo': 'MG90S', 'stall_nm': params['stall_mg90s']['v'], 'servo_mass': 0.013, 'link_mass': 0.012},
        'link2': {'len': params['link2']['v'], 'joint': 'middle_joint', 'axis': [0, 1, 0], 'range': [0.0, math.radians(160)],
                  'servo': 'MG90S', 'stall_nm': params['stall_mg90s']['v'], 'servo_mass': 0.013, 'link_mass': 0.012},
        'gripper': {'offset_x': -0.01105, 'pivot_y': radius, 'angle_max': angle, 'jaw_len': params['jaw_len']['v'], 'open_max': params['jaw_open_max']['v'], 'servo': 'MG90S',
                    'stall_nm': params['stall_sg90']['v'], 'lever_m': params['gripper_lever']['v'],
                    'palm_mass': 0.010, 'servo_mass': 0.013, 'jaw_mass': 0.004},
        'mapping': {
            'base': 'скорость, °/с = (θ1 − стоп) · max_deg_s / 90; стоп = servo360.stop_deg',
            'lower': 'угол сустава, рад = (θ2 − 40°) · π/180; θ2 = 90° — звено вертикально',
            'middle': 'угол сустава, рад = (180° − θ3) · π/180',
            'gripper': 'команда θ4 пропорциональна углу двух встречных шестерён',
        },
        'poses': {
            'home': {'desc': 'Манипулятор сложен над платформой; захват закрыт', 'angles': [115, 10, 20, 0]},
            'grasp': {'desc': 'Захват раскрыт, находится у целевого объекта в зоне досягаемости', 'angles': [115, 100, 70, 180]},
            'carry': {'desc': 'Захват удерживает целевой объект над платформой', 'angles': [115, 45, 45, 60]},
            'place': {'desc': 'Захват находится над отверстием резервуара на борту', 'angles': [115, 50, 40, 60]},
        },
    }
    cameras = [
        {'name': 'cam_near', 'onto': 'nearCamera', 'pos': [0.15078, 0.0, 0.12017], 'pitch_deg': params['near_cam_pitch']['v'],
         'fovy_deg': params['near_cam_fovy']['v'], 'source': 'наклон — phy151; положение и поле зрения — допущения'},
        {'name': 'cam_far', 'onto': 'farCamera', 'pos': [0.150, 0.0, round(z1 + 0.0175, 5)], 'pitch_deg': 0.0,
         'fovy_deg': params['far_cam_fovy']['v'], 'source': 'положение и поле зрения — допущения'},
    ]
    sonars = [
        {'name': 'sonar_c', 'pos': [front, 0.0, 0.075], 'yaw_deg': 0.0, 'onto': 'ultrasonicCenter'},
        {'name': 'sonar_l', 'pos': [0.127, 0.040, 0.075], 'yaw_deg': 40.0, 'onto': 'ultrasonicLeft'},
        {'name': 'sonar_r', 'pos': [0.127, -0.040, 0.075], 'yaw_deg': -40.0, 'onto': 'ultrasonicRight'},
    ]
    geo = {
        'meta': {
            'frame': 'x — вперёд, y — влево, z — вверх; начало координат — центр колёсной базы на полу',
            'units': 'м, кг, рад',
            'sources': 'cad — сборка и чертёж 4WD, measured — обмеры, ontology — требование онтологии, assumed — допущение, derived — выведено, model — из robot_model.json',
            'decisions': '07.12.2026: шасси 4WD; сонары не установлены; измерение напряжения батареи не реализовано',
        },
        'shared': {'wheel_d': wheel_d, 'track': track, 'mass': P('chassis.mass'), 'mu_roll': P('chassis.mu_roll'),
                   'gear': P('motor.gear'), 'stop_deg': P('servo360.stop_deg'), 'slew_deg_s': P('servo.slew_deg_s'),
                   'servo360_max_deg_s': P('servo360.max_deg_s'), 'wheel_d_note': 'Ø72 мм по обмеру 4WD'},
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
    fixed += len(wheels) * (params['swing_mass']['v'] + params['shock_mass']['v'])
    mobile = sum(w['mass'] for w in wheels)
    a = arm
    arm_mass = 0.009 + a['link1']['servo_mass'] + a['link1']['link_mass'] + a['link2']['servo_mass'] + a['link2']['link_mass'] + \
        a['gripper']['palm_mass'] + a['gripper']['servo_mass'] + 2 * a['gripper']['jaw_mass']
    print('частей:', len(parts), '| колёс:', len(wheels), '| масса частей %.3f кг, колёс %.3f кг, манипулятора %.3f кг' % (fixed, mobile, arm_mass))
    print('сумма %.3f кг при chassis.mass %.3f кг → неучтённая масса (провода, крепёж) %.3f кг' % (fixed + mobile + arm_mass, P('chassis.mass'), P('chassis.mass') - fixed - mobile - arm_mass))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
