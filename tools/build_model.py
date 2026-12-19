# -*- coding: utf-8 -*-
"""Сборка модели робота (model/robot_model.json) из топологии HTML-схемы v6.

Слои:
  1. Топология «как нарисовано»: узлы, выводы, провода, символы шин
     (sources/robot_scheme_v6.topology.json, извлечено tools/extract_scheme.mjs).
  2. Семантический слой (этот файл): типы устройств, роли выводов, неявные
     соединения плат, параметры с указанием источника.
  3. Варианты: v6 (как собрано) и ont (целевая конфигурация по онтологии).

Проверка: каждый провод и каждый символ шины схемы присутствует в модели (1:1).
"""
import json, os, re, hashlib, datetime, collections

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOPO = os.path.join(ROOT, 'sources', 'robot_scheme_v6.topology.json')
OUT = os.path.join(ROOT, 'model', 'robot_model.json')
DIFF = os.path.join(ROOT, 'model', 'variant_diff.md')

# ---------------------------------------------------------------- устройства
DEVICES = {
    'bat':  dict(type='battery', model='EV1865-3S1P', onto='batteryPack'),
    'bms':  dict(type='bms', model='BMS 3S 40A', onto='batteryProtection'),
    'buck': dict(type='buck', model='LM2596', onto='powerConverter'),
    'uno':  dict(type='mcu', model='Arduino Uno R3', onto='actuatorController'),
    'drv':  dict(type='hbridge_dual', model='Motor Shield iArduino (L298P)', onto='motorDriver'),
    'tbl':  dict(type='terminal', model='WAGO 221-415', onto='terminalBlockLeft'),
    'tbr':  dict(type='terminal', model='WAGO 221-415', onto='terminalBlockRight'),
    'mlf':  dict(type='gearmotor', model='JGA25-370B', onto='motorFrontLeft', wheel='FL'),
    'mlr':  dict(type='gearmotor', model='JGA25-370B', onto='motorRearLeft', wheel='RL'),
    'mrf':  dict(type='gearmotor', model='JGA25-370B', onto='motorFrontRight', wheel='FR'),
    'mrr':  dict(type='gearmotor', model='JGA25-370B', onto='motorRearRight', wheel='RR'),
    'hcC':  dict(type='sonar', model='HC-SR04', onto='ultrasonicCenter', installed=False),
    'hcR':  dict(type='sonar', model='HC-SR04', onto='ultrasonicRight', installed=False),
    'hcL':  dict(type='sonar', model='HC-SR04', onto='ultrasonicLeft', installed=False),
    'mpu':  dict(type='imu', model='GY-521 (MPU-6050)', onto='motionSensor6Axis'),
    'pca':  dict(type='pwm_driver', model='PCA9685', onto='servoController'),
    'sv0':  dict(type='servo360', model='SG90 360', onto='servoBaseRotation', channel=11, joint='base'),
    'sv1':  dict(type='servo', model='MG90S', onto='servoLowerJoint', channel=4, joint='lower'),
    'sv2':  dict(type='servo', model='MG90S', onto='servoMiddleJoint', channel=8, joint='middle'),
    'sv3':  dict(type='servo', model='MG90S', onto='servoGripper', channel=6, joint='gripper'),
    'pi':   dict(type='computer', model='Raspberry Pi 3 B+', onto='onboardComputer'),
    'cam':  dict(type='camera_csi', model='Raspberry Pi Camera v2', onto='nearCamera'),
    'web':  dict(type='usb_device', model='A4Tech PK-835MJ', onto='farCamera'),
    'rx':   dict(type='usb_device', model='8BitDo Ultimate 2.4G', onto=None),
}

# Неявные соединения: выводы, которые на схеме разнесены, но электрически это одна точка.
ALIASES = [
    (('bms', 't', 'B+'), ('bms', 'b', 'P+'), 'в BMS 3S с общим портом B+ и P+ соединены'),
    (('bms', 'b', 'P−'), ('buck', 'r', 'OUT−'), 'P− BMS — «звезда» общей земли: все символы ⏚ сходятся сюда'),
    (('buck', 'r', 'OUT+'), ('pca', 'l', 'VCC'), 'символ «+5V» на схеме — шина 5,1 В от LM2596'),
    (('tbl', 'l', '+ вход'), ('tbl', 'r', '+ перед'), 'колодка: вход и выходы соединены внутри'),
    (('tbl', 'l', '+ вход'), ('tbl', 'r', '+ зад'), 'колодка: вход и выходы соединены внутри'),
    (('tbl', 'l', '− вход'), ('tbl', 'r', '− перед'), 'колодка: вход и выходы соединены внутри'),
    (('tbl', 'l', '− вход'), ('tbl', 'r', '− зад'), 'колодка: вход и выходы соединены внутри'),
    (('tbr', 'l', '+ вход'), ('tbr', 'r', '+ перед'), 'колодка: вход и выходы соединены внутри'),
    (('tbr', 'l', '+ вход'), ('tbr', 'r', '+ зад'), 'колодка: вход и выходы соединены внутри'),
    (('tbr', 'l', '− вход'), ('tbr', 'r', '− перед'), 'колодка: вход и выходы соединены внутри'),
    (('tbr', 'l', '− вход'), ('tbr', 'r', '− зад'), 'колодка: вход и выходы соединены внутри'),
    (('uno', 'b', '5V'), ('uno', 'l', '5V'), 'вывод 5V и контакт 5V разъёма ICSP — одна линия'),
    (('uno', 'b', 'GND'), ('uno', 'l', 'GND (1)'), 'земля ICSP = земля платы'),
    (('uno', 'l', 'A4 / SDA'), ('uno', 'r', 'SDA (=A4)'), 'SDA у D13 — та же линия, что A4'),
    (('uno', 'l', 'A5 / SCL'), ('uno', 'r', 'SCL (=A5)'), 'SCL у D13 — та же линия, что A5'),
    (('uno', 'l', '5V'), ('drv', 'l', 'V · 5 В (G-V-S)'), 'шилд надет на Uno: ряд V = 5 В Uno'),
    (('pca', 'l', 'V+'), ('pca', 'l', 'V+ клемма +'), 'гребёнка V+ и клемма V+ — одна шина'),
    (('pca', 'r', 'V+ '), ('pca', 'l', 'V+ клемма +'), 'выход цепочки V+ — та же шина'),
    (('pca', 'r', 'GND '), ('pca', 'l', 'GND'), 'выход цепочки GND — та же шина'),
    (('pca', 'r', 'VCC '), ('pca', 'l', 'VCC'), 'выход цепочки VCC — та же шина'),
    (('pca', 'r', 'SDA '), ('pca', 'l', 'SDA'), 'выход цепочки SDA — та же шина'),
    (('pca', 'r', 'SCL '), ('pca', 'l', 'SCL'), 'выход цепочки SCL — та же шина'),
    (('pca', 'r', 'OE '), ('pca', 'l', 'OE'), 'выход цепочки OE — та же шина'),
]
for _ch in range(16):
    ALIASES.append((('pca', 'b', 'V+·%d' % _ch), ('pca', 'l', 'V+ клемма +'), 'питание канала CH%d' % _ch))
    ALIASES.append((('pca', 'b', 'GND·%d' % _ch), ('pca', 'l', 'GND'), 'земля канала CH%d' % _ch))

FLAG_NAMES = {'gnd': 'GND', 'v5': '5V1', 'v5s': '5VU', 'v33': '3V3_PI'}

NET_NAMES = {
    'bms|b|P+': 'VBUS', 'bat|b|−': 'VBATN',
    'drv|r|M1+': 'M1P', 'drv|r|M1−': 'M1N', 'drv|r|M2+': 'M2P', 'drv|r|M2−': 'M2N',
    'uno|l|A4 / SDA': 'SDA', 'uno|l|A5 / SCL': 'SCL',
    'uno|r|D4': 'UNO_D4_H2_DIR_M2', 'uno|r|D5 ~': 'UNO_D5_E2_PWM_M2',
    'uno|r|D6 ~': 'UNO_D6_E1_PWM_M1', 'uno|r|D7': 'UNO_D7_H1_DIR_M1',
    'mlf|t|A': 'ENC_FL_A', 'mlf|t|B': 'ENC_FL_B', 'mrf|t|A': 'ENC_FR_A', 'mrf|t|B': 'ENC_FR_B',
    'mlr|t|A': 'ENC_RL_A', 'mlr|t|B': 'ENC_RL_B', 'mrr|t|A': 'ENC_RR_A', 'mrr|t|B': 'ENC_RR_B',
    'uno|r|D8': 'SONAR_C_TRIG', 'uno|r|D9 ~': 'SONAR_C_ECHO', 'uno|r|D11 ~ MOSI': 'SONAR_R_ECHO',
    'pi|b|USB1': 'USB_PI_UNO', 'pi|b|USB2': 'USB_PI_WEBCAM', 'pi|b|USB3': 'USB_PI_RX',
    'cam|b|CSI': 'CSI_CAM',
}

# ---------------------------------------------------------------- параметры
# source: scheme — из HTML-схемы v6; ontology — из требований онтологии;
#         assumed — допущение, требует подтверждения измерением или даташитом.
PARAMS = {
    'battery.cells':        dict(v=3, u='шт', source='scheme', note='3S'),
    'battery.capacity_ah':  dict(v=3.4, u='А·ч', source='scheme'),
    'battery.v_nom':        dict(v=11.1, u='В', source='scheme'),
    'battery.v_full':       dict(v=12.6, u='В', source='scheme'),
    'battery.v_min':        dict(v=9.0, u='В', source='ontology', note='phy042: защита отключает нагрузку при 9,0 В'),
    'battery.r_int':        dict(v=0.18, u='Ом', source='assumed', note='3 банки 18650 по ~60 мОм; уточнить измерением'),
    'bms.r_on':             dict(v=0.02, u='Ом', source='assumed', note='схема: «единицы…десятки мОм»'),
    'buck.v_out':           dict(v=5.1, u='В', source='scheme'),
    'buck.i_limit':         dict(v=3.0, u='А', source='scheme', note='предел модуля LM2596'),
    'buck.eta':             dict(v=0.85, u='', source='scheme'),
    'buck.i_q':             dict(v=0.005, u='А', source='assumed', note='ток покоя LM2596'),
    'buck.r_out':           dict(v=0.03, u='Ом', source='assumed'),
    'buck.r_th':            dict(v=25.0, u='°C/Вт', source='assumed', note='перегрев кристалла без радиатора'),
    'buck.c_th':            dict(v=8.0, u='Дж/°C', source='assumed'),
    'hbridge.v_ce0':        dict(v=1.1, u='В', source='assumed', note='L298P: V_CE(sat) ≈ 1,4 В при 1 А'),
    'hbridge.r_ce':         dict(v=0.3, u='Ом', source='assumed'),
    'hbridge.v_f':          dict(v=1.3, u='В', source='assumed', note='спадающий диод L298P ≈ 1,3 В при 1 А'),
    'hbridge.i_k':          dict(v=0.05, u='А', source='assumed', note='масштаб сглаживания диода'),
    'hbridge.i_ch_max':     dict(v=2.0, u='А', source='scheme'),
    'hbridge.r_th':         dict(v=20.0, u='°C/Вт', source='assumed', note='с небольшим радиатором'),
    'hbridge.c_th':         dict(v=25.0, u='Дж/°C', source='assumed'),
    'motor.r':              dict(v=12.0, u='Ом', source='assumed', note='из условия «ток до 1,0 А при 12 В» (phy105)'),
    'motor.l':              dict(v=0.002, u='Гн', source='assumed'),
    'motor.k_e':            dict(v=0.0181, u='В·с/рад', source='derived', note='из 280 об/мин на выходе при 21,3:1 и 12 В'),
    'motor.j':              dict(v=1.0e-6, u='кг·м²', source='assumed', note='ротор 370-го мотора'),
    'motor.b':              dict(v=1.74e-6, u='Н·м·с/рад', source='derived', note='из тока холостого хода 60 мА'),
    'motor.i_noload':       dict(v=0.06, u='А', source='assumed'),
    'motor.gear':           dict(v=21.3, u='', source='scheme'),
    'motor.ppr':            dict(v=11, u='имп/об', source='scheme', note='на валу мотора, канал A'),
    'motor.i_max':          dict(v=1.0, u='А', source='ontology', note='phy105: ток до 1,0 А'),
    'motor.r_th':           dict(v=30.0, u='°C/Вт', source='assumed'),
    'motor.c_th':           dict(v=15.0, u='Дж/°C', source='assumed'),
    'wheel.d':              dict(v=0.072, u='м', source='measured', note='обмер 4WD'),
    'chassis.track':        dict(v=0.180, u='м', source='cad', note='4WD, расстояние между центрами шин по чертежу'),
    'chassis.wheels':       dict(v=4, u='шт', source='decision', note='07.12.2026: шасси 4WD, четыре приводных колеса'),
    'chassis.mass':         dict(v=2.0, u='кг', source='assumed'),
    'chassis.mu_roll':      dict(v=0.02, u='', source='assumed'),
    'servo.pulse_min_ms':   dict(v=0.5, u='мс', source='scheme'),
    'servo.pulse_max_ms':   dict(v=2.5, u='мс', source='scheme'),
    'servo.period_ms':      dict(v=20.0, u='мс', source='scheme'),
    'servo.i_idle':         dict(v=0.01, u='А', source='assumed'),
    'servo.i_run':          dict(v=0.20, u='А', source='scheme', note='типичный режим, 0,8 А на 4 серво'),
    'servo.i_stall':        dict(v=0.70, u='А', source='scheme', note='пиковый режим, 2,8 А на 4 серво'),
    'servo.slew_deg_s':     dict(v=600.0, u='°/с', source='assumed', note='SG90: 60° за 0,1 с'),
    'servo.tau_s':          dict(v=0.05, u='с', source='assumed'),
    'servo.deadband_deg':   dict(v=1.0, u='°', source='assumed'),
    'servo360.stop_deg':    dict(v=115.0, u='°', source='decision', note='07.12.2026: владелец подтвердил 115; в схеме v6 есть противоречие с «90 = стоп»'),
    'servo360.max_deg_s':   dict(v=90.0, u='°/с', source='assumed'),
    'pca9685.prescale':     dict(v=121, u='', source='scheme'),
    'pca9685.addr':         dict(v=0x40, u='', source='scheme'),
    'pca9685.i_logic':      dict(v=0.05, u='А', source='scheme'),
    'mpu6050.addr':         dict(v=0x68, u='', source='scheme'),
    'mpu6050.i':            dict(v=0.004, u='А', source='scheme'),
    'ads1115.addr':         dict(v=0x48, u='', source='ontology', note='phy186'),
    'ads1115.i':            dict(v=0.001, u='А', source='assumed'),
    'pot.r':                dict(v=10000.0, u='Ом', source='assumed'),
    'pi.i_typ':             dict(v=0.8, u='А', source='scheme'),
    'pi.i_peak':            dict(v=2.5, u='А', source='scheme'),
    'pi.r_in':              dict(v=0.15, u='Ом', source='assumed', note='кабель micro-USB и предохранитель 2,5 А'),
    'uno.i':                dict(v=0.09, u='А', source='scheme', note='Uno вместе с энкодерами 0,15 А'),
    'encoder.i':            dict(v=0.015, u='А', source='scheme', note='4 энкодера ≈ 40–80 мА'),
    'usb.cable_r':          dict(v=0.20, u='Ом', source='assumed'),
    'uno.polyfuse_r':       dict(v=0.30, u='Ом', source='assumed', note='предохранитель USB 0,5 А'),
    'webcam.i':             dict(v=0.15, u='А', source='scheme'),
    'rx.i':                 dict(v=0.03, u='А', source='scheme'),
    'cap.pca_vplus':        dict(v=470e-6, u='Ф', source='ontology', note='phy052: 470–1000 мкФ'),
    'cap.esr':              dict(v=0.10, u='Ом', source='assumed'),
    'fuse.i_nom':           dict(v=5.0, u='А', source='ontology', note='phy172'),
    'fuse.r':               dict(v=0.03, u='Ом', source='assumed'),
    'fuse.i2t':             dict(v=40.0, u='А²·с', source='assumed', note='плавкий предохранитель 5 А, медленный'),
    'switch.r_on':          dict(v=0.01, u='Ом', source='assumed'),
    'pid.kp':               dict(v=6.0, u='', source='assumed', note='единицы: отсчёты ШИМ на % ошибки; заменить коэффициентами прошивки'),
    'pid.ki':               dict(v=60.0, u='1/с', source='assumed'),
    'pid.kd':               dict(v=0.1, u='с', source='assumed'),
    'pid.dt':               dict(v=0.020, u='с', source='scheme'),
    'pid.out_max':          dict(v=255.0, u='', source='scheme'),
    'watchdog_ms':          dict(v=300.0, u='мс', source='scheme'),
    'v_max':                dict(v=0.968, u='м/с', source='derived', note='280 об/мин при D = 66 мм'),
    'protocol.baud':        dict(v=115200, u='бод', source='scheme'),
    'protocol.cmd_bytes':   dict(v=9, u='байт', source='scheme'),
    'protocol.crc_poly':    dict(v=0x07, u='', source='assumed', note='CRC-8/ATM; уточнить по прошивке'),
    'protocol.link_delay_ms': dict(v=2.0, u='мс', source='scheme', note='опрос USB 1 мс + передача кадра'),
    'ambient.c':            dict(v=25.0, u='°C', source='assumed'),
    'pot.base_half_range_deg': dict(v=135.0, u='°', source='assumed', note='диапазон потенциометра поворотного основания ±135°; в MuJoCo механический предел ±180°'),
}

# ---------------------------------------------------------------- вариант ont
ONT = {
    'title': 'Целевая конфигурация по требованиям онтологии',
    'moves': {
        'buck|r|OUT+': '5V1_CTRL', 'pi|t|µUSB 5V': '5V1_CTRL',
        'pca|l|V+ клемма +': '5V1_SERVO', 'pca|l|V+': '5V1_SERVO', 'pca|r|V+ ': '5V1_SERVO',
        'pca|b|V+·11': '5V1_SERVO', 'pca|b|V+·4': '5V1_SERVO', 'pca|b|V+·8': '5V1_SERVO', 'pca|b|V+·6': '5V1_SERVO',
        'pca|l|VCC': '5V1_SENS', 'pca|r|VCC ': '5V1_SENS', 'mpu|r|VCC': '5V1_SENS', 'hcC|l|VCC': '5V1_SENS', 'hcR|l|VCC': '5V1_SENS',
        'mlf|t|VCC': '5V1_SENS', 'mlr|t|VCC': '5V1_SENS', 'mrf|t|VCC': '5V1_SENS', 'mrr|t|VCC': '5V1_SENS',
        'drv|r|Vin+': 'VMOT_SW',
    },
    'add': {
        'buck_servo': dict(type='buck', model='LM2596', onto='powerConverter',
                           pins={'IN+': 'VBUS', 'IN−': 'GND', 'OUT+': '5V1_SERVO', 'OUT−': 'GND'}, req=['phy167']),
        'buck_sens': dict(type='buck', model='LM2596', onto='powerConverter',
                          pins={'IN+': 'VBUS', 'IN−': 'GND', 'OUT+': '5V1_SENS', 'OUT−': 'GND'}, req=['phy166']),
        'fuse_mot': dict(type='fuse', model='Плавкий предохранитель 5 А', onto=None,
                         pins={'A': 'VBUS', 'B': 'VMOT_F'}, req=['phy172']),
        'sw_mot': dict(type='switch', model='Выключатель линии двигателей', onto=None,
                       pins={'A': 'VMOT_F', 'B': 'VMOT_SW'}, req=['phy170']),
        'ads1115': dict(type='adc_i2c', model='ADS1115', onto='feedbackAdc',
                        pins={'VDD': '5V1_SENS', 'GND': 'GND', 'SDA': 'SDA', 'SCL': 'SCL',
                              'AIN0': 'FB_BASE', 'AIN1': 'FB_LOWER', 'AIN2': 'FB_MIDDLE', 'AIN3': 'FB_GRIPPER'},
                        req=['phy185', 'phy186', 'phy189']),
        'pot_base': dict(type='pot', model='Потенциометр', onto='positionSensorBase',
                         pins={'VDD': '5V1_SENS', 'GND': 'GND', 'WIPER': 'FB_BASE'}, req=['phy181', 'phy187']),
        'pot_lower': dict(type='pot', model='Потенциометр', onto='positionSensorLowerJoint',
                          pins={'VDD': '5V1_SENS', 'GND': 'GND', 'WIPER': 'FB_LOWER'}, req=['phy182', 'phy187']),
        'pot_middle': dict(type='pot', model='Потенциометр', onto='positionSensorMiddleJoint',
                           pins={'VDD': '5V1_SENS', 'GND': 'GND', 'WIPER': 'FB_MIDDLE'}, req=['phy183', 'phy187']),
        'pot_gripper': dict(type='pot', model='Потенциометр', onto='positionSensorGripper',
                            pins={'VDD': '5V1_SENS', 'GND': 'GND', 'WIPER': 'FB_GRIPPER'}, req=['phy184', 'phy187']),
    },
    'notes': [
        'Три линии 5,1 В: электроника управления (Pi), сервоприводы (PCA9685 V+), датчики (PCA9685 VCC, MPU-6050, энкодеры).',
        'Предохранитель 5 А и выключатель на линии двигателей.',
        'Обратная связь манипулятора: ADS1115 (I2C 0x48) и четыре потенциометра.',
        'Не реализовано: измерение напряжения батареи (phy006, phy018) — свободного аналогового входа нет; выводы сонаров (phy078/084/090) в онтологии не заданы.',
    ],
}


for _ch in range(16):
    ONT['moves']['pca|b|V+·%d' % _ch] = '5V1_SERVO'
for _sv in range(4):
    ONT['moves']['sv%d|t|V+' % _sv] = '5V1_SERVO'


class UF:
    def __init__(self):
        self.p = {}

    def find(self, x):
        self.p.setdefault(x, x)
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def key(t):
    return '|'.join(t)


def pin_role(name):
    n = name.strip()
    if n.startswith('GND') or n in ('OUT−', 'IN−', 'B−', 'P−', '−', 'Vin−', 'M1−', 'M2−', 'V+ клемма −',
                                    'G · GND (G-V-S)', '6 · GND', 'GND лог.', '− вход', '− перед', '− зад'):
        return 'gnd'
    if n.startswith('USB') or n in ('CSI', 'HDMI', 'Audio', 'DSI', 'LAN', 'SD', 'Wi-Fi', 'USB-B'):
        return 'port'
    if n in ('VCC', 'V+', 'V+ клемма +', 'µUSB 5V', 'IN+', '2 · 5V', '4 · 5V', 'VIN', 'DC 7–12 В',
             '3V3', 'IOREF', '3V3 · 1', '3V3 · 17', 'M+'):
        return 'power_in'
    if n in ('OUT+', 'M1+', 'M2+', 'V', 'V · 5 В (G-V-S)', '5V', '+'):
        return 'power_out'
    if n in ('+ вход', '+ перед', '+ зад', 'B+', 'P+'):
        return 'pass'
    if n in ('B1', 'B2', 'B−', 'P−'):
        return 'sense'
    return 'signal'


def build_base(topo):
    N, W, F = topo['N'], topo['W'], topo['F']
    uf = UF()
    for w in W:
        uf.union(key(w['a']), key(w['b']))
    for f in F:
        uf.union(f['k'], 'NET:' + f['net'])
    for a, b, _ in ALIASES:
        uf.union(key(a), key(b))
    classes = collections.defaultdict(list)
    for k in list(uf.p):
        classes[uf.find(k)].append(k)
    nets = {}
    for members in classes.values():
        pins = [k for k in members if not k.startswith('NET:')]
        flags = [k[4:] for k in members if k.startswith('NET:')]
        name = FLAG_NAMES[flags[0]] if flags else None
        if name is None:
            for p in sorted(pins):
                if p in NET_NAMES:
                    name = NET_NAMES[p]
                    break
        if name is None:
            p = sorted(pins)[0].split('|')
            name = 'N_%s_%s' % (p[0], re.sub(r'[^A-Za-z0-9]+', '_', p[2].strip()).strip('_'))
        nets.setdefault(name, set()).update(pins)
    return nets, uf


def variant_nets(base, moves, add):
    nets = {k: set(v) for k, v in base.items()}
    for pin, new in moves.items():
        for pins in nets.values():
            pins.discard(pin)
        nets.setdefault(new, set()).add(pin)
    nets = {k: v for k, v in nets.items() if v}
    for dev, spec in add.items():
        for pin, net in spec['pins'].items():
            nets.setdefault(net, set()).add('%s|x|%s' % (dev, pin))
    return nets


def net_index(nets):
    return {p: n for n, pins in nets.items() for p in pins}


def check_1to1(topo, nets, label):
    idx = net_index(nets)
    problems = []
    for w in topo['W']:
        a, b = key(w['a']), key(w['b'])
        if a not in idx or b not in idx:
            problems.append('провод вне модели: %s — %s' % (a, b))
        elif idx[a] != idx[b]:
            problems.append('провод разорван: %s (%s) — %s (%s)' % (a, idx[a], b, idx[b]))
    for f in topo['F']:
        want = FLAG_NAMES[f['net']]
        if idx.get(f['k']) != want:
            problems.append('символ шины не на своей шине: %s → %s, в модели %s' % (f['k'], want, idx.get(f['k'])))
    return problems


ADDED_ROLES = {'IN+': 'power_in', 'IN−': 'gnd', 'OUT+': 'power_out', 'OUT−': 'gnd', 'A': 'pass', 'B': 'pass',
                'VDD': 'power_in', 'GND': 'gnd', 'SDA': 'signal', 'SCL': 'signal', 'WIPER': 'signal',
                'AIN0': 'signal', 'AIN1': 'signal', 'AIN2': 'signal', 'AIN3': 'signal'}


def role_of(pin):
    parts = pin.split('|')
    return ADDED_ROLES.get(parts[2]) if parts[1] == 'x' else pin_role(parts[2])


def check_sources(nets, uf):
    """В каждой цепи (кроме земли) не больше одного источника питания и нет «висячих» потребителей."""
    problems = []
    for name, pins in sorted(nets.items()):
        if name == 'GND':
            continue
        roles = {p: role_of(p) for p in pins}
        roots = sorted({uf.find(p) for p in pins if roles[p] == 'power_out'})
        if len(roots) > 1:
            problems.append('цепь %s: несколько источников питания (%s)' % (name, [p for p in pins if roles[p] == 'power_out']))
        if any(r == 'power_in' for r in roles.values()) and not roots and not any(r == 'pass' for r in roles.values()):
            problems.append('цепь %s: потребители без источника' % name)
    return problems


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    with open(TOPO, encoding='utf-8') as f:
        topo = json.load(f)
    base, uf = build_base(topo)
    v6 = {k: sorted(v) for k, v in base.items()}
    ont = {k: sorted(v) for k, v in variant_nets(base, ONT['moves'], ONT['add']).items()}
    devices = {k: dict(v) for k, v in DEVICES.items()}
    for k, v in ONT['add'].items():
        devices[k] = dict(type=v['type'], model=v['model'], onto=v['onto'], added_in='ont', req=v.get('req', []))
    problems = check_1to1(topo, base, 'v6')
    for name, nets in (('v6', base), ('ont', variant_nets(base, ONT['moves'], ONT['add']))):
        problems += ['%s: %s' % (name, p) for p in check_sources(nets, uf)]
    model = {
        'meta': {
            'generated': datetime.datetime.now().isoformat(timespec='seconds'),
            'decisions': [
                {'date': '2026-12-07', 'topic': 'напряжение батареи', 'decision': 'оставить как есть; измерение не реализовано'},
                {'date': '2026-12-07', 'topic': 'сонары', 'decision': 'пока не трогать; в модели не установлены'},
                {'date': '2026-12-07', 'topic': 'шасси', 'decision': '4WD, четыре приводных колеса'},
                {'date': '2026-12-07', 'topic': 'стоп SG90 360', 'decision': '115'},
                {'date': '2026-12-07', 'topic': 'наклон цели при переносе',
                 'decision': 'оставить как есть; кистевой сустав не добавлять, резервуар на втором ярусе'},
            ],
            'scheme_html': 'sources/robot_scheme_ver_6.html',
            'topology': 'sources/robot_scheme_v6.topology.json',
            'ontology': 'sources/ontology_copy.ttl',
            'sha256': {'topology': sha256(TOPO)},
            'nodes': len(topo['N']), 'wires': len(topo['W']), 'net_flags': len(topo['F']),
        },
        'params': PARAMS,
        'devices': devices,
        'pin_roles': {key([n, s, p]): pin_role(p) for n, node in topo['N'].items() for s, pins in node['p'].items() for p in pins},
        'nets': {'v6': v6, 'ont': ont},
        'variants': {
            'v6': {'title': 'Схема v6, как собрано', 'devices': sorted(DEVICES), 'notes': [
                'Один LM2596 на 5,1 В: Pi, PCA9685 V+ (серво), PCA9685 VCC, MPU-6050.',
                'Энкодеры питаются от 5 В Uno через ряды G-V-S шилда.',
                'Предохранителей и выключателя линии двигателей нет.',
                'Обратной связи манипулятора нет.',
            ]},
            'ont': {'title': ONT['title'], 'devices': sorted(list(DEVICES) + list(ONT['add'])), 'notes': ONT['notes']},
        },
        'aliases': [{'a': key(a), 'b': key(b), 'why': why} for a, b, why in ALIASES],
        'validation': {'problems': problems},
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'w', encoding='utf-8') as f:
        json.dump(model, f, ensure_ascii=False, indent=1)
    # отчёт о различиях
    lines = ['# Различия вариантов модели', '',
             'База: топология схемы v6 (%d узлов, %d проводов, %d символов шин).' % (len(topo['N']), len(topo['W']), len(topo['F'])), '']
    lines.append('## Цепи')
    lines.append('| Цепь | v6 | ont |')
    lines.append('|---|---|---|')
    for name in sorted(set(v6) | set(ont)):
        a, b = v6.get(name), ont.get(name)
        lines.append('| %s | %s | %s |' % (name, ', '.join(a) if a else '—', ', '.join(b) if b else '—'))
    lines += ['', '## Добавленные устройства (только ont)', '']
    for k, v in ONT['add'].items():
        lines.append('- **%s** (%s): %s; требования: %s' % (k, v['model'], ', '.join('%s=%s' % kv for kv in v['pins'].items()), ', '.join(v.get('req', []))))
    lines += ['', '## Перенесённые выводы', '']
    for pin, net in ONT['moves'].items():
        lines.append('- %s: %s → %s' % (pin, net_index(base).get(pin), net))
    with open(DIFF, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('цепей v6:', len(v6), '| цепей ont:', len(ont), '| устройств:', len(devices))
    for name, nets in (('v6', v6), ('ont', ont)):
        print(' ', name, 'крупнейшие цепи:', sorted(((len(v), k) for k, v in nets.items()), reverse=True)[:6])
    print('проблемы проверки:', problems if problems else 'нет')
    return 1 if problems else 0


if __name__ == '__main__':
    raise SystemExit(main())
