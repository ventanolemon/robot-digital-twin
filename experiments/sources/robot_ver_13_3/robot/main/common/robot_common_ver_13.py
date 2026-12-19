#!/usr/bin/env python3
"""
robot_common_ver_13.py — ОБЩИЕ ИНТЕРФЕЙСЫ комплекса версии 13 (что нового — комментарий «ВЕРСИЯ 13» ниже LIMITS).
Комплекс 13 + АЦП (2026-11-30): прошивка Uno robot_uno_usb_ver_10 — добавлен кадр 0x5F с данными
  внешнего АЦП ADS1115 (шина Уны A4/A5, адрес 0x48, включён каскадно через разъём PCA9685).
  Link: fw10, ads_raw, ads_ok, ads_mux, ads_gain, ads_volts (вольты по ADS_GAIN_FS),
  set_ads(mux, gain) — вход/усиление (параметры 17/18, не в EEPROM). RobotState: ads_raw, ads_ok.
  Остальное без изменений: старые программы кадр 0x5F просто не разбирают.
Комплекс 13_1 (2026-11-19): прошивка та же (Uno ver_8); камера ближнего обзора — vision/near_camera_ver_13.py.

Версия 12 (2026-11-13): прошивка Uno robot_uno_usb_ver_7 — новый регулятор скорости колёс.
  • Регулятор: упреждение по замеру (старт и наклон каждого борта) + ПИ(Д) с защитой от
    накопления интеграла. Без подтверждения от энкодеров борт НЕ выключается, а едет без
    обратной связи (как с выключенным регулятором); причина — в байте 21 кадра 0x5B.
  • Настройки ходовой хранятся в EEPROM Uno (пишет pid_diag_ver_13.py). Новые параметры 0xA6:
    start_l/start_r (9/10), slope_l/slope_r (11/12), enc_mask (13), действие 14 (1 — записать
    в EEPROM, 2 — стереть, 3 — перечитать), 0 — запрос кадра настроек 0x5D (30 байт).
  • Link: fw7, fb_l/fb_r (0 — регулятор работает, 1 — энкодеры молчат, 2 — считают не в ту
    сторону), cfg_eeprom, uno_cfg (словарь из кадра 0x5D), request_config(), send_raw_param().
  • apply_pid(link, calib): шлёт на Uno только то, что есть в calib/pid.json (а не значения по
    умолчанию, как в версии 11 — они затирали замер из EEPROM), читает настройки Uno и
    возвращает полный словарь параметров (max_tps — с Uno).

Ниже — описание версии 11.

Версия 11 (2026-11-13): прошивка Uno robot_uno_usb_ver_6 — все 4 энкодера.
Версия 11 (2026-11-13): прошивка Uno robot_uno_usb_ver_6 — все 4 энкодера.
  • Кадр 0x5B (23 байта) прежний: в enc/spd — среднее по исправным колёсам борта.
  • Новый кадр колёс 0x5C (19 байт) сразу после 0x5B: cntFL, cntFR, cntRL, cntRR, tpsFL..tpsRR
    (int16, старшим вперёд), байт исправности (биты 0..3 — энкодер колеса неисправен,
    4 — REAR_B, 5 — сонары установлены, 6 — левый сонар есть), CRC8.
  • Link: wheels_ok, wheel_cnt[4] (без переполнения), wheel_tps[4], wheel_bad[4], rear_b,
    sonars_on, left_sonar. RobotState: sonars_on (False — сонаров нет, авто-режим не запускать).
  • После опознания кадра 0x5B кадры 0x5A больше не ищутся (защита от ложного кадра внутри 0x5C).

Ниже — описание версии 10.

Версия 10 (2026-11-13):
  • Ходовая: 4 колеса, моторы JGA25-370B с энкодерами. Прошивка Uno robot_uno_usb_ver_5:
      ПИД скорости бортов на Uno. Команда 0xA5 та же (9 байт), но vL/vR теперь — ЖЕЛАЕМАЯ
      СКОРОСТЬ (% от MAX_TPS), а не ШИМ. Бит 0 флагов = 1 — ПИД выключен (как раньше: % = ШИМ).
      Новый кадр параметров 0xA6 (5 байт): номер, int16 — коэффициенты ПИД без перепрошивки.
      Телеметрия 23 байта, заголовок 0x5B: сонары, gz, счётчики энкодеров, скорости, ШИМ,
      статус, режим. Link понимает и старые кадры (11 и 7 байт, заголовок 0x5A).
  • RobotState: enc_ok, enc_l/enc_r (импульсы, без переполнения), spd_l/spd_r (имп/с),
    pwm_l/pwm_r (%), pid_on, imu_ok.
  • Odom: путь — по энкодерам (calib/motion.json: m_per_tick, track_m), курс — по MPU-6050,
    а если его нет — по разности энкодеров.
  • Зрение: две камеры (Pi Camera — вблизи, веб-камера — вдаль). Договор для
    команды зрения — в vision_api_ver_13.py. Perception: tubes (вблизи, точно), far (вдаль).
  • legacy_pct(): авто-режим (nav/grasp) писался под старые проценты ШИМ; здесь они
    переводятся в проценты скорости новой ходовой, чтобы робот ехал с теми же м/с.

Ниже — описание версии 9.

robot_common_ver_9 — ОБЩИЕ ИНТЕРФЕЙСЫ авто-режима версии 9 («Pi Camera + 3 сонара»).

Версия 9 (2026-11-06) = версия 7 + три дальномера HC-SR04:
  • Прошивка Uno robot_uno_usb_ver_4: телеметрия 11 байт
      0x5A, dC(2), dL(2), dR(2), gz(2), статус, CRC8   (dX — см; 999 — эха нет; 0 — датчик не отвечает).
    Link понимает и старый кадр версии 2/ver_3 (7 байт): тогда боковых сонаров нет (999).
  • RobotState: dist_cm (прямо), dist_l_cm, dist_r_cm, sonars3 (пришёл кадр ver_4).
  • Порт Uno ищется сначала в /dev/serial/by-id/ (ttyACM0/1 меняются местами).
  • Ближняя камера одна — Pi Camera (цвет + положение по полу).

Ниже — описание версии 7 (без изменений).


Этот файл — «договор» между частями программы. Его импортируют все модули:
  robot_main_ver_13.py   — главная программа (ручной режим из версии 4 + авто-режим)
  auto_mode_ver_13.py    — конечный автомат авто-режима ПОИСК/ОБЪЕЗД → ЦЕЛЬ → ПОДЪЕЗД → ЗАХВАТ → ПРОВЕРКА
  near_camera_*         — камера ближнего обзора Pi Camera v2 (съёмка, калибровка пола)
  nav_*                 — езда по аудитории и объезд препятствий
  grasp_*               — поиск цветных трубочек и захват

Железо (проверено пользователем 2026-10-31): robot_main_версия_4.py + robot_uno_usb_версия_2.ino.
  Прошивка Uno ВЕРСИИ 2: кадр команды 0xA5 (9 байт), телеметрия 0x5A (7 байт), 20 Гц.
  В ней НЕТ параметров ходовой (кадра 0xA6), НЕТ плавного разгона: скорость −100…100 сразу
  превращается в ШИМ. Дальномер HC-SR04 включён ВСЕГДА: ближе 15 см Uno не пускает вперёд
  (бит ST_OBSTACLE), назад и разворот — можно. Watchdog 300 мс.

СИСТЕМА КООРДИНАТ «робот» (одна на всех модулях):
  начало — точка на полу под ЦЕНТРОМ ПОВОРОТА робота (середина колёсной базы);
  x — вправо, y — вверх, z — вперёд; метры.
  Пеленг (bearing): 0° — прямо, + — вправо.  Курс odom.th: + — поворот вправо (по часовой сверху).
  Угол оси трубки φ: 0° — трубка лежит вдоль направления робота, 90° — поперёк; отсчёт от z к x;
  ось без направления → φ в диапазоне −90…90°.
"""
import math
import struct
import time
from dataclasses import dataclass, field
from typing import List, Optional, Protocol, Tuple

VERSION = 13
RELEASE = '13_3'

# ============================ ЖЕЛЕЗО ============================
LOOP_HZ = 20                      # частота команд на Uno (watchdog 300 мс)
CMD_START, TLM_START, BAUD = 0xA5, 0x5A, 115200
ST_NO_CMD, ST_OBSTACLE, ST_BAD_CRC = 0x01, 0x02, 0x04
ST_OBST_L, ST_OBST_R, ST_SONAR_ERR = 0x08, 0x10, 0x20     # ver_4: сбоку близко / датчик не отвечает
ST_IMU_ERR, ST_STALL = 0x40, 0x80  # ver_5: MPU-6050 не отвечает / ver_7: борт едет без обратной связи (ver_5/6: выключен)
TLM_START_V5, TLM_LEN_V5 = 0x5B, 23   # ver_5: телеметрия с энкодерами
WHL_START, WHL_LEN = 0x5C, 19         # ver_6: кадр всех 4 колёс
WHEEL_NAMES = ('ПЛ', 'ПП', 'ЗЛ', 'ЗП')  # переднее левое, переднее правое, заднее левое, заднее правое
PAR_START = 0xA6                  # ver_5: кадр параметра ПИД
FLAG_PID_OFF = 0x01               # ver_5: бит флагов команды — ПИД выключен (% = ШИМ)
# номера параметров кадра 0xA6 (значение × масштаб → int16)
PID_PARAMS = {'kp': (1, 100), 'ki': (2, 100), 'kd': (3, 100), 'kf': (4, 100), 'max_tps': (5, 1),
              'deadband': (6, 1), 'accel': (7, 1), 'stall_ms': (8, 1),
              # v12 (Uno ver_7): упреждение каждого борта и знаки энкодеров (хранятся в EEPROM Uno)
              'start_l': (9, 10), 'start_r': (10, 10), 'slope_l': (11, 10), 'slope_r': (12, 10),
              'enc_mask': (13, 1)}
# v12: как в скетче ver_7 (cfgDefaults). stall_ms в ver_7 — время до езды без обратной связи (FB_MS);
# deadband в ver_7 не используется (его заменили start_l/start_r).
PID_DEFAULTS = {'kp': 0.50, 'ki': 2.50, 'kd': 0.0, 'kf': 1.00, 'max_tps': 1500, 'deadband': 0,
                'accel': 250, 'stall_ms': 700, 'start_l': 20.0, 'start_r': 20.0, 'slope_l': 20.0,
                'slope_r': 20.0, 'enc_mask': 0b01010}
PAR_REQUEST, PAR_ACTION = 0, 14           # v12: запрос кадра 0x5D; действие с EEPROM
ACT_SAVE, ACT_ERASE, ACT_RELOAD = 1, 2, 3
CFG_START, CFG_LEN = 0x5D, 30             # v12: кадр настроек Uno ver_7
CFG_KEYS = ('fw', 'kp', 'ki', 'kd', 'kf', 'max_tps', 'accel', 'stall_ms', 'start_l', 'start_r',
            'slope_l', 'slope_r', 'enc_mask', 'eeprom')
CFG_SCALE = {'kp': 100, 'ki': 100, 'kd': 100, 'kf': 100, 'start_l': 10, 'start_r': 10, 'slope_l': 10, 'slope_r': 10}
FB_TEXT = {0: 'регулятор', 1: 'БЕЗ ОБР. СВЯЗИ: энкодеры молчат', 2: 'БЕЗ ОБР. СВЯЗИ: энкодер не в ту сторону'}
# скорости, под которые писались nav/grasp (старые моторы, % ШИМ): v = K·(|%| − DEAD)
LEGACY_K, LEGACY_DEAD = 0.0062, 12.0
# JGA25-370B 12 В 280 об/мин (редуктор ≈ 1:21.3): 2 фронта × 11 имп × 21.3 ≈ 469 имп. на оборот колеса
TICKS_PER_REV = 469
WHEEL_D_M = 0.072                 # 10_1: диаметр колеса 72 мм (замер пользователя 13.11.2026); calib/motion.json важнее
STOP_DIST_CM = 15                 # как в прошивке: прямо ближе — Uno не пускает вперёд
SIDE_STOP_CM = 10                 # ver_4: сбоку ближе — тоже не пускает вперёд
NO_ECHO, NO_SENSOR = 999, 0       # ver_4: «эха нет» / «датчик не отвечает»
TLM_LEN_V2, TLM_LEN_V4 = 7, 11    # длины кадра телеметрии: прошивка версии 2/ver_3 и ver_4
GYRO_LSB_PER_DPS = 131.0          # MPU-6050, ±250 °/с
ARDUINO_VIDS = {0x2341, 0x2A03, 0x1A86, 0x0403}
# ESP32-S3: нативный USB Espressif и мосты CP210x / CH343 — это НЕ Arduino
ESP_IDS = [(0x303A, None), (0x10C4, 0xEA60), (0x1A86, 0x55D3), (0x1A86, 0x55D4)]

# Манипулятор: порядок (поворот, нижний, средний, захват) = каналы PCA9685 11, 4, 8, 6
ROT_STOP = 115                    # «стоп» серво 360° (поворот основания), как в скетче версии 2
HOME = [ROT_STOP, 90, 90, 90]
LIMITS = [None, (13, 167), (13, 167), (25.5, 124.5)]  # CH11, CH4, CH8, CH6
GRIP_OPEN, GRIP_CLOSED = 120, 40
ARM_SPEED = 60                    # °/с — так главная программа плавно ведёт суставы

# ВЕРСИЯ 13 (2026-11-19): прошивка Uno robot_uno_usb_ver_8.
#   • Новый кадр 0x5E (6 байт): АЦП напряжения АКБ ×16 (A0, опорное 1,1 В), пороги остановки
#     центр/бок (см), CRC8. Link: bat_adc (None — нет кадра), stop_c/stop_s, fw8, set_stop(c, s).
#     Вольты и заряд считает battery_ver_13.py по calib/data/battery.json.
#   • Параметры 15/16 — порог остановки центрального/боковых сонаров, см (не в EEPROM).
#   • RobotState: bat_adc, enc_fb (причина езды без обратной связи по бортам), wheel_cnt.
#   (LIMITS оставлены на строке 138, как в комплексе 12.)
BAT_START, BAT_LEN = 0x5E, 6              # v13: кадр АКБ и порогов Uno ver_8
PAR_STOP_C, PAR_STOP_S = 15, 16           # v13: пороги остановки сонаров, см (Uno ver_8)
# v13_ads (прошивка Uno ver_10, 2026-11-30): АЦП ADS1115 на шине Уны (A4/A5, адрес 0x48).
# Кадр 0x5F (7 байт): сырое значение int16, флаги (бит 0 — АЦП отвечает), MUX (0..7),
# усиление (0..5), CRC8. Вольты считаются по таблице ADS_GAIN_FS.
ADC_START, ADC_LEN = 0x5F, 7              # v13_ads: кадр АЦП ADS1115
PAR_ADS_MUX, PAR_ADS_GAIN = 17, 18        # v13_ads: вход (MUX) и усиление АЦП (не в EEPROM)
ADS_GAIN_FS = (6.144, 4.096, 2.048, 1.024, 0.512, 0.256)   # FSR, В, для усиления 0..5
ADS_MUX_NAMES = ('AIN0-AIN1', 'AIN0-AIN3', 'AIN1-AIN3', 'AIN2-AIN3',
                 'AIN0', 'AIN1', 'AIN2', 'AIN3')           # MUX 0..3 — дифф., 4..7 — к GND
TRAVEL_POSE = (90, 90)            # (нижний, средний) в дороге: рука не закрывает камеры

# Камера ближнего обзора (геометрия по умолчанию; точные значения даёт калибровка пола)
CAM_SIZE = (640, 480)
CAM_AHEAD_M = 0.12                # камера впереди центра поворота, м (измерьте на роботе)


# ============================ ДАННЫЕ ============================
@dataclass
class FramePair:
    """Кадр ближней камеры (Pi Camera v2, CSI) со временем съёмки. left — кадр BGR, numpy
    (имя поля и класса сохранены ради совместимости модулей зрения)."""
    t: float                      # время съёмки, time.monotonic(), с
    left: object


@dataclass
class TubeObs:
    """Одна найденная трубочка (выдаёт детектор ветки «захват»)."""
    color: str
    x: float                      # м, система «робот» — середина трубки на полу
    z: float
    phi: float                    # угол оси, ° (−90…90)
    length: float = 0.0           # видимая длина, м (0 — неизвестна)
    conf: float = 0.0             # 0…1
    px: Tuple[int, int] = (0, 0)  # центр на кадре Pi, пиксели (для экрана)
    t: float = 0.0
    source: str = 'near'          # v10: 'near' — Pi Camera (точно), 'far' — веб-камера (грубо)
    dist_known: bool = True       # v10: False — известен только пеленг (x, z — по направлению на 1 м)

    @property
    def dist(self):
        return math.hypot(self.x, self.z)

    @property
    def bearing(self):
        return math.degrees(math.atan2(self.x, self.z))


@dataclass
class Obstacles:
    """Карта препятствий спереди (может выдавать модуль зрения; встроенная заглушка не выдаёт).
    sectors — список (пеленг сектора, °; свободно до препятствия, м), слева направо.
    max_range — дальше этого карта не верит (сектор «свободен» = max_range)."""
    t: float
    sectors: List[Tuple[float, float]] = field(default_factory=list)
    max_range: float = 2.0
    ok: bool = True

    def free_ahead(self, half_width_deg=12.0):
        vals = [f for b, f in self.sectors if abs(b) <= half_width_deg]
        return min(vals) if vals else None

    def best_bearing(self):
        return max(self.sectors, key=lambda s: s[1])[0] if self.sectors else None


@dataclass
class Perception:
    """Всё, что авто-режим знает о мире в данный момент."""
    t: float
    tubes: List[TubeObs] = field(default_factory=list)   # ближайшая — первая
    obstacles: Optional[Obstacles] = None
    image_change: Optional[float] = None    # средняя разница соседних кадров Pi (застревание)
    aux_ok: bool = False          # не используется (место сохранено для совместимости)
    fps: float = 0.0
    far: List[TubeObs] = field(default_factory=list)   # v10: цели с веб-камеры (вдаль), ближайшая — первая
    near_ok: bool = False         # v10: Pi Camera даёт кадры
    far_ok: bool = False          # v10: веб-камера даёт кадры

    @property
    def target(self):
        return self.tubes[0] if self.tubes else None


@dataclass
class RobotState:
    """Телеметрия Uno + состояние руки (собирает главная программа каждые 50 мс)."""
    dist_cm: int                  # HC-SR04, см (999 — ничего)
    gz_dps: float                 # ω_z, °/с как пришло от Uno (знак — см. Odom.sign)
    status: int
    arm: list                     # [команда поворота, измеренные нижний, средний, захват], пусто без измерений
    arm_arrived: bool             # суставы дошли до цели
    t: float = 0.0
    dist_l_cm: int = 999          # v9: левый HC-SR04 (под ~35° влево), см; 0 — не отвечает
    dist_r_cm: int = 999          # v9: правый HC-SR04, см
    sonars3: bool = False         # v9: от Uno пришёл кадр ver_4 (три сонара)
    enc_ok: bool = False          # v10: кадр ver_5 — есть энкодеры
    enc_l: int = 0                # v10: импульсы энкодеров с начала работы (без переполнения)
    enc_r: int = 0
    spd_l: int = 0                # v10: измеренная скорость, имп/с
    spd_r: int = 0
    pwm_l: int = 0                # v10: поданный ШИМ, %
    pwm_r: int = 0
    pid_on: bool = False          # v10: ПИД на Uno включён
    imu_ok: bool = True           # v10: MPU-6050 отвечает (для старых прошивок — считаем, что да)
    sonars_on: bool = True        # v11: сонары установлены (ver_6 сообщает; старые прошивки — да)
    bat_adc: Optional[float] = None   # v13: АЦП АКБ (Uno ver_8), None — нет данных
    enc_fb: Tuple[int, int] = (0, 0)  # v13: 0 — регулятор борта работает, 1/2 — едет без обратной связи
    wheel_cnt: list = field(default_factory=lambda: [0, 0, 0, 0])   # v13: импульсы 4 колёс
    ads_raw: Optional[float] = None   # v13_ads: АЦП ADS1115 (Uno ver_10), сырой отсчёт, None — нет кадра
    ads_ok: bool = False              # v13_ads: АЦП ADS1115 отвечает на шине Уны

    arm_feedback_error: str = ''

    def at_pose(self, target):
        from arm_feedback_ver_13 import TOLERANCE
        return (self.arm_arrived and len(self.arm) == 4 and len(target) == 3
                and all(abs(v - g) <= TOLERANCE for v, g in zip(self.arm[1:], target)))

    @property
    def blocked(self):
        return bool(self.status & ST_OBSTACLE)


@dataclass
class Command:
    """Ответ модуля авто-режима на один шаг.
    vl, vr — −100…100 %.  arm — (нижний, средний, захват) или None («не менять»).
    rot — вращение основания −1…1 (0 — стоп; серво 360° не держит угол, по умолчанию не трогать).
    status — 'run' | 'done' | 'fail' | 'lost' (для подавтоматов, см. auto_mode_ver_13.py)."""
    vl: float = 0.0
    vr: float = 0.0
    arm: Optional[Tuple[float, float, float]] = None
    rot: float = 0.0
    state: str = ''
    message: str = ''
    status: str = 'run'


# ============================ ИНТЕРФЕЙСЫ МОДУЛЕЙ ============================
class NearCameraSource(Protocol):
    """Камера ближнего обзора (near_camera_ver_13.NearCamera): кадры + калибровка пола."""
    fps: float

    def start(self) -> None: ...
    def stop(self) -> None: ...
    def get_pair(self, max_age: float = 0.3) -> Optional[FramePair]: ...
    # пиксель → точка пола в системе «робот»
    def pixel_to_floor(self, u: float, v: float, y: float = 0.0) -> Optional[Tuple[float, float]]: ...


class TubeDetector(Protocol):
    """Ветка «захват», часть 1: найти трубочки на кадре ближней камеры."""
    def detect(self, pair: FramePair, cam: NearCameraSource) -> List[TubeObs]: ...


class Navigator(Protocol):
    """Ветка «навигация»: ПОИСК (ездить по аудитории, осматриваться) и ОБЪЕЗД."""
    def reset(self) -> None: ...
    def step(self, perc: Perception, st: RobotState, odom: 'Odom', dt: float) -> Command: ...
    def obstacle_ahead(self, perc: Perception, st: RobotState, need_m: float) -> bool: ...


class GraspController(Protocol):
    """Ветка «захват», часть 2: ЦЕЛЬ → ПОДЪЕЗД → ЗАХВАТ → ПРОВЕРКА.
    status: 'run' — работаю; 'done' — трубочка в захвате; 'lost' — цель потеряна (назад в ПОИСК);
    'fail' — не взял за MAX_TRIES (отъехать, отметить место, искать другую)."""
    def reset(self, target: TubeObs) -> None: ...
    def step(self, perc: Perception, st: RobotState, odom: 'Odom', dt: float) -> Command: ...


# ============================ ОДОМЕТРИЯ ============================
def wrap(a):
    """Угол в −π…π."""
    return (a + math.pi) % (2 * math.pi) - math.pi


def wrap_axis(deg):
    """Разность углов оси (ось без направления): −90…90°."""
    return (deg + 90) % 180 - 90


class Odom:
    """Положение центра поворота в «мировой» системе, заданной в момент reset():
    x вправо, z вперёд, курс th (рад, + — вправо).
    Курс — по гироскопу MPU-6050 (дрейф вычитается на стоянках). Путь — по команде скорости:
    энкодеров нет, прошивка версии 2 даёт ШИМ сразу, поэтому v = k · (|%| − мёртвая зона).
    Коэффициенты k_m_s_per_pct, dead_pct, sign мерит nav-калибровка (calib/motion.json).
    v10: если Uno шлёт энкодеры (ver_5) и известен m_per_tick — путь по энкодерам; если MPU-6050
    не отвечает — и курс по энкодерам: Δθ = (путь левого − путь правого) / track_m."""

    def __init__(self, k_m_s_per_pct=0.006, dead_pct=18.0, gyro_sign=-1.0, m_per_tick=0.0, track_m=0.20):
        self.k, self.dead, self.sign = k_m_s_per_pct, dead_pct, gyro_sign
        self.m_per_tick, self.track = m_per_tick, track_m
        self._enc = None
        self.reset()

    def reset(self):
        self.x = self.z = self.th = 0.0
        self.bias, self.still = 0.0, 0.0
        self.rate = 0.0           # °/с, + — вправо
        self.v = 0.0              # м/с

    def side(self, pct):
        a = abs(pct)
        return 0.0 if a <= self.dead else math.copysign(self.k * (a - self.dead), pct)

    @property
    def uses_encoders(self):
        return self._enc is not None

    def update(self, vl, vr, st: RobotState, dt):
        enc = getattr(st, 'enc_ok', False) and self.m_per_tick > 0
        dl = dr = None
        if enc:
            if self._enc is not None:
                dl = (st.enc_l - self._enc[0]) * self.m_per_tick
                dr = (st.enc_r - self._enc[1]) * self.m_per_tick
                if abs(dl) > 0.5 or abs(dr) > 0.5:          # перезагрузка Uno — счётчики сбросились
                    dl = dr = 0.0
            else:
                dl = dr = 0.0                                # первый кадр — отсчёт с него
            self._enc = (st.enc_l, st.enc_r)
        else:
            self._enc = None
        moving = (vl != 0 or vr != 0) if dl is None else (abs(dl) + abs(dr) > 1e-4 or vl != 0 or vr != 0)
        if not moving:
            self.still += dt
            if self.still > 0.4:
                self.bias += 0.05 * (st.gz_dps - self.bias)
        else:
            self.still = 0.0
        if getattr(st, 'imu_ok', True) or dl is None:
            self.rate = self.sign * (st.gz_dps - self.bias)
            dth = math.radians(self.rate) * dt
        else:                                                # нет гироскопа — курс по энкодерам
            dth = (dl - dr) / self.track
            self.rate = math.degrees(dth / dt) if dt > 0 else 0.0
        self.th = wrap(self.th + dth)
        if dl is not None:
            ds = (dl + dr) / 2
            self.v = ds / dt if dt > 0 else 0.0
        else:
            v = (self.side(vl) + self.side(vr)) / 2
            if v > 0 and st.blocked:
                v = 0.0
            self.v = v
            ds = v * dt
        self.x += ds * math.sin(self.th)
        self.z += ds * math.cos(self.th)

    def to_world(self, x, z):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + x * c + z * s, self.z - x * s + z * c

    def to_robot(self, wx, wz):
        dx, dz = wx - self.x, wz - self.z
        c, s = math.cos(self.th), math.sin(self.th)
        return dx * c - dz * s, dx * s + dz * c


# ============================ СВЯЗЬ С UNO (прошивка ver_4; версия 2/ver_3 тоже) ============================
def crc8(data) -> int:
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def make_command(vl, vr, angles, flags=0) -> bytes:
    vl = max(-100, min(100, int(round(vl))))
    vr = max(-100, min(100, int(round(vr))))
    a = [max(0, min(180, int(round(x)))) for x in angles]
    body = struct.pack('<BbbBBBBB', CMD_START, vl, vr, *a, flags & 0xFF)
    return body + bytes([crc8(body)])


def make_param(name, value) -> bytes:
    """v10: кадр 0xA6 — один параметр ПИД для Uno ver_5 (см. PID_PARAMS)."""
    pid, scale = PID_PARAMS[name]
    return make_param_raw(pid, float(value) * scale)


def make_param_raw(num, value) -> bytes:
    """v12: кадр 0xA6 по номеру (0 — запрос настроек, 14 — действие с EEPROM)."""
    v = max(-32768, min(32767, int(round(value))))
    body = struct.pack('>BBh', PAR_START, num, v)
    return body + bytes([crc8(body)])


def legacy_pct(pct, vmax_m_s):
    """v10: проценты, под которые писались nav/grasp (ШИМ старых моторов), → проценты СКОРОСТИ
    новой ходовой с ПИД так, чтобы робот ехал с той же скоростью в м/с.
    vmax_m_s — скорость при 100 % (MAX_TPS · m_per_tick). Неизвестна (0) — проценты как есть."""
    if not vmax_m_s or pct == 0:
        return pct
    v = max(0.0, abs(pct) - LEGACY_DEAD) * LEGACY_K
    return math.copysign(min(100.0, 100.0 * v / vmax_m_s), pct)


def odom_from_calib(calib_dir):
    """v10: Odom из calib/motion.json → (odom, был ли файл). Ключи: k_m_s_per_pct, dead_pct, gyro_sign,
    gyro_bias_dps (старые), m_per_tick | wheel_d_m + ticks_per_rev, track_m (новые, энкодеры)."""
    import json
    import os
    d = {}
    p = os.path.join(calib_dir or '', 'motion.json')
    if calib_dir and os.path.exists(p):
        with open(p, encoding='utf-8') as f:
            d = json.load(f)
    mpt = d.get('m_per_tick') or math.pi * float(d.get('wheel_d_m', WHEEL_D_M)) / float(d.get('ticks_per_rev', TICKS_PER_REV))
    odom = Odom(float(d.get('k_m_s_per_pct', 0.006)), float(d.get('dead_pct', 18.0)), float(d.get('gyro_sign', -1.0)),
                float(mpt), float(d.get('track_m', 0.22)))
    if 'gyro_bias_dps' in d:
        odom.bias = float(d['gyro_bias_dps'])
    return odom, bool(d)


def load_pid_overrides(calib_dir):
    """v12: только то, что записано в calib/pid.json (без значений по умолчанию)."""
    import json
    import os
    p = os.path.join(calib_dir or '', 'pid.json')
    if calib_dir and os.path.exists(p):
        with open(p, encoding='utf-8') as f:
            return {k: float(v) for k, v in json.load(f).items() if k in PID_PARAMS and k != 'deadband'}
    return {}


def load_pid(calib_dir):
    """v10: calib/pid.json → словарь параметров ПИД (недостающие — как в скетче)."""
    d = dict(PID_DEFAULTS)
    d.update(load_pid_overrides(calib_dir))
    return d


def apply_pid(link, calib_dir, timeout=1.0):
    """v12: на Uno — только параметры из calib/pid.json (Uno ver_7 помнит свой замер в EEPROM,
    значения по умолчанию его бы затёрли). Потом читает настройки Uno (кадр 0x5D) и возвращает
    полный словарь: умолчания ← настройки Uno ← pid.json. Со старой прошивкой — как в версии 11."""
    over = load_pid_overrides(calib_dir)
    params = dict(PID_DEFAULTS)
    cfg = link.request_config(timeout)
    if cfg is None:                         # ver_5/ver_6: параметры не хранит — шлём всё, как раньше
        params.update(PID_DEFAULTS_V11)
        params.update(over)
        for _ in range(2):
            link.send_params(params)
            time.sleep(0.05)
        return params
    params.update({k: v for k, v in cfg.items() if k in PID_PARAMS})
    params.update(over)
    for _ in range(2):
        link.send_params(over)
        time.sleep(0.05)
    return params


PID_DEFAULTS_V11 = {'kp': 0.60, 'ki': 2.00, 'kd': 0.02, 'kf': 0.80, 'max_tps': 1800, 'deadband': 6,
                    'accel': 250, 'stall_ms': 800}      # как в скетче ver_5/ver_6


def is_esp_port(p) -> bool:
    return any(p.vid == v and (pid is None or p.pid == pid) for v, pid in ESP_IDS)


def find_arduino_port():
    import glob
    for p in sorted(glob.glob('/dev/serial/by-id/*')):          # v9: постоянное имя, не ttyACM0/1
        if 'arduino' in p.lower():
            return p
    from serial.tools import list_ports
    for p in list_ports.comports():
        if p.vid in ARDUINO_VIDS and not is_esp_port(p):
            return p.device
    return None


def find_esp_port():
    from serial.tools import list_ports
    return next((p.device for p in list_ports.comports() if is_esp_port(p)), None)


class Link:
    """USB-связь с Uno: команда 0xA5 каждые 50 мс; телеметрия 0x5B (ver_5) или 0x5A (ver_4 / версия 2)."""

    def __init__(self, ser):
        self.ser = ser
        self.buf = bytearray()
        self.dist, self.gz, self.status = 999, 0, 0
        self.dist_l = self.dist_r = NO_ECHO
        self.last_tlm = 0.0
        self.fmt = None               # 7, 11 или 23 — длина кадра, когда опознана
        self._seen = {TLM_LEN_V2: 0, TLM_LEN_V4: 0}
        # v10: энкодеры и ПИД (кадр ver_5)
        self.enc_l = self.enc_r = 0   # без переполнения
        self._raw_enc = None
        self.spd_l = self.spd_r = 0
        self.pwm_l = self.pwm_r = 0
        self.mode = 0
        self.flags = 0                # что отправлять в бите флагов команды (FLAG_PID_OFF)
        self.frames = 0
        # v11: кадр колёс ver_6
        self.wheels_ok = False
        self.wheel_cnt = [0, 0, 0, 0]  # без переполнения: ПЛ, ПП, ЗЛ, ЗП
        self._raw_whl = None
        self.wheel_tps = [0, 0, 0, 0]
        self.health = 0
        self.wheel_frames = 0
        # v12: прошивка ver_7
        self.fb = 0                   # байт 21 кадра 0x5B
        self.uno_cfg = None           # словарь из кадра 0x5D
        self.cfg_frames = 0
        # v13: прошивка ver_8 — АКБ и пороги остановки
        self.bat_adc = None           # АЦП A0 (0…1023, среднее), None — нет кадра 0x5E или делитель не подключён
        self.stop_c = self.stop_s = None
        self.bat_frames = 0
        self.last_bat = 0.0
        # v13_ads: прошивка ver_10 — АЦП ADS1115 на шине Уны
        self.ads_raw = None           # сырое значение int16, None — кадра 0x5F ещё не было
        self.ads_ok = False           # АЦП отвечает на шине Уны
        self.ads_mux, self.ads_gain = 4, 1
        self.adc_frames = 0
        self.ads_errors = 0

    @property
    def fw8(self):
        """v13: прошивка ver_8 (приходит кадр 0x5E)."""
        return self.bat_frames > 0

    @property
    def fw10(self):
        """v13_ads: прошивка ver_10 (приходит кадр 0x5F)."""
        return self.adc_frames > 0

    def set_ads(self, mux=None, gain=None):
        """v13_ads: вход (MUX 0..7) и усиление (0..5) ADS1115. На старой прошивке ничего не делает.
        Реальные значения подтвердит следующий кадр 0x5F."""
        if not self.fw10:
            return
        if mux is not None and 0 <= int(mux) <= 7 and int(mux) != self.ads_mux:
            self.send_raw_param(PAR_ADS_MUX, int(mux))
        if gain is not None and 0 <= int(gain) <= 5 and int(gain) != self.ads_gain:
            self.send_raw_param(PAR_ADS_GAIN, int(gain))

    @property
    def ads_volts(self):
        """v13_ads: значение ADS1115 в вольтах (по текущему усилению) или None — данных нет."""
        if not self.ads_ok or self.ads_raw is None or self.ads_gain >= len(ADS_GAIN_FS):
            return None
        return self.ads_raw * ADS_GAIN_FS[self.ads_gain] / 32768.0

    def set_stop(self, c_cm, s_cm):
        """v13: пороги остановки на Uno ver_8 (центр, бок), см. На старой прошивке ничего не делает."""
        if self.fw8 and (self.stop_c != c_cm or self.stop_s != s_cm):
            self.send_raw_param(PAR_STOP_C, int(c_cm))
            self.send_raw_param(PAR_STOP_S, int(s_cm))
            self.stop_c, self.stop_s = int(c_cm), int(s_cm)   # подтвердится следующим кадром 0x5E

    def _take_bat(self, b):
        adc16, c, s_ = struct.unpack('>HBB', b)
        self.bat_adc = None if adc16 == 0xFFFF else adc16 / 16.0
        self.stop_c, self.stop_s = c, s_
        self.bat_frames += 1
        self.last_bat = time.monotonic()

    def _take_ads(self, b):
        raw, flags, mux, gain = struct.unpack('>hBBB', b)
        self.ads_raw, self.ads_ok = raw, bool(flags & 1)
        self.ads_mux, self.ads_gain = mux, gain
        self.adc_frames += 1
        if not self.ads_ok:
            self.ads_errors += 1

    @property
    def fw7(self):
        """v12: прошивка ver_7 (бит 7 байта 21)."""
        return self.fmt == TLM_LEN_V5 and bool(self.fb & 0x80)

    @property
    def fb_l(self):
        return self.fb & 3 if self.fw7 else 0

    @property
    def fb_r(self):
        return (self.fb >> 2) & 3 if self.fw7 else 0

    @property
    def cfg_eeprom(self):
        return self.fw7 and bool(self.mode & 0x04)

    def send_raw_param(self, num, value):
        self.ser.write(make_param_raw(num, value))

    def request_config(self, timeout=1.0):
        """v12: запросить кадр настроек 0x5D у Uno ver_7. None — не пришёл (старая прошивка)."""
        n0 = self.cfg_frames
        t_end = time.monotonic() + timeout
        t_next = 0.0
        while time.monotonic() < t_end:
            if time.monotonic() >= t_next:
                self.send_raw_param(PAR_REQUEST, 0)
                t_next = time.monotonic() + 0.25
            self.poll()
            if self.cfg_frames > n0:
                return self.uno_cfg
            time.sleep(0.02)
        return None

    def _take_cfg(self, b):
        v = struct.unpack('>14h', b)
        self.uno_cfg = {k: x / CFG_SCALE.get(k, 1) for k, x in zip(CFG_KEYS, v)}
        self.cfg_frames += 1

    @property
    def wheel_bad(self):
        return [bool(self.health & (1 << i)) for i in range(4)]

    @property
    def rear_b(self):
        return bool(self.health & 0x10)

    @property
    def sonars_on(self):
        return bool(self.health & 0x20) if self.wheels_ok else True

    @property
    def left_sonar(self):
        return bool(self.health & 0x40) if self.wheels_ok else True

    def _take_whl(self, b):
        v = struct.unpack('>hhhhhhhhB', b)
        raw = v[:4]
        if self._raw_whl is not None:
            for i in range(4):
                self.wheel_cnt[i] += (raw[i] - self._raw_whl[i] + 32768) % 65536 - 32768
        self._raw_whl = raw
        self.wheel_tps = list(v[4:8])
        self.health = v[8]
        self.wheels_ok = True
        self.wheel_frames += 1

    @staticmethod
    def open_real(port=None):
        import serial
        port = port or find_arduino_port()
        if port is None:
            raise SystemExit('Arduino не найдена: проверьте USB-кабель (ls /dev/ttyACM*)')
        ser = serial.Serial(port, BAUD, timeout=0)
        print(f'Arduino: порт {port}. Подождите 2 с (перезагрузка Uno)...')
        time.sleep(2)
        ser.reset_input_buffer()
        return Link(ser)

    def send(self, vl, vr, angles):
        self.ser.write(make_command(vl, vr, angles, self.flags))

    def send_params(self, params: dict):
        """v10: отправить параметры ПИД (Uno ver_5 применяет сразу, до перезагрузки)."""
        for k, v in params.items():
            if k in PID_PARAMS:
                self.ser.write(make_param(k, v))

    @property
    def pid_on(self):
        return self.fmt == TLM_LEN_V5 and bool(self.mode & 0x01)

    @property
    def imu_ok(self):
        return bool(self.mode & 0x02) if self.fmt == TLM_LEN_V5 else True

    @property
    def last_param(self):
        return self.mode >> 4

    @property
    def enc_ok(self):
        return self.fmt == TLM_LEN_V5

    def _take_v5(self, b):
        (self.dist, self.dist_l, self.dist_r, self.gz, el, er, self.spd_l, self.spd_r,
         self.pwm_l, self.pwm_r, self.status, self.mode, self.fb) = struct.unpack('>HHHhhhhhbbBBB', b)
        if self._raw_enc is not None:
            self.enc_l += (el - self._raw_enc[0] + 32768) % 65536 - 32768
            self.enc_r += (er - self._raw_enc[1] + 32768) % 65536 - 32768
        self._raw_enc = (el, er)

    def poll(self):
        """Кадры 23 байта 0x5B (ver_5), 11 байт 0x5A (ver_4) и 7 байт 0x5A (версия 2/ver_3).
        Длина кадра 0x5A запоминается после 3 подряд верных кадров одного вида. Нет кадров 1 с —
        опознаём заново."""
        self.buf += self.ser.read(self.ser.in_waiting or 0)
        if self.fmt and time.monotonic() - self.last_tlm > 1.0 and self.last_tlm:
            self.fmt, self._seen = None, {TLM_LEN_V2: 0, TLM_LEN_V4: 0}
            self._raw_enc = None
            self._raw_whl, self.wheels_ok = None, False
        while len(self.buf) >= TLM_LEN_V2:
            h = self.buf[0]
            if h == TLM_START_V5:
                if len(self.buf) < TLM_LEN_V5:
                    break
                if crc8(self.buf[:TLM_LEN_V5 - 1]) != self.buf[TLM_LEN_V5 - 1]:
                    del self.buf[0]
                    continue
                self._take_v5(bytes(self.buf[1:TLM_LEN_V5 - 1]))
                self.fmt = TLM_LEN_V5
                self.last_tlm = time.monotonic()
                self.frames += 1
                del self.buf[:TLM_LEN_V5]
                continue
            if h == CFG_START:                        # v12: кадр настроек ver_7
                if len(self.buf) < CFG_LEN:
                    break
                if crc8(self.buf[:CFG_LEN - 1]) != self.buf[CFG_LEN - 1]:
                    del self.buf[0]
                    continue
                self._take_cfg(bytes(self.buf[1:CFG_LEN - 1]))
                del self.buf[:CFG_LEN]
                continue
            if h == BAT_START:                        # v13: кадр АКБ ver_8
                if len(self.buf) < BAT_LEN:
                    break
                if crc8(self.buf[:BAT_LEN - 1]) != self.buf[BAT_LEN - 1]:
                    del self.buf[0]
                    continue
                self._take_bat(bytes(self.buf[1:BAT_LEN - 1]))
                del self.buf[:BAT_LEN]
                continue
            if h == ADC_START:                        # v13_ads: кадр АЦП ADS1115 (Uno ver_10)
                if len(self.buf) < ADC_LEN:
                    break
                if crc8(self.buf[:ADC_LEN - 1]) != self.buf[ADC_LEN - 1]:
                    del self.buf[0]
                    continue
                self._take_ads(bytes(self.buf[1:ADC_LEN - 1]))
                del self.buf[:ADC_LEN]
                continue
            if h == WHL_START:
                if len(self.buf) < WHL_LEN:
                    break
                if crc8(self.buf[:WHL_LEN - 1]) != self.buf[WHL_LEN - 1]:
                    del self.buf[0]
                    continue
                self._take_whl(bytes(self.buf[1:WHL_LEN - 1]))
                del self.buf[:WHL_LEN]
                continue
            if h != TLM_START or self.fmt == TLM_LEN_V5:   # v11: при ver_5/6 кадров 0x5A нет
                del self.buf[0]
                continue
            lens = (self.fmt,) if self.fmt in (TLM_LEN_V2, TLM_LEN_V4) else (TLM_LEN_V4, TLM_LEN_V2)
            n = None
            for L in lens:
                if len(self.buf) >= L and crc8(self.buf[:L - 1]) == self.buf[L - 1]:
                    n = L
                    break
            if n is None:
                if self.fmt == TLM_LEN_V4 and len(self.buf) < TLM_LEN_V4:
                    break
                if self.fmt not in (TLM_LEN_V2, TLM_LEN_V4) and len(self.buf) < TLM_LEN_V4 and \
                        crc8(self.buf[:TLM_LEN_V2 - 1]) != self.buf[TLM_LEN_V2 - 1]:
                    break
                del self.buf[0]
                continue
            b = bytes(self.buf[1:n - 1])
            if n == TLM_LEN_V4:
                self.dist, self.dist_l, self.dist_r, self.gz, self.status = struct.unpack('>HHHhB', b)
            else:
                self.dist, self.gz, self.status = struct.unpack('>HhB', b)
                self.dist_l = self.dist_r = NO_ECHO
            if self.fmt not in (TLM_LEN_V2, TLM_LEN_V4):
                self._seen[n] += 1
                self._seen[TLM_LEN_V2 + TLM_LEN_V4 - n] = 0
                if self._seen[n] >= 3:
                    self.fmt = n
            self.last_tlm = time.monotonic()
            self.frames += 1
            del self.buf[:n]

    @property
    def sonars3(self):
        return self.fmt in (TLM_LEN_V4, TLM_LEN_V5)

    def state(self, arm, arrived) -> RobotState:
        return RobotState(self.dist, self.gz / GYRO_LSB_PER_DPS, self.status, list(arm), arrived,
                          time.monotonic(), self.dist_l, self.dist_r, self.sonars3,
                          self.enc_ok, self.enc_l, self.enc_r, self.spd_l, self.spd_r,
                          self.pwm_l, self.pwm_r, self.pid_on, self.imu_ok, self.sonars_on,
                          self.bat_adc, (self.fb_l, self.fb_r), list(self.wheel_cnt),
                          self.ads_raw, self.ads_ok)   # v13_ads: значения из кадра 0x5F

# --- комплекс 12_2: папка с данными калибровок (общая для всех программ) ---
import os as _os                                                     # noqa: E402
CALIB_DATA = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), 'calib', 'data')
