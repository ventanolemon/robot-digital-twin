#!/usr/bin/env python3
"""
test_link_ver_13.py — проверка без железа: разбор телеметрии Uno (ver_6 / ver_5 / ver_4 / версия 2),
кадры команд и параметров ПИД, одометрия по энкодерам, перевод скоростей, пульт.
    python3 test_link_ver_13.py        → «ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ»
"""
# --- комплекс 13_1: программы разложены по папкам, данные калибровок — в calib/data/ ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
CALIB_DATA_DIR = _os.path.join(ROOT, 'calib', 'data')   # pid.json, motion.json, colors.json …
LOG_DIR = _os.path.join(ROOT, 'logs')                     # отчёты диагностики и записи тестов
_os.makedirs(CALIB_DATA_DIR, exist_ok=True)
_os.makedirs(LOG_DIR, exist_ok=True)
_os.chdir(ROOT)
# --- конец вставки ---

import math
import struct

from robot_common_ver_13 import (CMD_START, PAR_START, TLM_START, TLM_START_V5, WHL_START, Link, Odom, crc8,
                                 legacy_pct, make_command, make_param)


class FakeSer:
    def __init__(self, data=b''):
        self.data, self.sent = bytearray(data), bytearray()

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, n):
        d, self.data = bytes(self.data[:n]), self.data[n:]
        return d

    def write(self, b):
        self.sent += b


def v5(d=(100, 50, 60), gz=131, enc=(0, 0), spd=(900, 880), pwm=(50, 48), st=0, mode=0x03):
    b = struct.pack('>BHHHhhhhhbbBBB', TLM_START_V5, *d, gz, *enc, *spd, *pwm, st, mode, 0)
    return b + bytes([crc8(b)])


def whl(cnt=(0, 0, 0, 0), tps=(900, 905, 890, 0), health=0x13):
    b = struct.pack('>BhhhhhhhhB', WHL_START, *cnt, *tps, health)
    return b + bytes([crc8(b)])


def v4(d=(100, 50, 60), gz=131, st=0):
    b = struct.pack('>BHHHhB', TLM_START, *d, gz, st)
    return b + bytes([crc8(b)])


def main():
    # 1. кадр ver_5 и переполнение счётчиков
    ser = FakeSer(b'\x00\x13' + v5(enc=(32000, -100)) + v5(enc=(-32000, -300)))
    L = Link(ser)
    L.poll()
    assert L.fmt == 23 and L.enc_ok and L.pid_on and L.imu_ok
    assert L.enc_l == 1536 and L.enc_r == -200, (L.enc_l, L.enc_r)      # 32000 → −32000 = +1536
    st = L.state([115, 90, 90, 90], True)
    assert st.enc_ok and st.spd_l == 900 and st.pwm_r == 48 and abs(st.gz_dps - 1) < 1e-6
    # 1б. ver_6: кадр 0x5B + кадр колёс 0x5C, переполнение счётчиков колёс, исправность
    ser = FakeSer(v5(enc=(10, 20)) + whl(cnt=(32000, 5, -5, 0)) + v5(enc=(30, 40)) + whl(cnt=(-32000, 15, -25, 0)))
    L = Link(ser)
    L.poll()
    assert L.fmt == 23 and L.wheels_ok and L.wheel_frames == 2 and L.enc_l == 20
    assert L.wheel_cnt == [1536, 10, -20, 0], L.wheel_cnt
    assert L.wheel_bad == [True, True, False, False] and L.rear_b and not L.sonars_on
    assert not L.state([115, 90, 90, 90], True).sonars_on
    # кадр колёс с байтом 0x5A внутри не должен дать ложный кадр ver_4
    junk = whl(cnt=(0x5A00, 0x5A5A, 0, 0)) * 30
    L.ser = FakeSer(v5() + junk)
    d0 = L.dist
    L.poll()
    assert L.fmt == 23 and L.dist == d0
    # 2. старый кадр ver_4 (11 байт) — по-прежнему понимается
    L2 = Link(FakeSer(v4() * 4))
    L2.poll()
    assert L2.fmt == 11 and not L2.enc_ok and L2.sonars3
    # 3. команды и параметры
    c = make_command(50, -20, [115, 90, 90, 90], flags=1)
    assert len(c) == 9 and c[0] == CMD_START and c[7] == 1 and crc8(c[:8]) == c[8]
    p = make_param('kp', 0.6)
    assert len(p) == 5 and p[0] == PAR_START and p[1] == 1 and struct.unpack('>h', p[2:4])[0] == 60
    # 4. одометрия по энкодерам: 1000 импульсов обоими бортами вперёд, гироскоп 0
    o = Odom(m_per_tick=0.0004, track_m=0.22)
    from robot_common_ver_13 import RobotState
    mk = lambda el, er, imu=True: RobotState(999, 0.0, 0, [0] * 4, True, 0, enc_ok=True, enc_l=el, enc_r=er, imu_ok=imu)
    o.update(30, 30, mk(0, 0), 0.05)
    o.update(30, 30, mk(1000, 1000), 0.05)
    assert abs(o.z - 0.4) < 1e-9 and abs(o.x) < 1e-9 and o.uses_encoders
    # без гироскопа: левый +200, правый −200 → поворот вправо на (0.08+0.08)/0.22 рад
    o2 = Odom(m_per_tick=0.0004, track_m=0.22)
    o2.update(30, -30, mk(0, 0, False), 0.05)
    o2.update(30, -30, mk(200, -200, False), 0.05)
    assert abs(o2.th - 0.16 / 0.22) < 1e-9
    # 5. перевод «старых» процентов nav/grasp в проценты скорости ПИД
    assert legacy_pct(12, 0.78) == 0 and abs(legacy_pct(-38, 0.78) + 100 * 26 * 0.0062 / 0.78) < 1e-9
    assert legacy_pct(40, 0) == 40
    # 6. пульт: события /dev/input/js
    from gamepad_ver_13 import Gamepad
    g = Gamepad()
    g._event(0, 1, 0x81, 0)            # начальное состояние — не нажатие
    g._event(0, 0, 0x01, 0)
    g._event(0, 1, 0x01, 0)            # A нажата
    g._event(0, -32767, 0x02, 1)       # левый стик вверх до упора
    assert g.pressed() == ['A'] and g.pressed() == [] and math.isclose(g.axis('LY'), -1.0)
    print('ВСЕ ПРОВЕРКИ ПРОЙДЕНЫ')


if __name__ == '__main__':
    main()
