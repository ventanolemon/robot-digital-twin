# -*- coding: utf-8 -*-
"""Логика плат: протокол Pi ↔ Uno, драйвер ШИМ PCA9685, датчики I2C, прошивка Uno.

Раскладка кадров телеметрии 0x5B/0x5C/0x5D предварительная: размеры (23/19/30 байт)
взяты из схемы v6, поля — по смыслу; точный формат должен быть сверен с README комплекса 12.
"""
import math
import struct


def drive_allowed(zones, vl, vr):
    """Зоны Ц/Л/П. Знак суммы задаёт ход, знак vR−vL — поворот носа."""
    _, left, right = zones
    return not ((any(zones) and vl + vr > 0)
                or (left and vr > vl) or (right and vl > vr))


def crc8(data, poly=0x07, init=0x00):
    """CRC-8; при poly=0x07 и init=0 — CRC-8/ATM (он же SMBus)."""
    crc = init
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def cmd_frame(vl, vr, angles, flags=0, poly=0x07):
    """Командный кадр Pi → Uno, 9 байт: 0xA5, vL(int8), vR(int8), θ1..θ4, флаги, CRC8."""
    body = struct.pack('<BbbBBBBB', 0xA5, int(vl), int(vr), *[int(a) for a in angles], int(flags))
    return body + bytes([crc8(body, poly)])


def tel_5b(sonar_mm, gz_dps, accel_mg, v_mm_s, status, vbat_dv, poly=0x07):
    """Кадр 0x5B, 23 байта: сонары (мм), гироскоп z (0,1 °/с), акселерометр (мг),
    скорости бортов (мм/с), статус, напряжение батареи (0,1 В), резерв."""
    body = struct.pack('<BHHHhhhhhhBBB', 0x5B, *sonar_mm, gz_dps, *accel_mg, *v_mm_s, status, vbat_dv, 0)
    return body + bytes([crc8(body, poly)])


def tel_5c(counts, v_mm_s, flags, poly=0x07):
    """Кадр 0x5C, 19 байт: счётчики энкодеров (младшие 16 бит) и скорости четырёх колёс."""
    body = struct.pack('<BHHHHhhhhB', 0x5C, *[c & 0xFFFF for c in counts], *v_mm_s, flags)
    return body + bytes([crc8(body, poly)])


def tel_5d(settings, poly=0x07):
    """Кадр 0x5D, 30 байт: настройки (28 байт)."""
    body = bytes([0x5D]) + bytes(settings[:28])
    return body + bytes([crc8(body, poly)])


def parse_telemetry(rx, poly=0x07):
    """Разбор потока телеметрии: список (тип, тело). Байты обработанных кадров удаляются."""
    sizes = {0x5B: 23, 0x5C: 19, 0x5D: 30}
    out = []
    while rx:
        i = next((k for k, b in enumerate(rx) if b in sizes), None)
        if i is None:
            rx.clear()
            break
        if i:
            del rx[:i]
        n = sizes[rx[0]]
        if len(rx) < n:
            break
        frame = bytes(rx[:n])
        if crc8(frame[:-1], poly) == frame[-1]:
            out.append((frame[0], frame[1:-1]))
            del rx[:n]
        else:
            del rx[:1]
    return out


class SerialLink:
    """Канал USB-CDC с задержкой доставки (опрос USB раз в 1 мс плюс передача кадра)."""

    def __init__(self, delay):
        self.delay = delay
        self.baud = None
        self.until = 0.
        self.q = []

    def send(self, t, data):
        if self.baud:
            self.until = max(t, self.until) + 10 * len(data) / self.baud
            t = self.until
        due = t + self.delay
        self.q.append((max(due, self.q[-1][0]) if self.q else due, bytes(data)))

    def clear(self):
        self.q.clear()
        self.until = 0.

    def poll(self, t):
        due = [d for tt, d in self.q if tt <= t + 1e-12]
        if due:
            self.q = [x for x in self.q if x[0] > t + 1e-12]
        return due


class I2CBus:
    def __init__(self):
        self.dev = {}

    def attach(self, addr, dev):
        self.dev[addr] = dev

    def scan(self):
        return sorted(self.dev)

    def write(self, addr, data):
        d = self.dev.get(addr)
        return bool(d and d.i2c_write(bytes(data)))

    def read(self, addr, reg, n):
        d = self.dev.get(addr)
        return d.i2c_read(reg, n) if d else None


class PCA9685:
    """Драйвер ШИМ PCA9685: 16 каналов по 12 бит, частота задаётся предделителем."""

    def __init__(self, prescale=121, osc_hz=25e6):
        self.regs = bytearray(256)
        self.regs[0x00] = 0x01
        self.prescale = prescale
        self.period = 4096 * (prescale + 1) / osc_hz
        self.latched = [0.0] * 16
        self.next_period = 0.0

    def i2c_write(self, data):
        reg = data[0]
        for byte in data[1:]:
            self.regs[reg] = byte
            reg = (reg + 1) & 0xFF
        if data[0] == 0xFE and len(data) > 1:
            self.prescale = data[1]
            self.period = 4096 * (self.prescale + 1) / 25e6
        return True

    def i2c_read(self, reg, n):
        return bytes(self.regs[(reg + k) & 0xFF] for k in range(n))

    def set_pulse(self, ch, pulse_ms):
        """Записать длительность импульса канала, как это делает прошивка Uno."""
        off = int(round(pulse_ms / 20.0 * 4096)) & 0xFFF
        base = 0x06 + 4 * ch
        self.regs[base], self.regs[base + 1] = 0, 0
        self.regs[base + 2], self.regs[base + 3] = off & 0xFF, off >> 8

    def step(self, t):
        """На границе периода зафиксировать импульсы всех каналов."""
        if t + 1e-12 >= self.next_period:
            for ch in range(16):
                base = 0x06 + 4 * ch
                on = self.regs[base] | (self.regs[base + 1] & 0x0F) << 8
                off = self.regs[base + 2] | (self.regs[base + 3] & 0x0F) << 8
                self.latched[ch] = ((off - on) % 4096) / 4096.0 * self.period * 1000.0
            self.next_period += self.period

    def pulse_ms(self, ch):
        return self.latched[ch]


class MPU6050:
    """Датчик движения MPU-6050 (модуль GY-521): акселерометр и гироскоп."""

    def __init__(self):
        self.gz_dps = 0.0
        self.accel_mg = (0.0, 0.0, 1000.0)

    def i2c_write(self, data):
        return True

    def i2c_read(self, reg, n):
        if reg == 0x75:
            return (bytes([0x68]) + bytes(255))[:n]
        block = struct.pack('>hhhhhhh', int(self.accel_mg[0] * 16.384), int(self.accel_mg[1] * 16.384),
                            int(self.accel_mg[2] * 16.384), 0, 0, 0, int(self.gz_dps * 131.0))
        off = reg - 0x3B
        if off < 0 or off + n > len(block):
            return bytes(n)
        return block[off:off + n]


class ADS1115:
    """АЦП ADS1115: четыре однополярных входа, PGA ±6,144 В, 16 бит."""

    def __init__(self):
        self.vin = [0.0] * 4
        self.cfg = 0x8583
        self.conv = 0

    def i2c_write(self, data):
        if data[0] == 0x01 and len(data) >= 3:
            self.cfg = (data[1] << 8) | data[2]
            mux = (self.cfg >> 12) & 0x07
            ch = mux - 4 if 4 <= mux <= 7 else 0
            self.conv = max(-32768, min(32767, int(round(self.vin[ch] / 6.144 * 32768))))
        return True

    def i2c_read(self, reg, n):
        if reg == 0x00:
            return (struct.pack('>h', self.conv) + bytes(255))[:n]
        if reg == 0x01:
            return (struct.pack('>H', self.cfg) + bytes(255))[:n]
        return bytes(n)


class Uno:
    """Модель прошивки исполнительного контроллера (Arduino Uno, robot_uno_usb_ver_7).

    Индексы колёс в списке wheels: 0 — переднее левое, 1 — переднее правое,
    2 — заднее левое, 3 — заднее правое. Борта: левый (0, 2), правый (1, 3).
    """

    SERVO_CH = (11, 4, 8, 6)                 # каналы PCA9685: поворот, нижний, средний, захват
    JOINTS = ('base', 'lower', 'middle', 'gripper')
    FB_TOL = {'deg': 3.0, 'cm': 0.2}         # допуски «Положение достигнуто» (phy199)

    def __init__(self, P, wheels, i2c, pca, mpu, adc=None, pots=None, link_up=None,
                 enc_invert=(0, 1, 0, 1), invert_r=True):
        self.P, self.wheels, self.i2c, self.pca, self.mpu = P, wheels, i2c, pca, mpu
        self.adc, self.pots, self.link_up = adc, pots or {}, link_up
        self.enc_invert, self.invert_r = enc_invert, invert_r
        self.rx = bytearray()
        self.sonar_mm = (0, 0, 0)
        self.sonar_stop = (False, False, False)
        self.manual_drive = None
        self.drive_locked = False
        self.drive_after = None
        self.braking = False
        self.setpoint = [0.0, 0.0]
        self.servo_cmd = [90, 90, 90, 90]
        self.point_1010 = False
        self.flags = 0
        self.last_cmd = -1e9
        self.out = [dict(u=0.0, duty=0.0, fwd=True), dict(u=0.0, duty=0.0, fwd=True)]
        self.integ = [0.0, 0.0]
        self.err_prev = [0.0, 0.0]
        self.v_meas = [0.0, 0.0]
        self.enc_prev = [w.counts for w in wheels]
        self.enc_count = [0, 0, 0, 0]
        self.stall_t = [0.0] * 4
        self.enc_ok = [True] * 4
        self.corr = [0.0] * 4
        self._prev_meas = [None] * 4
        self._settled = [0.0] * 4
        self.meas = [None] * 4
        self.dev = [0.0] * 4
        self.reached = False
        self.diag = set()
        self.next_ctrl = 0.0
        self.next_tel = [0.0, 0.0, 0.0]
        self.crc_errors = 0
        self.frames_ok = 0
        self.wd_trips = 0
        self._wd = False
        self.t = 0.0
        self.sent = []

    # ---- приём команд
    def feed(self, data):
        self.rx += data

    def _parse(self):
        n = int(self.P('protocol.cmd_bytes'))
        poly = self.P('protocol.crc_poly')
        while True:
            i = self.rx.find(0xA5)
            if i < 0:
                self.rx.clear()
                return
            if i:
                del self.rx[:i]
            if len(self.rx) < n:
                return
            frame = bytes(self.rx[:n])
            if crc8(frame[:n - 1], poly) == frame[n - 1]:
                _, vl, vr, a1, a2, a3, a4, fl = struct.unpack('<BbbBBBBB', frame[:8])
                self.setpoint = [float(vl), float(vr)]
                self.servo_cmd = [a1, a2, a3, a4]
                self.flags = fl
                self.last_cmd = self.t
                self.frames_ok += 1
                del self.rx[:n]
            else:
                self.crc_errors += 1
                del self.rx[:1]

    @property
    def front_blocked(self):
        return any(self.sonar_stop)

    def stop_drive(self):
        self.drive_locked = True
        self.manual_drive = None
        self._zero_drive()

    def _zero_drive(self):
        for i in (0, 1):
            self.setpoint[i] = self.integ[i] = self.err_prev[i] = 0.0
            self.out[i].update(u=0.0, duty=0.0, fwd=True)

    # ---- цикл управления
    def step(self, t, *, brake_on_zero=False):
        self.t = t
        self._parse()
        # Traction stays off even between PID ticks. Wheel feedback,
        # arm control, watchdog and telemetry still run while stopped.
        if self.drive_locked:
            self.stop_drive()
        elif self.drive_after is not None and t < self.drive_after:
            self.setpoint = [0., 0.]
        elif self.front_blocked and not drive_allowed(self.sonar_stop, *self.setpoint):
            # Check the actual USB frame too, including commands sent before a new echo.
            self.stop_drive()
        elif self.drive_after is not None and any(self.setpoint):
            # Keep both outputs off until a fresh movement frame arrives.
            # Otherwise feedback on the zero setpoint could turn the motors on.
            self.drive_after = None
        # Stop traction as soon as the zero frame arrives. Hold the passive
        # brake until the next PID tick with a fresh, nonzero drive command.
        if not brake_on_zero:
            self.braking = False
        elif not any(self.setpoint) and not self.braking:
            self._zero_drive()
            self.braking = True
        dt = self.P('pid.dt')
        if t + 1e-12 < self.next_ctrl:
            return
        self.next_ctrl += dt
        if t - self.last_cmd > self.P('watchdog_ms') / 1000.0:
            self.setpoint = [0.0, 0.0]
            if not self._wd and self.frames_ok:
                self._wd = True
                self.wd_trips += 1
        else:
            self._wd = False
        self._wheels(dt)
        self.braking = brake_on_zero and not any(self.setpoint)
        if self._wd:
            # watchdog: ШИМ колёс = 0, интегратор ПИД сброшен, серво держат позу
            self.integ = [0.0, 0.0]
            self.err_prev = [0.0, 0.0]
            self.out = [dict(u=0.0, duty=0.0, fwd=True), dict(u=0.0, duty=0.0, fwd=True)]
        elif not self.braking and not self.drive_locked and self.drive_after is None:
            self._pid(dt)
        self._servos()
        self._telemetry()

    def _wheels(self, dt):
        n_rev = 2.0 * self.P('motor.ppr') * self.P('motor.gear')
        d = self.P('wheel.d')
        v = []
        for k, w in enumerate(self.wheels):
            raw = w.counts
            dn = raw - self.enc_prev[k]
            self.enc_prev[k] = raw
            if self.enc_invert[k]:
                dn = -dn
            self.enc_count[k] += dn
            side = 0 if k in (0, 2) else 1
            if abs(self.setpoint[side]) > 0.5 and dn == 0:
                self.stall_t[k] += dt
            else:
                self.stall_t[k] = 0.0
            self.enc_ok[k] = self.stall_t[k] < 2.0
            if not self.enc_ok[k]:
                self.diag.add('D-09')
            v.append(math.pi * d * dn / (n_rev * dt))
        for s, (a, b) in enumerate(((0, 2), (1, 3))):
            ok = [self.enc_ok[a], self.enc_ok[b]]
            if all(ok):
                vm = (v[a] + v[b]) / 2.0
            elif any(ok):
                vm = v[a] if ok[0] else v[b]
            else:
                vm = 0.0
            self.v_meas[s] = vm
        self._wheel_v = v

    def _pid(self, dt):
        kp, ki, kd = self.P('pid.kp'), self.P('pid.ki'), self.P('pid.kd')
        umax = self.P('pid.out_max')
        vmax = self.P('v_max')
        for s in (0, 1):
            e = self.setpoint[s] - 100.0 * self.v_meas[s] / vmax
            integ = self.integ[s] + e * dt
            u = kp * e + ki * integ + kd * (e - self.err_prev[s]) / dt
            if u > umax:
                u, integ = umax, self.integ[s]
            elif u < -umax:
                u, integ = -umax, self.integ[s]
            self.integ[s], self.err_prev[s] = integ, e
            fwd = u >= 0.0
            if s == 1 and self.invert_r:
                fwd = not fwd
            self.out[s] = dict(u=u, duty=abs(u) / umax, fwd=fwd)

    def _servos(self):
        """Команды углов → импульсы PCA9685 (с поправкой по обратной связи, если она есть)."""
        if self.point_1010:
            # В POINT_GRASP контур замкнут на Pi. Повторяем целочисленный map() Uno.
            for ch, q in zip(self.SERVO_CH, self.servo_cmd):
                ticks = 102 + 410 * int(q) // 180
                self.pca.set_pulse(ch, ticks * 20.0 / 4096)
            return
        if self.adc is not None:
            self._feedback()
        for k, ch in enumerate(self.SERVO_CH):
            ang = max(0.0, min(180.0, self.servo_cmd[k] + self.corr[k]))
            self.pca.set_pulse(ch, 0.5 + ang / 90.0)

    def _feedback(self):
        """Опрос ADS1115 (4 канала) и коррекция по отклонению фактического положения."""
        vdd = self.P('buck.v_out')
        dt = self.P('pid.dt')
        reached = True
        for ch, joint in enumerate(self.JOINTS):
            spec = self.pots.get(joint)
            if spec is None:
                continue
            cfg = ((4 + ch) << 12) | (1 << 9) | (1 << 7) | (7 << 5) | 3
            self.i2c.write(self.P('ads1115.addr'), [0x01, cfg >> 8, cfg & 0xFF])
            raw = struct.unpack('>h', self.i2c.read(self.P('ads1115.addr'), 0x00, 2))[0]
            frac = raw / 32768.0 * 6.144 / vdd
            if frac <= 0.001 or frac >= 0.999:
                self.diag.add('D-11')
            lo, hi, unit = spec['lo'], spec['hi'], spec['unit']
            meas = lo + frac * (hi - lo)
            prev = self._prev_meas[ch]
            res = 0.3 if unit == 'deg' else 0.02
            if prev is not None and abs(meas - prev) < res:
                self._settled[ch] += dt
            else:
                self._settled[ch] = 0.0
            self._prev_meas[ch] = meas
            self.meas[ch] = meas
            if ch == 0:
                continue
            dev = (self.servo_cmd[ch] - self.meas[ch]) if unit == 'deg' else (self.servo_cmd[ch] / 180.0 * hi - self.meas[ch])
            self.dev[ch] = dev
            lim = self.FB_TOL[unit]
            if abs(dev) > lim:
                reached = False
            # интегральная подстройка команды (phy191): только после успокоения привода (100 мс без движения)
            # и при отклонении больше половины допуска; во время движения команда не трогается
            if self._settled[ch] >= 0.1 and abs(dev) > 0.5 * lim:
                step = 0.5 * dev * dt
                if unit == 'cm':
                    step = step / hi * 180.0
                self.corr[ch] = max(-10.0, min(10.0, self.corr[ch] + step))
        self.reached = reached

    def _telemetry(self):
        if self.link_up is None:
            return
        poly = self.P('protocol.crc_poly')
        t = self.t
        if t + 1e-12 >= self.next_tel[0]:
            self.next_tel[0] += 0.020
            gz = int(round(self.mpu.gz_dps * 10))
            self.link_up.send(t, tel_5b(self.sonar_mm, gz, tuple(int(a) for a in self.mpu.accel_mg),
                                        (int(round(self.v_meas[0] * 1000)), int(round(self.v_meas[1] * 1000))),
                                        self.status(), 0, poly))
        if t + 1e-12 >= self.next_tel[1]:
            self.next_tel[1] += 0.050
            v_mm = [int(round(x * 1000)) for x in self._wheel_v]
            self.link_up.send(t, tel_5c(self.enc_count, v_mm, self.status(), poly))
        if t + 1e-12 >= self.next_tel[2]:
            self.next_tel[2] += 1.0
            g = lambda x: int(round(x * 100)) & 0xFFFF
            settings = [g(self.P('pid.kp')) & 0xFF, g(self.P('pid.kp')) >> 8, g(self.P('pid.ki')) & 0xFF, g(self.P('pid.ki')) >> 8,
                        g(self.P('pid.kd')) & 0xFF, g(self.P('pid.kd')) >> 8] * 2
            settings += [sum(1 << k for k, inv in enumerate(self.enc_invert) if inv), 0, 0, int(self.invert_r),
                         1, 0, 0x2C, 0x01, 0x14, 0x00, 0xC8, 0x03, int(self.P('servo360.stop_deg')), 0, 0, 0, 0, 0, 0, 0]
            self.link_up.send(t, tel_5d(settings, poly))

    def status(self):
        s = 0
        if self._wd:
            s |= 0x01
        if not all(self.enc_ok):
            s |= 0x02
        if self.adc is not None and self.reached:
            s |= 0x04
        if self.diag:
            s |= 0x08
        return s


class Pi:
    """Бортовой компьютер: отправляет командные кадры и разбирает телеметрию."""

    def __init__(self, P, link_down, link_up, period=0.02):
        self.P, self.link_down, self.link_up, self.period = P, link_down, link_up, period
        self.vl = self.vr = 0
        self.angles = [90, 90, 90, 90]
        self.flags = 0
        self.mute = False
        self.offline = False             # связь прервана (Pi отключён по провалу питания или перезагружается)
        self.rx = bytearray()
        self.frames = {0x5B: 0, 0x5C: 0, 0x5D: 0}
        self.last = {}
        self.sent = 0
        self.next_tx = 0.0

    def step(self, t):
        for data in self.link_up.poll(t):
            self.rx += data
        for kind, body in parse_telemetry(self.rx, self.P('protocol.crc_poly')):
            self.frames[kind] += 1
            if kind == 0x5B:
                u = struct.unpack('<HHHhhhhhhBBB', body)
                self.last.update(sonar=(u[0], u[1], u[2]), gz=u[3] / 10.0, v=(u[7] / 1000.0, u[8] / 1000.0), status=u[9])
            elif kind == 0x5C:
                u = struct.unpack('<HHHHhhhhB', body)
                self.last.update(counts=u[0:4], wheel_v=[x / 1000.0 for x in u[4:8]])
        if not self.mute and not self.offline and t + 1e-12 >= self.next_tx:
            self.link_down.send(t, cmd_frame(self.vl, self.vr, self.angles, self.flags, self.P('protocol.crc_poly')))
            self.sent += 1
            self.next_tx += self.period
