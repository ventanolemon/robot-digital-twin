"""Independent Uno protocol. Wheel bytes are constants, never function arguments."""
import os
import struct
import threading
import time

from motion import HOME, ROT_STOP, limits_from_config, number, validate_base, validate_pose


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 255 if c & 128 else (c << 1) & 255
    return c


def arm_packet(pose, limits=((13, 167), (13, 167), (26, 124)), base=ROT_STOP):
    pose = validate_pose(pose, limits)
    angles = tuple(round(v) for v in pose)
    validate_pose(angles, limits)
    # A5, left=0, right=0, CH11, CH4, CH8, CH6, flags=PID_OFF, CRC8.
    body = struct.pack('<BbbBBBBB', 0xA5, 0, 0, validate_base(base), *angles, 0x01)
    return body + bytes([crc8(body)])


class TelemetryParser:
    LENGTHS = {0x5B: 23, 0x5C: 19, 0x5D: 30, 0x5E: 6, 0x5F: 7}

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        statuses = []
        while self.buf:
            start = self.buf[0]
            lengths = (11, 7) if start == 0x5A else (self.LENGTHS.get(start, 0),)
            if lengths == (0,):
                del self.buf[0]
                continue
            length = next((n for n in lengths if len(self.buf) >= n
                           and crc8(self.buf[:n-1]) == self.buf[n-1]), None)
            if length is None:
                if len(self.buf) < max(lengths):
                    break
                del self.buf[0]
                continue
            frame = bytes(self.buf[:length])
            del self.buf[:length]
            if start == 0x5B:
                statuses.append(frame[19])
            elif start == 0x5A:
                statuses.append(frame[length-2])
        return statuses


def find_port():
    from serial.tools import list_ports
    candidates = []
    for p in list_ports.comports():
        if p.vid in (0x2341, 0x2A03, 0x1A86, 0x0403):
            if (p.vid, p.pid) not in ((0x1A86, 0x55D3), (0x1A86, 0x55D4)):
                candidates.append(p.device)
    if len(candidates) != 1:
        raise RuntimeError(f'Arduino: найдено подходящих портов {len(candidates)}. '
                           'Укажите --port /dev/serial/by-id/...; список: --list-ports')
    return candidates[0]


class UnoLink:
    def __init__(self, cfg, arm_cfg, port=None, serial_factory=None):
        if cfg['baud'] != 115200:
            raise ValueError('Прошивка Uno ожидает baud=115200')
        self.period = 1 / number(cfg['rate_hz'], 'rate_hz', 10, 40)
        self.tlm_timeout = number(cfg['telemetry_timeout_s'], 'telemetry_timeout_s', 0.2, 3)
        self.command_timeout = number(cfg['command_timeout_s'], 'command_timeout_s', 0.1, 0.5)
        boot_wait = number(cfg['boot_wait_s'], 'boot_wait_s', 0, 5)
        self.limits = limits_from_config(arm_cfg)
        self.pose = validate_pose(HOME, self.limits)
        self.base, self.base_until = ROT_STOP, 0.0
        self.error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.thread = None
        self.ser = None
        self.parser = TelemetryParser()
        self.port = port or cfg['port']
        if self.port == 'auto':
            self.port = find_port()
        if serial_factory is None:
            import serial
            serial_factory = serial.Serial
        kwargs = dict(port=self.port, baudrate=115200, timeout=0, write_timeout=0.1)
        if os.name == 'posix':
            kwargs['exclusive'] = True
        try:
            self.ser = serial_factory(**kwargs)
            time.sleep(boot_wait)
            self.ser.reset_input_buffer()
            # First verify that this is an Uno speaking the expected telemetry protocol.
            end = time.monotonic() + self.tlm_timeout
            while time.monotonic() < end:
                data = self.ser.read(min(4096, self.ser.in_waiting))
                if self.parser.feed(data):
                    break
                time.sleep(0.01)
            else:
                raise RuntimeError('Нет корректной телеметрии Uno. Команды руки не отправлялись.')
            self.last_telemetry = self.last_command = self.started = time.monotonic()
            self.thread = threading.Thread(target=self._run, name='Test_Manip-Uno', daemon=True)
            self.thread.start()
        except BaseException:
            if self.ser is not None:
                self.ser.close()
            raise

    def check(self):
        if self.error is not None:
            raise RuntimeError(f'Связь с Arduino остановлена: {self.error}')

    def command(self, pose, base=ROT_STOP):
        self.check()
        pose = validate_pose(pose, self.limits)
        base = validate_base(base)
        with self._lock:
            self.pose, self.last_command = pose, time.monotonic()
            # A base pulse must be renewed by the main loop, at least every 120 ms.
            self.base, self.base_until = base, self.last_command + 0.12

    def _run(self):
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                with self._lock:
                    pose, updated = self.pose, self.last_command
                    base = self.base if now <= self.base_until else ROT_STOP
                if now - updated > self.command_timeout:
                    raise RuntimeError('Основной цикл перестал обновлять команды; движение остановлено')
                data = self.ser.read(min(4096, self.ser.in_waiting))
                statuses = self.parser.feed(data)
                if statuses:
                    self.last_telemetry = now
                    if now - self.started > 0.5 and statuses[-1] & 0x01:
                        raise RuntimeError('Uno сообщает watchdog: команды не доходят')
                if now - self.last_telemetry > self.tlm_timeout:
                    raise RuntimeError('Пропала телеметрия Uno')
                packet = arm_packet(pose, self.limits, base)
                if self.ser.write(packet) != len(packet):
                    raise RuntimeError('Неполная запись команды в USB')
                self._stop.wait(self.period)
        except Exception as exc:
            self.error = exc
            self._stop.set()
            self._send_stop()

    def _send_stop(self):
        try:
            self.ser.write(arm_packet(self.pose, self.limits, ROT_STOP))
        except Exception:
            pass  # Disconnected Uno falls back to its own 300 ms watchdog.

    def close(self):
        # Do not move HOME or open the gripper on an error/Ctrl+C.
        self._stop.set()
        if self.thread is not None:
            self.thread.join(timeout=1)
        if self.ser is not None:
            self._send_stop()
            self.ser.close()
            self.ser = None
