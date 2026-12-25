"""Physical demo18 host. One thread owns the serial port and every output.

Camera is a nonblocking reader of the latest frame's results. Time is monotonic
seconds on the Pi for both serial and camera data. Opening USB can reset Uno.
"""

import math
import time
from collections import deque
from statistics import median
from threading import Event, Lock, Thread

from .profile import ARM_MODES, MODES, checked, load_profile, missing

__all__ = ["Controller", "load_profile", "open_port"]

MM_PER_TICK = math.pi * 72 / 469
# Physical carry18 auto50/53. CH8 is deliberately absent from these constants.
RAISED, SEATED, APERTURE, CONTACT = 165, 1704, 2415, 2685
HIGH_US, LOW_US, OPEN_US = 449, 1731, 1117
CLOSE_STEPS = (1025, 995, 965, 935, 905, 875)


def open_port(path):
    """Open once, exclusively, only with supported arm and drive supply off."""
    import serial

    port = serial.Serial(path, 115200, timeout=.095, write_timeout=.075, exclusive=True)
    try:
        time.sleep(2.2)
        port.reset_input_buffer()
        return port
    except BaseException:
        port.close()
        raise


class Interrupted(Exception):
    pass


def toward(start, end, step):
    return max(start - step, min(end, start + step))


class Controller:
    """Call start once, run a single mode, inspect snapshots, then stop and close."""

    def __init__(self, port, profile, camera=None, clock=time.monotonic, sleep=time.sleep):
        self._port, self._profile = port, checked(profile)
        self._camera, self._clock, self._sleep = camera, clock, sleep
        self._lock = Lock()
        self._shutdown, self._stop = Event(), Event()
        self._worker = Thread(target=self._service, name="demo18-usb", daemon=True)
        self._pending = None
        self._mv = [None] * 3
        self._target = [RAISED, profile["elbow_extended_mv"], APERTURE]
        self._us = [None] * 3
        self._at = self._ms = self._status_at = self._hold_until = None
        self._scans = deque(maxlen=5)
        self._events = deque(maxlen=64)
        self._left = self._right = 0
        self._base_left = self._base_right = 0
        self._drive = self._turn = False
        self._mode, self._phase, self._state = "", "connecting", ""
        self._error = ""
        self._active = self._spent = self._armed = self._posing = self._submitted = False
        self._bad, self._strict = False, 0
        self._accepted = None
        self._view = None
        self._deadline = None
        self._publish()

    def start(self):
        self._worker.start()

    def snapshot(self):
        # JSON-safe values, no USB I/O from the web thread.
        with self._lock:
            data, at, status = self._latest
            age = None if at is None else round((self._clock() - at) * 1000)
            data = dict(data, age_ms=age)
            if (self._submitted or self._stop.is_set() or status is None
                    or self._clock() - status > .18):
                data["ready"] = []
            return data

    def run(self, mode, confirm=False):
        if confirm is not True:
            raise ValueError("Подтвердите свободную зону, страховку руки и доступ к отключению")
        if mode not in MODES:
            raise ValueError("Неизвестный режим")
        with self._lock:
            data, _, status = self._latest
            if self._submitted or self._stop.is_set() or mode not in data["ready"]:
                raise RuntimeError(data["reasons"].get(mode) or "Запуск недоступен")
            if status is None or self._clock() - status > .18:
                raise RuntimeError("Нет свежего ответа контроллера")
            self._submitted = True
            self._pending = mode

    def stop(self):
        """Latch immediately. The sole USB owner sends STOP; no automatic retry."""
        self._stop.set()

    def close(self):
        self.stop()
        self._shutdown.set()
        if self._worker.is_alive():
            self._worker.join(timeout=1)
        if self._worker.is_alive():
            raise RuntimeError("Нет подтверждения STOP. Отключите питание приводов")
        self._port.close()

    def _spread(self):
        if len(self._scans) < 5:
            return [None] * 3
        return [max(col) - min(col) for col in zip(*self._scans)]

    def _reason(self, mode):
        if self._active or self._spent or self._stop.is_set() or self._state != "IDLE":
            return "Пуск разрешён один раз из IDLE"
        if self._drive or self._turn:
            return "Неожиданное движение по статусу Uno"
        reason = missing(self._profile, mode)
        if reason or mode not in ARM_MODES:
            return reason
        return self._start_pose_error()

    def _start_pose_error(self):
        if not self._stable():
            return "Нужны пять свежих замеров с разбросом до 12 мВ"
        shoulder, elbow, jaw = map(median, zip(*self._scans))
        if abs(elbow - self._profile["elbow_extended_mv"]) > 12:
            return "CH8 вне контрольной точки разложенного локтя"
        if not 150 <= shoulder <= 194:
            return "CH4 вне верхней исходной позы"
        if not (1854 <= jaw <= 1878 or 2400 <= jaw <= 2430):
            return "CH6 вне исходной позы или апертуры"
        return ""

    def _stable(self):
        return (len(self._scans) == 5 and self._clock() - self._at <= .18
                and max(self._spread()) <= 12)

    def _publish(self):
        reasons = {mode: self._reason(mode) for mode in MODES}
        countdown = (max(0, round(self._hold_until - self._clock(), 1))
                     if self._hold_until is not None else None)
        ticks = self._left - self._base_left + self._right - self._base_right
        data = dict(mode=self._mode, phase=self._phase, state=self._state,
                    active=self._active, error=self._error, reasons=reasons,
                    ready=[m for m in MODES if not reasons[m]],
                    mv=list(self._mv), us=list(self._us), target_mv=list(self._target),
                    spread8=self._spread()[1], scan_ms=self._ms,
                    left=self._left, right=self._right, drive=self._drive, turn=self._turn,
                    mm=round(ticks * MM_PER_TICK / 2, 1), hold_remaining_s=countdown,
                    events=list(self._events), camera=self._view)
        with self._lock:
            self._latest = data, self._at, self._status_at

    def _mark(self, phase):
        self._phase = phase
        self._events.append(dict(phase=phase, t=round(self._clock(), 3),
                                 scan_ms=self._ms, mv=list(self._mv), us=list(self._us),
                                 left=self._left, right=self._right))
        self._publish()

    def _exchange(self, command):
        buf = (command + "\n").encode("ascii")
        if self._port.write(buf) != len(buf):
            raise RuntimeError("Неполная запись USB")
        line = self._port.readline()
        if not line.endswith(b"\n") or len(line) > 120:
            raise RuntimeError(f"Нет полного ответа Uno на {command.split()[0]}")
        return line.decode("ascii").strip()

    def _check_stop(self):
        if self._stop.is_set():
            raise Interrupted
        if self._deadline is not None and self._clock() >= self._deadline:
            raise RuntimeError("Истекло время сценария")

    def _command(self, command):
        self._check_stop()
        reply = self._exchange(command)
        if reply != "OK":
            raise RuntimeError(f"{command.split()[0]} отклонено: {reply}")

    def _observe(self):
        self._view = None
        if self._camera is None:
            return
        try:
            row = self._camera()
            if (row and type(row["t"]) in (int, float) and
                    0 <= self._clock() - row["t"] <= .25):
                self._view = dict(row)
        except (ValueError, TypeError, KeyError, RuntimeError, OSError):
            pass  # Camera not ready. Never consume the previous frame as a new one.

    def _read(self):
        fields = self._exchange("STATUS").split()
        if len(fields) != 10 or fields[0] != "S" or fields[1] not in (
                "IDLE", "ARMED", "HOLD", "DONE", "FAULT"):
            raise RuntimeError("Неизвестный ответ STATUS")
        ms, m4, m8, m6, left, right, drive, turn = map(int, fields[2:])
        if (not 0 <= ms <= 0xffffffff or max(abs(left), abs(right)) >= 2**31 or
                drive not in (0, 1) or turn not in (0, 1) or
                not all(-1 <= value <= 6144 for value in (m4, m8, m6))):
            raise RuntimeError("Повреждены данные STATUS")
        self._state = fields[1]
        self._left, self._right = left, right
        self._drive, self._turn = bool(drive), bool(turn)
        self._mv = [v if v >= 0 else None for v in (m4, m8, m6)]
        fresh = ms != self._ms
        now = self._status_at = self._clock()
        if not self._active and not self._spent:
            self._base_left, self._base_right = left, right
        if fresh:
            if self._ms is not None and (ms - self._ms) % (1 << 32) > 180:
                self._scans.clear()
                if self._posing:
                    raise RuntimeError("Пропущена серия замеров АЦП")
            self._ms, self._at = ms, now
            if all(v is not None and 10 <= v <= 5099 for v in self._mv):
                self._scans.append(self._mv)
            else:
                self._scans.clear()
        elif now - self._at > .18:
            self._scans.clear()
            if self._posing:
                raise RuntimeError("Старые значения АЦП")
        return fresh

    def _poll(self):
        self._check_stop()
        self._sleep(.019)
        self._check_stop()
        fresh = self._read()
        if self._state != ("HOLD" if self._phase == "hold" else "ARMED"):
            cause = self._exchange("WHY") if self._state == "FAULT" else ""
            raise RuntimeError(("Uno перешла в " + self._state + " " + cause).strip())
        if (self._drive and self._phase != "drive") or (self._turn and self._phase != "turn"):
            raise RuntimeError("Непредусмотренное движение")
        self._observe()
        if fresh and self._posing:
            self._guard()
        self._publish()
        self._check_stop()
        return fresh

    def _guard(self):
        """No pose progression on a bad scan. A second bad channel or scan stops."""
        a, b, c = self._mv
        bad = []
        if b is None or abs(b - self._target[1]) > 30:
            bad.append("CH8")
        if self._phase in ("lower", "lift"):
            shoulder = (120, 1722)
        elif self._target[0] == SEATED:
            shoulder = (1686, 1722)
        else:
            shoulder = (120, 216)
        if a is None or not shoulder[0] <= a <= shoulder[1]:
            bad.append("CH4")
        if self._phase in ("prepare", "release"):
            jaw = (1818, 2460 if self._phase == "prepare" else 2850)
        elif self._phase == "close":
            jaw = (2388, 2730)
        elif self._target[2] == CONTACT:
            jaw = (2520, 2850)
        else:
            jaw = (2388, 2442)
        if c is None or not jaw[0] <= c <= jaw[1]:
            bad.append("CH6")
        if self._accepted is not None:
            for name, index in (("CH4", 0), ("CH6", 2)):
                if name not in bad and abs(self._mv[index] - self._accepted[index]) > 150:
                    bad.append(name)
        if bad:
            if self._bad or self._strict or len(bad) > 1:
                raise RuntimeError("Отклонение обратной связи " + ", ".join(bad))
            self._bad = True
            self._scans.clear()
        elif self._bad:
            self._strict, self._bad = 5, False
        else:
            self._strict = max(0, self._strict - 1)
        if not bad:
            self._accepted = self._mv

    def _wait(self, duration, *, settle=False):
        start, scans = self._clock(), 0
        while True:
            if self._poll():
                scans = 0 if self._bad else scans + 1
            elapsed = self._clock() - start
            if (elapsed >= duration and scans >= (5 if settle else 1)
                    and not self._bad and self._strict < 5 and (not settle or self._stable())):
                return
            if elapsed > duration + .8:
                raise RuntimeError("Нет устойчивой обратной связи " + self._phase)

    def _pose(self, shoulder, jaw):
        b = self._profile["elbow_hold_us"]
        if self._posing and max(abs(self._us[0] - shoulder), abs(self._us[2] - jaw)) > 35:
            raise RuntimeError("Превышен шаг движения")
        self._command(f"POSE {shoulder} {b} {jaw}")
        if not self._posing:
            self._accepted = self._mv
        self._us = [shoulder, b, jaw]
        self._posing = True

    def _jaw(self, target, stride):
        anchor, pulse = self._mv[2], self._us[2]
        direction = 1 if target < pulse else -1
        while self._us[2] != target:
            self._pose(self._us[0], toward(self._us[2], target, stride))
            self._wait(.06)
            progress = direction * (self._mv[2] - anchor)
            if progress < -15:
                raise RuntimeError("CH6 движется в обратную сторону")
            if progress >= 9:
                anchor, pulse = self._mv[2], self._us[2]
            elif abs(self._us[2] - pulse) >= 92 and self._us[2] != target:
                raise RuntimeError("Нет хода CH6")

    def _prepare(self):
        # Start at the manually deployed elbow, not the old folded HOME (705 mV).
        self._mark("prepare")
        # First segment of the measured carry18 SHOULDER curve. The archived
        # 162 mV start gives 455 us, then 449 us holds the lifted position.
        start_shoulder = HIGH_US + round(max(0, self._mv[0] - 156) * 61 / 64)
        start_jaw = 1610 if self._mv[2] < 2000 else OPEN_US
        self._pose(start_shoulder, start_jaw)
        self._wait(.18, settle=True)
        while self._us[0] != HIGH_US:
            self._pose(toward(self._us[0], HIGH_US, 18), start_jaw)
            self._wait(.06)
        self._jaw(OPEN_US, 23)
        self._wait(.18, settle=True)
        if not (150 <= self._mv[0] <= 194 and 2400 <= self._mv[2] <= 2430):
            raise RuntimeError("Стартовая поза не подтверждена")
        self._mark("prepared")

    def _near(self):
        return self._view is not None and self._view.get("near") is True

    def _advance(self):
        p = self._profile
        ticks = min(620, round(p["travel_mm"] / MM_PER_TICK))
        self._mark("drive")
        if self._near():
            self._mark("near")
            return
        start = self._clock()
        self._base_left, self._base_right = self._left, self._right
        self._command(f"DRIVE {p['drive_pwm']} {ticks} {p['drive_timeout_ms']}")
        while True:
            self._poll()
            if not self._drive:
                if max(self._left - self._base_left, self._right - self._base_right) < ticks:
                    raise RuntimeError("Ход прерван до цели")
                break
            if self._near():
                self._command("BRAKE")
                self._poll()
                if self._drive:
                    raise RuntimeError("Остановка колёс не подтверждена")
                self._mark("braked")
                break
            if self._clock() - start > p["drive_timeout_ms"] / 1000 + .1:
                raise RuntimeError("Время хода истекло")
        if self._posing:
            self._wait(.16)

    def _observe_pair(self, key, timeout):
        """Require two independent frames obtained after entering this phase."""
        start = last = self._clock()
        votes = deque(maxlen=2)
        while self._clock() - start < timeout or self._bad or self._strict == 5:
            self._poll()
            if self._bad or self._strict == 5 or self._clock() - last > .25:
                votes.clear()
            if (self._view and self._view["t"] > last and not self._bad
                    and self._strict < 5):
                last = self._view["t"]
                votes.append(self._view.get(key))
                if len(votes) == 2 and all(v is True for v in votes):
                    if key != "aligned" or (self._stable() and
                            150 <= self._mv[0] <= 194 and 2400 <= self._mv[2] <= 2430 and
                            abs(self._mv[1] - self._target[1]) <= 12):
                        return True
        if len(votes) == 2 and all(v is False for v in votes):
            return False
        return None

    def _shoulder(self, lower):
        self._target[0] = SEATED if lower else RAISED
        self._mark("lower" if lower else "lift")
        end = LOW_US if lower else HIGH_US
        anchor, change = self._mv[0], self._clock()
        last_pulse = self._us[0]
        direction = 1 if lower else -1
        while self._us[0] != end:
            mv = self._mv[0]
            if lower and mv >= 1695:
                break
            if (mv - anchor) * direction >= 12:
                anchor, change = mv, self._clock()
                last_pulse = self._us[0]
            elif (mv - anchor) * direction < -30:
                raise RuntimeError("CH4 движется в обратную сторону")
            elif self._clock() - change > .64 and (lower or mv > 195):
                raise RuntimeError("Нет хода CH4")
            stride = 8 if lower and mv >= 1500 else 18
            if abs(self._us[0] - last_pulse) < 4 * stride or (not lower and mv <= 195):
                self._pose(toward(self._us[0], end, stride), self._us[2])
            self._wait(.06)
        self._wait(.2, settle=True)
        lo, hi = (1695, 1713) if lower else (144, 195)
        if not lo <= self._mv[0] <= hi:
            raise RuntimeError("Положение CH4 не подтверждено")
        self._mark("seated" if lower else "raised")

    def _close_jaws(self):
        self._target[2] = CONTACT
        self._mark("close")
        before = self._mv[2]
        for pulse in CLOSE_STEPS:
            self._jaw(pulse, 30)
            self._wait(.335 if pulse == CLOSE_STEPS[0] else .145, settle=True)
            after = self._mv[2]
            if after - before > 150 or after - before <= -9 or after > 2730:
                raise RuntimeError("Неверное направление или скачок CH6")
            if after >= 2664 or before >= 2640 or pulse == CLOSE_STEPS[-1]:
                if not 2640 <= after <= 2730:
                    raise RuntimeError("Нет подтверждения CH6 в диапазоне контакта")
                self._mark("contact")
                return
            if after - before < 9:
                raise RuntimeError("Нет хода CH6")
            before = after

    def _rotate(self, test=False):
        self._mark("turn")
        duration = 100 if test else self._profile["half_turn_ms"]
        start = self._clock()
        self._command(f"TURN {self._profile['turn_us']} {duration}")
        while True:
            self._poll()
            elapsed = self._clock() - start
            if not self._turn and not self._bad and self._strict < 5:
                if elapsed < duration / 1000 - .02:
                    raise RuntimeError("Импульс CH11 прерван")
                self._mark("turn_off")
                return
            if elapsed > duration / 1000 + .2:
                raise RuntimeError("Отключение CH11 не подтверждено")

    def _pick(self):
        self._mark("align")
        if not self._observe_pair("aligned", 1.5):
            self._error = "Нет двух свежих подтверждений кольца или стартовой позы"
            return
        self._shoulder(True)
        self._close_jaws()
        self._shoulder(False)
        clear = self._observe_pair("lift_clear", .65)
        self._mark("floor_clear" if clear else "floor_uncertain")
        if self._mode == "grip":
            return
        if clear is False:
            self._error = "Камера не подтверждает освобождение пола"
            return
        self._rotate()
        self._wait(.18)
        self._target[2] = APERTURE
        self._mark("release")
        self._jaw(OPEN_US, 23)
        self._wait(.25, settle=True)
        if not 2400 <= self._mv[2] <= 2430:
            raise RuntimeError("Открытие CH6 не подтверждено")
        self._mark("released")

    def _cycle(self, mode):
        # Recheck the pose immediately before ARM, even after a valid UI click.
        self._read()
        reason = self._reason(mode)
        if reason:
            raise RuntimeError(reason)
        self._mode, self._active, self._spent = mode, True, True
        self._deadline = self._clock() + 45
        self._mark("arming")
        self._armed = True
        self._command("ARM")
        self._poll()
        if mode in ARM_MODES:
            reason = self._start_pose_error()
            if reason:
                raise RuntimeError(reason)
            self._prepare()
        if mode in ("drive", "full"):
            self._advance()
        if mode in ("turn", "check_turn"):
            self._rotate(test=mode == "turn")
        if mode in ("grip", "place", "full"):
            self._pick()
        if self._posing:
            self._command("DONE")
            self._deadline = None
            self._hold_until = self._clock() + 10
            self._mark("hold")
            while self._clock() < self._hold_until:
                self._poll()
        self._terminate("done", self._error)

    def _terminate(self, phase, error=""):
        self._spent = True
        self._deadline = self._hold_until = None
        try:
            if self._exchange("STOP") != "OK":
                raise RuntimeError("STOP отклонён")
            # STOP has its own OFF readback. A stale ADC caused the abort in
            # some cases and must not mask the outcome of the separate check.
            self._posing = False
            self._read()
            if self._state not in ("DONE", "FAULT") or self._drive or self._turn:
                raise RuntimeError("Состояние после STOP не подтверждено")
            self._us = [None] * 3
            if self._state == "FAULT" and phase != "fault":
                phase, error = "fault", "Uno FAULT " + self._exchange("WHY")
        except Exception as exc:
            phase = "fault"
            error = f"{error} STOP не подтверждён, отключите приводы. {exc}".strip()
        self._active = self._armed = self._posing = False
        self._error = error
        self._mark(phase)

    def _service(self):
        try:
            if self._exchange("HELLO") != "DEMO18 1":
                raise RuntimeError("Требуется прошивка DEMO18 1")
            self._mark("monitor")
            while not self._shutdown.is_set():
                if self._stop.is_set() and not self._spent:
                    self._terminate("stopped")
                self._read()
                if self._state == "FAULT" and not self._spent:
                    self._spent = True
                    self._error = "Uno FAULT " + self._exchange("WHY")
                    self._mark("fault")
                self._observe()
                self._publish()
                with self._lock:
                    mode, self._pending = self._pending, None
                if mode and not self._spent:
                    try:
                        self._cycle(mode)
                    except Interrupted:
                        self._terminate("stopped")
                    except Exception as exc:
                        self._terminate("fault", str(exc))
                self._sleep(.021)
        except Exception as exc:
            self._spent = True
            if self._armed:
                self._terminate("fault", str(exc))
            else:
                self._error = str(exc)
                self._mark("fault")
        finally:
            if self._armed:
                self._terminate("stopped")
