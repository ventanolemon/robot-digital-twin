"""Transport for the timed two-axis protocol. No automatic port opening.

PAIR replaces the previous pair in one PCA transaction. Every refresh is
acknowledged and checked against the actual PWM and FULL_OFF registers.
"""

from collections import Counter, deque
from statistics import median
import time

from . import measure


TIMEOUT_MS = 250


def ticks(us):
    return (us * 25 + 61) // 122


class PairSession(measure.Session):
    def __init__(self, port, raw, samples):
        super().__init__(port, raw, samples)
        self.scans = deque(maxlen=5)
        self.recovering = False
        self.enabled = False
        self.sent_at = None
        self.sequence = 0
        self.elbow_channel = 8
        self.adc_errors = 0
        self.adc_reasons = Counter()
        self.invalid_scans = 0
        self.carry_us = None
        self.carry_frames = 0
        self.carry_started = None

    def log(self, direction, text):
        stamp = super().log(direction, text)
        if direction == 'RX' and self.phase != 'boot':
            if text == 'ADC unavailable':
                # The Uno discards all three channels and retries. Suppress
                # feedback until a complete scan arrives. Use its Uno time to
                # decide if a real gap occurred between the valid scans.
                self.adc_errors += 1
                self.recovering = True
            elif text.startswith('ADS '):
                self.adc_reasons[text[4:]] += 1
                self.recovering = True
            elif (scan := measure.SCAN.fullmatch(text)):
                ms, *values = map(int, scan.groups())
                if any(abs(raw*3-16*mv)>8 for raw,mv in zip(values[::2], values[1::2])):
                    self.invalid_scans += 1
                    self.scans.clear()
                    self.recovering = True
                    return stamp
                self.recovering = False
                if self.scans and not 25 <= (ms - self.scans[-1][1]) % 2**32 <= 90:
                    self.scans.clear()
                self.scans.append((time.monotonic(), ms, values[1::2]))
        return stamp

    def feedback(self, samples=3):
        """Median in millivolts, using complete and consecutive scans only."""
        if not 1 <= samples <= 5:
            raise ValueError("Expected 1..5 samples")
        if (self.recovering or len(self.scans) < samples
                or time.monotonic() - self.scans[-1][0] > .12):
            return None
        return tuple(median(axis) for axis in zip(*(r[2] for r in list(self.scans)[-samples:])))

    def off(self):
        self.enabled = False
        self.sent_at = None
        self.carry_us = None
        super().off()

    def begin(self):
        self.phase = 'boot'
        self.collect(2.5)
        self.off()
        self.send('ADC ON')
        self.collect(.4, 'OK ADC ON')
        self.scans.clear()
        self.send('PAIR?')
        (reported,) = self.collect(.4, r'PAIR CH4=OFF CH([89])=OFF')
        self.elbow_channel = int(reported)
        self.use_mask9 = self.elbow_channel == 9
        if self.use_mask9:
            self.verify_off_mask()
        self.phase = 'baseline'
        self.enabled = True

    def check_pinch(self):
        self.send('PINCH?')
        self.collect(.4, 'PINCH CH4 CH6')

    def keep_jaws(self):
        """Latch only a live, acknowledged CH6 command. OFF cancels it."""
        if (not self.enabled or self.carry_us is not None or self.sent_at is None
                or time.monotonic()-self.sent_at>.18 or self.setting[1]!="4/6"):
            raise RuntimeError("No active verified PINCH to hold")
        self.carry_us=int(self.setting[2].split("/")[-1])
        self.carry_started=time.monotonic()
        self.log("CARRY",f"CH6 {self.carry_us} ticks={ticks(self.carry_us)}")
        return self.carry_us

    def issue(self, us4, us8, us6=None, *, sense=False, pinch=False):
        if self.carry_us is not None:
            if us6 is not None and us6 != self.carry_us:
                raise ValueError("Changing the latched jaw width is forbidden")
            if time.monotonic()-self.carry_started > 28.:
                raise RuntimeError("Carry time limit")
            us6 = self.carry_us
            if sense:
                # SENSE would release CH6. PINCH drops just the elbow.
                sense,pinch=False,True
        if sense and (us6 is not None or pinch):
            raise ValueError("SENSE cannot move the jaws")
        elbow = self.elbow_channel
        allowed_holds = ("4/6",f"4/{elbow}/6") if self.carry_us is not None else ("4","4/6")
        if pinch and (us6 is None or self.setting[1] not in allowed_holds):
            raise ValueError("PINCH requires a prior shoulder-only hold and a jaw command")
        if (sense or pinch) and (self.sent_at is None or
                                self.setting[2].split('/')[0] != str(us4)):
            raise ValueError("Preserve the existing shoulder hold")
        values = [(4, us4, 449, 1750), (elbow, us8, 760 if elbow == 9 else 976, 1980)]
        if us6 is not None:
            values.append((6, us6, 800, 1931))
        for channel, us, lo, hi in values:
            if type(us) is not int or not lo <= us <= hi:
                raise ValueError(f'Invalid CH{channel} pulse')
        if not self.enabled:
            raise RuntimeError("PAIR not negotiated")
        now = time.monotonic()
        # Never resume a trajectory after a host pause or a lost END message.
        if self.sent_at is not None and now - self.sent_at > .18:
            self.enabled = False
            raise RuntimeError("PAIR refresh late")
        self.enabled = False  # a failed transaction must not be retried as a move
        self.sent_at = now
        command = f'PAIR {us4} {us8} {TIMEOUT_MS}'
        if us6 is not None:
            command += f' {us6}'
        expected = 'PAIR ' + ' '.join(f'CH{c}={ticks(v)}' for c, v, _, _ in values)
        if sense:
            command = f'SENSE {us4} {TIMEOUT_MS}'
            expected = f'PAIR CH4={ticks(us4)} CH{elbow}=OFF'
            values = values[:1]
        if pinch:
            command = f'PINCH {us4} {TIMEOUT_MS} {us6}'
            expected = f'PAIR CH4={ticks(us4)} CH{elbow}=OFF CH6={ticks(us6)}'
            values = values[::2]
        self.phase = 'changing'
        self.send(command)
        (ms,) = self.collect(.09, 'OK ' + expected + r' ms=(\d+)')
        self.sequence += 1
        self.setting = (self.sequence, '/'.join(str(c) for c, *_ in values),
                        '/'.join(str(v) for _, v, *_ in values),
                        '/'.join(str(ticks(v)) for _, v, *_ in values), ms)
        self.phase = 'hold'
        self.send('PAIR?')
        self.collect(.07, expected)
        # Bits in MASK9 correspond to 4, 6, 8, 11, 9. Include the unused elbow.
        channels = (4, 6, 8, 11, 9) if self.use_mask9 else (4, 6, 8, 11)
        active = {c for c, *_ in values}
        mask = sum(1 << i for i, channel in enumerate(channels) if channel not in active)
        query = 'MASK9' if self.use_mask9 else 'MASK'
        self.send(query)
        self.collect(.07, f'OFF{query} {mask}')
        if self.carry_us is not None:
            self.carry_frames+=1
        self.enabled = True
        return int(ms)
