"""Измеренная поза MG90S через протокол Uno ver_10. У основания CH11 датчика нет."""
import json
import os
import tempfile
import time
from pathlib import Path

CHANNELS = (4, 8, 6)                 # AIN0, AIN1, AIN2 относительно GND
MAX_AGE = 0.65                       # полный обход при цикле Pi 20 Гц занимает ~0.3 с
TOLERANCE = 4.0


def fit(points):
    """Пары [угол в шкале команд, В] → линейная калибровка с контролем невязки."""
    pairs = [(float(deg), float(v)) for deg, v in points]
    if len(pairs) < 2 or not all(0 <= deg <= 180 and 0.01 < v < 5.1 for deg, v in pairs):
        raise ValueError('нужны пары [градусы, вольты] в измеренном рабочем диапазоне')
    deg, volts = zip(*pairs)
    lo, hi = min(deg), max(deg)
    if hi - lo < 20 or max(volts) - min(volts) < 0.1:
        raise ValueError('слишком малый диапазон замеров')
    mid, avg = sum(deg) / len(deg), sum(volts) / len(volts)
    slope = sum((d - mid) * (v - avg) for d, v in pairs) / sum((d - mid)**2 for d in deg)
    if abs(slope) < 1e-5 or max(abs((v - avg) / slope + mid - d) for d, v in pairs) > TOLERANCE:
        raise ValueError('несогласованные измерения, проверьте провод и повторите замеры')
    return mid, avg, slope, lo, hi


class ArmFeedback:
    def __init__(self, folder, clock=time.monotonic):
        self.clock = clock
        self.calibration = {}
        self.config_error = ''
        self.index = 0
        self.confirmed_at = None
        self.samples = {}
        self.last_frame = 0
        self.last_seen = None
        self.errors = 0
        self.path = Path(folder) / 'arm_feedback.json'
        self.points = {f'CH{c}': [] for c in CHANNELS}
        try:
            with self.path.open(encoding='utf-8') as stream:
                data = json.load(stream)
            for channel in CHANNELS:
                name = f'CH{channel}'
                try:
                    self.calibration[channel] = fit(data[name])
                except (KeyError, ValueError, TypeError) as e:
                    raise ValueError(f'{name}: {e}') from e
            self.points = {key: list(data[key]) for key in self.points}
        except FileNotFoundError:
            self.config_error = 'нет arm_feedback.json — нужны замеры CH4, CH8, CH6'
        except (OSError, ValueError, TypeError) as e:
            self.config_error = f'калибровка arm_feedback.json: {e}'

    def poll(self, link):
        """Берём один свежий кадр 0x5F после установления MUX/PGA. Параметры 17/18 не пишутся в EEPROM."""
        now = self.clock()
        if (self.last_seen is not None and now - self.last_seen > 0.22) or link.ads_errors != self.errors:
            self.samples.clear()
            self.confirmed_at = None
        self.errors = link.ads_errors
        if link.adc_frames == self.last_frame:
            return
        self.last_frame, self.last_seen = link.adc_frames, now
        if not link.ads_ok:
            self.samples.clear()
            self.confirmed_at = None
            return
        mux = 4 + self.index
        if (link.ads_mux, link.ads_gain) != (mux, 0):
            self.confirmed_at = None
            link.set_ads(mux=mux, gain=0)
            return
        if self.confirmed_at is None:
            self.confirmed_at = now
            return
        if now - self.confirmed_at < 0.035:
            return
        self.samples[CHANNELS[self.index]] = (now, link.ads_volts)
        self.index = (self.index + 1) % len(CHANNELS)
        self.confirmed_at = None
        link.set_ads(mux=4 + self.index, gain=0)

    def raw(self):
        now = self.clock()
        return {ch: v for ch, (t, v) in self.samples.items() if now - t <= MAX_AGE}

    def pose(self):
        if self.config_error:
            return None, self.config_error
        raw = self.raw()
        angles = []
        for ch in CHANNELS:
            if ch not in raw:
                return None, f'CH{ch}: нет свежего замера ADS1115'
            mid, avg, slope, lo, hi = self.calibration[ch]
            deg = mid + (raw[ch] - avg) / slope
            if not (0.01 < raw[ch] < 5.1 and lo - TOLERANCE <= deg <= hi + TOLERANCE):
                return None, f'CH{ch}: {raw[ch]:.3f} В вне калибровки'
            angles.append(deg)
        return angles, ''

    def record(self, name, angle, since):
        if name not in self.points or not 0 <= angle <= 180:
            raise ValueError('формат: ос CH4|CH8|CH6 угол')
        ch = int(name[2:])
        volts = self.raw().get(ch)
        if volts is None or self.samples[ch][0] <= since or not 0.01 < volts < 5.1:
            raise ValueError(f'{name}: нужен свежий замер после остановки сустава (0.01…5.1 В)')
        self.points[name].append([angle, volts])
        return f'{name}: {angle:g}° = {volts:.4f} В, точек {len(self.points[name])}'

    def save(self):
        curves = {}
        for ch in CHANNELS:
            try:
                curves[ch] = fit(self.points[f'CH{ch}'])
            except (TypeError, ValueError) as exc:
                raise ValueError(f'CH{ch}: {exc}') from exc
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent,
                                         delete=False) as tmp:
            tmp_path = Path(tmp.name)
        try:
            with tmp_path.open('w', encoding='utf-8') as stream:
                json.dump(self.points, stream, indent=2, allow_nan=False)
            os.replace(tmp_path, self.path)
        finally:
            tmp_path.unlink(missing_ok=True)
        self.calibration, self.config_error = curves, ''

    def arrived(self, target, since):
        angles, _ = self.pose()
        return angles is not None and all(
            self.samples[ch][0] >= since and abs(deg - goal) <= TOLERANCE
            for ch, deg, goal in zip(CHANNELS, angles, target))
