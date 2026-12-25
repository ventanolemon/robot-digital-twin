"""Контрольные точки T и M комплекса 13.3.

Правила привязки и формат эталонов совместимы с наблюдателем на Pi.
Режим захвата использует его же привязку ко времени кадра, но собственный
файл маршрутов, для которого обязательна угловая калибровка.
"""
import json
import math
import os
import re
import tempfile
from collections import deque
from pathlib import Path

from arm_feedback_ver_13 import CHANNELS, MAX_AGE

FRAME_AGE = 0.75
MAX_SKEW = 0.18          # время получения кадра и каждого из трёх замеров, с
MAX_SPAN = 0.32          # не склеивать слишком разнесённые отсчёты
NAME = re.compile(r'[\w-]{1,18}')


def _valid_vector(vec, size):
    return (isinstance(vec, (tuple, list)) and len(vec) == size and
            all(type(v) in (int, float) and math.isfinite(v) for v in vec))


def _check_reference(name, pair):
    if not NAME.fullmatch(name):
        raise ValueError('имя точки')
    target, arm = pair['target'], pair['arm']
    if target is not None:
        size, px = target['size'], target['px']
        if not (isinstance(target['color'], str) and target['color'] and _valid_vector(size, 2) and _valid_vector(px, 2)
                and all(0 <= p < n for p, n in zip(px, size))):
            raise ValueError('неверная точка T')
    mv = arm['mv']
    if not (_valid_vector(mv, 3) and all(10 <= v <= 5100 for v in mv)):
        raise ValueError('неверная контрольная точка')
    for key in ('deg', 'xyz_cm', 'elbow_cm'):
        if arm.get(key) is not None and not _valid_vector(arm[key], 3):
            raise ValueError(key)


def _mount(folder):
    """Без измерений не подставлять значения ArmGeometry/Frames по умолчанию."""
    try:
        from arm_kinematics_ver_13 import ArmGeometry
        from frames_ver_13 import Frames
        geometry = json.loads((folder / 'arm_geometry.json').read_text(encoding='utf-8'))
        mount = json.loads((folder / 'frames.json').read_text(encoding='utf-8'))
        if geometry['calibrated'] is not True or mount['calibrated'] is not True:
            return None
        geom = ArmGeometry(**{k: geometry[k] for k in ArmGeometry.__dataclass_fields__})
        frames = Frames(**{k: mount[k] for k in Frames.SAVED})
        numbers = [v for obj in (geometry, mount) for k, v in obj.items()
                   if k != 'calibrated' and (k in ArmGeometry.__dataclass_fields__ or k in Frames.SAVED)]
        if (not _valid_vector(numbers, len(numbers)) or min(geom.l1, geom.l2, geom.shoulder_h) <= 0
                or abs(geom.q1_sign) != 1 or abs(geom.q2_sign) != 1):
            return None
        return geom, frames
    except (ImportError, OSError, ValueError, KeyError, TypeError, OverflowError):
        return None


class ControlPoints:
    """История измерений 13.3. Сохранять старые замеры при сбое ADS нельзя."""

    def __init__(self, feedback, base_mark=False):
        self.feedback = feedback
        self.history = {ch: deque(maxlen=16) for ch in CHANNELS}
        self.mount = _mount(feedback.path.parent) if base_mark else None
        self.base_since = feedback.clock() if base_mark else None

    def update(self, stamp=None):
        now = self.feedback.clock()
        latest = self._observe(now)
        aligned = None
        if stamp is not None and 0 <= now - stamp <= FRAME_AGE:
            aligned = self._align(stamp, latest, now)
        offsets = [round(1000*(aligned[ch][0]-stamp)) for ch in CHANNELS] if aligned else None
        return self._arm(aligned or latest), offsets

    def _observe(self, now):
        latest = {}
        for ch, history in self.history.items():
            sample = self.feedback.samples.get(ch)
            if (sample is None or not 0 <= now - sample[0] <= MAX_AGE
                    or not 0.01 < sample[1] < 5.1):
                history.clear()
                continue
            if history and not 0 <= sample[0]-history[-1][0] <= MAX_AGE:
                history.clear()
            if not history or sample != history[-1]:
                history.append(sample)
            latest[ch] = sample
        return latest

    def _align(self, stamp, latest, now):
        if len(latest) != len(CHANNELS):
            return None
        nearest = {ch: min(h, key=lambda s: abs(s[0] - stamp)) for ch, h in self.history.items()}
        times = [s[0] for s in nearest.values()]
        if (max(abs(t - stamp) for t in times) > MAX_SKEW or max(times) - min(times) > MAX_SPAN
                or now - min(times) > MAX_AGE):
            return None
        return nearest

    def _arm(self, samples):
        volts = {ch: v for ch, (_, v) in samples.items()}
        angles, _ = self.feedback.pose_from(volts)
        arm = dict(mv=[round(1000 * volts[ch]) if ch in volts else None for ch in CHANNELS],
                   deg=[round(a, 2) for a in angles] if angles else None, xyz_cm=None, elbow_cm=None,
                   base_mark=self.base_since is not None)
        if self.mount and angles and self.base_since is not None and min(t for t, _ in samples.values()) >= self.base_since:
            geom, frames = self.mount
            elbow, grip, _ = geom.fk(*angles[:2])
            for label, (r, y) in [('elbow_cm', elbow), ('xyz_cm', grip)]:
                x, z = frames.arm_to_robot(r, 0)
                arm[label] = [round(x*100, 2), round(y, 2), round(z*100, 2)]
        return arm

class References:
    """Эталоны в формате наблюдателя. Никогда не подаются на приводы."""

    def __init__(self, path):
        self.path = path
        self.refs = {}
        if path.exists():
            data = json.loads(path.read_text(encoding='utf-8'))
            if data['version'] != 1 or data['channels'] != list(CHANNELS) or not isinstance(data['points'], dict):
                raise ValueError('Неверный формат control_points.json')
            for name, pair in data['points'].items():
                _check_reference(name, pair)
            self.refs = data['points']

    def store(self, name, state):
        if name in self.refs:
            raise ValueError('Эталон с этим именем уже существует')
        if not state['paired'] or not state['target']:
            raise ValueError('Нет синхронной пары')
        pair = {key: state[key] for key in ('target', 'arm', 'offset_ms')}
        _check_reference(name, pair)
        points = {**self.refs, name: pair}
        data = dict(version=1, channels=list(CHANNELS), points=points)
        body = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
        with tempfile.NamedTemporaryFile(dir=self.path.parent, delete=False, mode='w', encoding='utf-8') as f:
            tmp = Path(f.name)
        try:
            tmp.write_text(body + '\n', encoding='utf-8')
            os.replace(tmp, self.path)
        finally:
            tmp.unlink(missing_ok=True)
        self.refs = points
