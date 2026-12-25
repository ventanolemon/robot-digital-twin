"""Чтение T/M из уже запущенного наблюдателя 13.3. Нет доступа к Link или камере."""
from collections import Counter, deque
import json
from math import dist, isfinite
import time
from urllib.request import ProxyHandler, build_opener
from urllib.parse import urlsplit

from arm_feedback_ver_13 import CHANNELS
from control_points_ver_13 import (FRAME_AGE, MAX_SKEW, MAX_SPAN, NAME, References,
                                  _check_reference, _valid_vector)
from robot_common_ver_13 import ADS_GAIN_FS


def adc_mv(adc):
    """Последний физический вход ADS. Ноль нужен в статистике обрывов."""
    raw = adc.get('raw')
    if (adc.get('ok') is True and not adc.get('fault') and adc.get('mux') in (4, 5, 6)
            and adc.get('gain') == 0 and type(raw) is int and -32768 <= raw <= 32767):
        return raw * ADS_GAIN_FS[0] * 1000 / 32768
    return None


def synchronized(row):
    """Время в сообщении относится к Pi. Не сравниваем его с часами клиента."""
    state, adc = row['control_points'], row['adc']
    stamp = row.get('control_frame_t')
    offsets = state.get('offset_ms')
    mv = adc_mv(adc)
    if (row.get('observe') is not True or not row['near_ok'] or not state['target']
            or state.get('paired') is not True or mv is None or not 10 < mv < 5100
            or type(adc.get('frames')) is not int or adc['frames'] <= 0
            or not _valid_vector([stamp, row['t']], 2) or abs(row['t']-stamp) > FRAME_AGE
            or not _valid_vector(offsets, 3) or max(map(abs, offsets)) > MAX_SKEW*1000
            or max(offsets)-min(offsets) > MAX_SPAN*1000):
        return False
    try:
        _check_reference('live', state)
    except (TypeError, KeyError, ValueError):
        return False
    return True


class Observer:
    """Считаем отдельные кадры камеры и АЦП, а не ответы HTTP."""
    def __init__(self):
        self.raw = {ch: [] for ch in CHANNELS}
        self.frames = self.targets = self.pairs = self.stable = 0
        self.last_adc = self.last_frame = self.first_errors = self.errors = None
        self.paired_frame = self.paired_adc = None
        self.history = deque(maxlen=3)
        self.status = Counter()

    def add(self, row):
        if row.get('observe') is not True or not row.get('control_points'):
            raise ValueError('Нужен поток наблюдателя 13.3 с control_points')
        adc, state = row['adc'], row['control_points']
        if self.first_errors is None:
            self.first_errors = adc['errors']
        if self.last_adc is not None and adc['frames'] < self.last_adc:
            raise ValueError('Наблюдатель перезапущен, повторите проверку')
        mv = adc_mv(adc)
        if self.errors != adc['errors'] or mv is None or not 10 < mv < 5100:
            self.history.clear()
        self.errors = adc['errors']
        if self.last_adc != adc['frames']:
            self.last_adc = adc['frames']
            if mv is not None:
                self.raw[CHANNELS[adc['mux']-4]].append(mv)
        self.status[state['status']] += 1
        stamp = row.get('control_frame_t')
        if not _valid_vector([stamp], 1):
            self.history.clear()
            return False
        if self.last_frame is not None and stamp < self.last_frame:
            self.history.clear()
            return False
        if stamp != self.last_frame:
            # Только теперь предыдущий кадр окончательно остался без пары.
            if self.last_frame != self.paired_frame:
                self.history.clear()
            self.frames += 1
            self.last_frame = stamp
            if state['target']:
                self.targets += 1
        if stamp == self.paired_frame:
            return False
        # Старый наблюдатель публикует кадр до окончания обхода ADS.
        # Разрешаем дождаться синхронной версии с тем же control_frame_t.
        if state.get('paired') is False and row['near_ok'] and state['target']:
            return False
        if not synchronized(row):
            self.history.clear()
            return False
        if self.paired_adc is not None and adc['frames'] <= self.paired_adc:
            return False
        target = state['target']
        times = [stamp+x/1000 for x in state['offset_ms']]
        for old_t, old_times, old in self.history:
            if (stamp-old_t > 2*FRAME_AGE or target['color'] != old['target']['color']
                    or target['size'] != old['target']['size'] or dist(target['px'], old['target']['px']) > 6
                    or any(abs(a-b) > 12 for a,b in zip(state['arm']['mv'], old['arm']['mv']))):
                self.history.clear()
                break
        if self.history:
            prev, prev_times, _ = self.history[-1]
            if stamp-prev > FRAME_AGE:
                self.history.clear()
            elif any(t-old < .002 for t,old in zip(times, prev_times)):
                return False
        self.paired_frame, self.paired_adc = stamp, adc['frames']
        self.pairs += 1
        self.history.append((stamp, times, state))
        if len(self.history) == 3:
            self.stable += 1
            return True
        return False

    def report(self):
        print(f'Кадров T {self.targets}/{self.frames}, синхронных T + M {self.pairs}. '
              f'Устойчивых совпадений по трём кадрам {self.stable}. '
              f'Новых ошибок ADS {self.errors-self.first_errors}.')
        for i, values in enumerate(self.raw.values()):
            stats = (f'{min(values):.1f}…{max(values):.1f} мВ, нулей {values.count(0)}/{len(values)}'
                     if values else 'нет отсчётов')
            print(f'AIN{i}  {stats}')
        print('Статусы HTTP', dict(self.status))
        if not self.pairs:
            print('БЛОКИРОВКА — нет подтверждённой пары. Команды приводам не передавались.')


def observe(url, seconds, folder, name=None):
    url = url or 'http://127.0.0.1:8000'
    if urlsplit(url).scheme != 'http' or not isfinite(seconds) or seconds <= 0:
        raise ValueError('Укажите HTTP-адрес наблюдателя и положительную длительность')
    refs = References(folder/'control_points.json') if name else None
    if name and (not NAME.fullmatch(name) or name in refs.refs):
        raise ValueError('Для записи нужно новое имя из 1–18 букв, цифр, дефисов или подчёркиваний')
    opener = build_opener(ProxyHandler({}))
    monitor = Observer()
    start = next_print = time.monotonic()
    while time.monotonic()-start < seconds:
        with opener.open(url.rstrip('/')+'/vision.json', timeout=2) as response:
            row = json.loads(response.read(65536))
        stable = monitor.add(row)
        state = row['control_points']
        if time.monotonic() >= next_print:
            target, arm = state['target'], state['arm']
            print('T', target['px'] if target else '—', 'px  AIN0/1/2', arm['mv'], 'мВ',
                  'XYZ см', arm.get('xyz_cm') or '—', state['status'], state.get('offset_ms') or '', flush=True)
            next_print = time.monotonic()+.9
        if stable and name:
            refs.store(name, state)
            print('Записана контрольная пара', name, refs.path)
            break
        time.sleep(.05)
    monitor.report()
    if name and name not in refs.refs:
        raise RuntimeError('Нет трёх устойчивых пар. Запись отменена.')
