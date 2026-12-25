"""Офлайн-анализ одной неподвижной ступени сервотестера по записи /vision.json 13.3.

python3 point_feedback_sample.py baseline.json AIN1

CH4/CH8/CH6 обозначают штатное соответствие входов, проводку файл не проверяет.
Используется только стандартная библиотека Python.
"""
import argparse
import json
from math import isfinite
from pathlib import Path
from statistics import median


CHANNELS = (4, 8, 6)  # порядок arm.mv в ArmFeedback
MIN_SAMPLES = 5
MAX_SPREAD_MV = 12
MV_PER_COUNT = 6144 / 32768  # ADS1115 при gain=0


def input_index(channel):
    key = str(channel).strip().upper()
    for i, number in enumerate(CHANNELS):
        if key in (str(number), f'CH{number}', f'AIN{i}'):
            return i
    raise ValueError('Укажите AIN0, AIN1, AIN2 или штатный канал CH4, CH8, CH6')


def number(value):
    return type(value) in (int, float) and isfinite(value)


def aligned_sample(row, index):
    """Время замера ArmFeedback на Pi. Один замер бывает в нескольких кадрах."""
    state = row.get('control_points') or {}
    mv = (state.get('arm') or {}).get('mv')
    stamp, offsets = row.get('control_frame_t'), state.get('offset_ms')
    if (not isinstance(mv, (tuple, list)) or len(mv) != 3
            or not number(mv[index]) or not 10 < mv[index] < 5100
            or state.get('paired') is False or not number(stamp)
            or not isinstance(offsets, (tuple, list)) or len(offsets) != 3
            or not number(offsets[index]) or abs(offsets[index]) > 180):
        return None
    return stamp + offsets[index] / 1000, mv[index]


def analyze(rows, channel):
    """Медиана, размах и число независимых отсчётов в одном положении привода."""
    if not isinstance(rows, list):
        raise ValueError('Нужен JSON-массив ответов /vision.json')
    index = input_index(channel)
    aligned, raw = [], []
    last_frame = last_errors = last_stamp = confirmed = None
    for row in rows:
        if not isinstance(row, dict) or not isinstance(row.get('adc'), dict):
            confirmed = None
            continue
        adc = row['adc']
        frame, errors = adc.get('frames'), adc.get('errors')
        if type(frame) is not int or frame < 1 or type(errors) is not int or errors < 0:
            confirmed = None
            continue
        if last_frame is not None and (frame < last_frame or errors < last_errors):
            raise ValueError('Счётчики ADS сброшены. Разделите записи разных сеансов.')
        repeated = frame == last_frame
        failed = last_errors is not None and errors != last_errors
        last_frame, last_errors = frame, errors
        mux, code = adc.get('mux'), adc.get('raw')
        if (failed or adc.get('ok') is not True or adc.get('fault')
                or adc.get('gain') != 0 or mux not in (4, 5, 6)
                or type(code) is not int or not -32768 <= code <= 32767):
            confirmed = None
            continue
        if repeated:
            continue

        sample = aligned_sample(row, index)
        # offset_ms округляется до миллисекунды. Повтор может отличаться на 1 мс.
        if sample and (last_stamp is None or sample[0] - last_stamp >= .035):
            last_stamp, value = sample
            aligned.append(value)

        # В ver_10 период 0x5F равен 50 мс. Два соседних номера при неизменном
        # MUX и gain=0 подтверждают выдержку не менее 35 мс из ArmFeedback.poll.
        # Пропуск одного номера не позволяет исключить переключение MUX.
        if mux == 4 + index:
            value = code * MV_PER_COUNT
            if confirmed == frame - 1 and 10 < value < 5100:
                raw.append(value)
            confirmed = frame
        else:
            confirmed = None

    # Серии могут пересекаться. Один и тот же замер нельзя считать дважды.
    values, source = (aligned, 'arm.mv') if len(aligned) >= MIN_SAMPLES else (raw, 'adc.raw')
    if len(values) < MIN_SAMPLES:
        raise ValueError(f'AIN{index} требует минимум {MIN_SAMPLES} независимых замеров. '
                         f'По времени arm.mv получено {len(aligned)}, по adc.raw {len(raw)}.')
    spread = max(values) - min(values)
    return dict(channel=f'CH{CHANNELS[index]}', input=f'AIN{index}', source=source,
                count=len(values), median_mv=median(values), spread_mv=spread,
                stable=spread <= MAX_SPREAD_MV)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path, help='запись одной ступени, JSON-массив')
    parser.add_argument('channel', help='физический вход AIN0/1/2 или канал CH4/8/6')
    args = parser.parse_args()
    try:
        rows = json.loads(args.recording.read_text(encoding='utf-8-sig'))
        result = analyze(rows, args.channel)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result['stable'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
