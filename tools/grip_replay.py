"""Replay a wheel/IMU log from grip_serial.py without commanding hardware."""
import argparse
import csv
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from twin.motion import MotionEstimate
from twin.braking import stopping_path, CLEARANCE_MM


def replay(rows, scale, imu, axes, still, delay):
    motion = MotionEstimate(scale, imu)
    calibration = []
    start = prev = None
    for row in rows:
        t = float(row['t'])
        counts = tuple(int(row['enc_'+tag]) for tag in ('lf','rf','lr','rr'))
        if start is None:
            start = t
        if not math.isfinite(t) or (prev is not None and t <= prev):
            raise ValueError('Нужны монотонные отметки времени.')
        prev = t
        def vector(group):
            return tuple(math.copysign(1., i)*float(row[group+'xyz'[abs(i)-1]]) for i in axes)
        acc, gyro = vector('a'), vector('g')
        if not all(math.isfinite(x) for x in (*acc, *gyro)):
            raise ValueError('Неверные показания IMU.')
        if t-start < still:
            if calibration and counts != calibration[0][0]:
                raise ValueError('Колёса движутся в начале записи. Нужна неподвижная калибровка.')
            calibration.append((counts, acc, gyro))
            continue
        if len(calibration) < 10:
            raise ValueError('Недостаточно отсчётов калибровки.')
        if motion.t is None:
            def mean(k):
                return tuple(math.fsum(a)/len(a) for a in zip(*(r[k] for r in calibration)))
            rest, bias = mean(1), mean(2)
            if not 900 < math.hypot(*rest) < 1100 or rest[2] < 900:
                raise ValueError('Проверьте ориентацию IMU и положение робота при калибровке.')
            motion.up = tuple(v/math.hypot(*rest) for v in rest)
        motion.sample(t, acc, tuple(g-b for g,b in zip(gyro, bias)), counts)
        available = motion.valid
        path = stopping_path(motion.velocity, motion.mu, delay, motion.grade)
        yield (t, motion.wheel_speed, motion.velocity, motion.slip, motion.mu,
               motion.confidence, int(available), 1000*path if available else '',
               CLEARANCE_MM[0]+math.ceil(1000*path) if available else '')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('log', type=Path)
    ap.add_argument('output', type=Path)
    ap.add_argument('--mm-per-tick', type=float, default=math.pi*72/469)
    ap.add_argument('--imu-m', type=float, nargs=3, default=(-.008,-.015,.1365))
    ap.add_argument('--axes', type=int, nargs=3, default=(1,2,3), help='Номера осей со знаком для X, Y, Z')
    ap.add_argument('--still', type=float, default=1.)
    ap.add_argument('--delay', type=float, default=.044)
    args = ap.parse_args()
    if (sorted(map(abs,args.axes)) != [1,2,3] or args.mm_per_tick <= 0
            or args.delay < 0 or args.still <= 0):
        ap.error('Проверьте оси, масштаб и интервалы.')
    a,b,c = args.axes
    if a*b*c*(abs(b)-abs(a))*(abs(c)-abs(a))*(abs(c)-abs(b)) < 0:
        ap.error('Система координат должна оставаться правой.')
    with args.log.open(encoding='utf-8-sig') as f:
        data = list(replay(csv.DictReader(f), args.mm_per_tick*.001, args.imu_m,
                           args.axes, args.still, args.delay))
    if not data:
        ap.error('Нет данных после калибровки.')
    with args.output.open('x', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('t','wheel_m_s','velocity_m_s','slip_m_s','mu_est','confidence',
                         'valid','forecast_mm','front_threshold_mm'))
        writer.writerows(data)


if __name__ == '__main__':
    main()
