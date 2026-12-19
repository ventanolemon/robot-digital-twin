#!/usr/bin/env python3
"""
calibrate_arm_ver_13.py — калибровка связки «камера → рука» для захвата по расчёту (комплекс 13_2).

Перенесено из версии Егора (tools/calibrate_arm.py). Доработка: высоту и наклон Pi Camera режим frames пишет
не в frames.json, а в calib/data/detector_config.yaml (секция mount) — это единственное место, где они хранятся.

  python3 calibrate_arm_ver_13.py show              что записано сейчас и какую полосу пола достаёт рука
  python3 calibrate_arm_ver_13.py frames            монтаж камеры и оси руки → frames.json (+ mount в detector_config.yaml) (≈ 3 мин)
  python3 calibrate_arm_ver_13.py arm               геометрия руки: робот ставит позы, вы меряете линейкой → arm_geometry.json (≈ 15 мин)
  python3 calibrate_arm_ver_13.py arm --csv f.csv   то же без робота: строки «нижний,средний,r,z» (см)
  python3 calibrate_arm_ver_13.py trim              поправка прицела по пробным захватам → calc_grasp.json

Порядок: frames → arm → пробные захваты (robot_main_ver_13.py --vision vision_object_ver_13 --grasp calc) → trim.
Все файлы — в calib/data/.

ЗАМЕР ТОЧКИ ЗАХВАТА (режим arm). Робот на подставке, колёса не касаются стола. «Точка захвата» — середина между
КОНЧИКАМИ сомкнутых губок. На каждой позе меряем линейкой от стола и от вертикали (отвес или угольник) через ось
плеча (ось серво нижнего сустава, CH4):
    r — на сколько точка впереди этой вертикали, см (позади — минус);
    z — высота точки над столом, см.
Позы выбраны так, чтобы рука была и вытянута, и согнута, высоко и низко. Если поза упирается в корпус или стол —
введите «п» (пропустить). Нужно минимум 6 замеров, лучше 8–10.
"""
# --- комплекс 13_2: найти корень комплекса (папка с «common») и общие модули ---
import os as _os, sys as _sys
ROOT = _os.path.dirname(_os.path.abspath(__file__))
while not _os.path.isdir(_os.path.join(ROOT, 'common')) and _os.path.dirname(ROOT) != ROOT:
    ROOT = _os.path.dirname(ROOT)            # корень комплекса — папка, где лежит «common»
for _d in ('common', 'gamepad', 'manipulator', 'vision', 'auto'):
    _p = _os.path.join(ROOT, _d)
    if _p not in _sys.path:
        _sys.path.insert(0, _p)
# --- конец вставки ---

import argparse
import csv
import json
import math
import os
import sys
import time

from robot_common_ver_13 import ARM_SPEED, CALIB_DATA as CALIB_DIR, GRIP_CLOSED, HOME, LIMITS  # noqa: E402
from frames_ver_13 import Frames, detector_cfg_path  # noqa: E402
from arm_kinematics_ver_13 import ArmGeometry, fit_geometry  # noqa: E402
from arm_planner_ver_13 import Planner  # noqa: E402

POSES = [(90, 90), (60, 60), (60, 120), (120, 60), (120, 120), (75, 105), (105, 75), (45, 90), (135, 90), (90, 45),
         (90, 135), (70, 80), (110, 100)]
MAX_RESIDUAL_CM = 1.0


def _num(text, default=None):
    t = text.strip().replace(',', '.')
    if not t:
        return default
    return float(t)


# ============================ show ============================
def show(calib_dir):
    f = Frames.load(calib_dir)
    g = ArmGeometry.load(os.path.join(calib_dir, 'arm_geometry.json'))
    print(f'calib/data/frames.json: {"замерен" if f.calibrated else "НЕ замерен (значения по умолчанию)"}')
    print(f'  камера: {f.cam_z_m * 100:.1f} см впереди центра поворота, {f.cam_x_m * 100:+.1f} см вправо; '
          f'высота {f.cam_height_cm:.1f} см, наклон {f.cam_pitch_deg:.1f}° ({f.mount_from}) → слепая зона до {f.blind_cm():.1f} см')
    print(f'  ось руки: правее камеры на {f.arm_right_of_cam_cm:.1f} см, впереди объектива на {f.arm_ahead_of_cam_cm:+.1f} см')
    print(f'calib/data/arm_geometry.json: {"замерен" if g.calibrated else "НЕ замерен — траектории рука не получит"}')
    if g.calibrated:
        print(f'  звенья {g.l1:.1f} + {g.l2:.1f} см, ось плеча на высоте {g.shoulder_h:.1f} см, '
              f'нули серво {g.q1_zero:.0f}°({g.q1_sign:+d}) / {g.q2_zero:.0f}°({g.q2_sign:+d})')
        pl = Planner(g)
        for z in (0.5, 1.0, 2.0, 3.0):
            lim = pl.reach_limits(z)
            print(f'  на высоте {z:.1f} см над полом рука достаёт на ' + (f'r = {lim[0]:.1f} … {lim[1]:.1f} см вперёд от оси плеча'
                                                                      if lim else 'НЕ достаёт'))
    p = os.path.join(calib_dir, 'calc_grasp.json')
    if os.path.exists(p):
        print('calib/data/calc_grasp.json: ' + json.dumps(json.load(open(p, encoding='utf-8')), ensure_ascii=False))


# ============================ frames ============================
def run_frames(ask, calib_dir):
    f = Frames.load(calib_dir)
    print('Монтаж камеры и оси руки. Enter — оставить значение в скобках.\n')

    def q(prompt, cur, scale=1.0):
        v = _num(ask(f'{prompt} [{cur * scale:.1f}]: '), None)
        return cur if v is None else v / scale
    f.cam_z_m = q('Объектив камеры впереди центра поворота робота, см', f.cam_z_m, 100)
    f.cam_x_m = q('Объектив правее (+) / левее (−) центра поворота, см', f.cam_x_m, 100)
    h0, p0 = f.cam_height_cm, f.cam_pitch_deg
    f.cam_height_cm = q('Высота объектива над полом, см', f.cam_height_cm)
    f.cam_pitch_deg = q('Наклон камеры вниз, ° (точнее даёт object_detector_ver_13.py --calibrate)', f.cam_pitch_deg)
    f.arm_right_of_cam_cm = q('Ось руки ПРАВЕЕ объектива на, см (камера левее оси на 5 см → 5)', f.arm_right_of_cam_cm)
    f.arm_ahead_of_cam_cm = q('Ось плеча ВПЕРЕДИ (+) / ПОЗАДИ (−) объектива по ходу робота, см', f.arm_ahead_of_cam_cm)
    f.arm_yaw_deg = q('Плоскость руки повёрнута вправо относительно оси робота, ° (обычно 0)', f.arm_yaw_deg)
    f.calibrated = True
    f.save(calib_dir)
    print(f'\nЗаписано: {os.path.join(calib_dir, "frames.json")}. Слепая зона камеры: до {f.blind_cm():.1f} см.')
    if (f.cam_height_cm, f.cam_pitch_deg) != (h0, p0):
        write_mount(calib_dir, f.cam_height_cm, f.cam_pitch_deg)
    return f


def write_mount(calib_dir, height_cm, pitch_deg):
    """Высота и наклон камеры → detector_config.yaml (mount), с сохранением комментариев."""
    try:
        import object_detector_ver_13 as od
        path = od.ensure_own_config(detector_cfg_path(calib_dir))
        od.update_yaml_values(path, {'height_cm': float(height_cm), 'pitch_deg': float(pitch_deg)})
        print(f'Высота и наклон камеры записаны в {path} (mount).')
    except Exception as e:
        print(f'! Не удалось записать mount в detector_config.yaml ({e}). Впишите вручную: '
              f'height_cm: {height_cm:.1f}, pitch_deg: {pitch_deg:.1f}.')


# ============================ arm ============================
def fit_and_save(samples, calib_dir, force=False, out=print):
    g, res = fit_geometry(samples, verbose=False)
    out(f'Подгонка по {len(samples)} замерам: звенья {g.l1:.2f} + {g.l2:.2f} см, ось плеча на высоте {g.shoulder_h:.2f} см, '
        f'нули {g.q1_zero:.1f}°({g.q1_sign:+d}) / {g.q2_zero:.1f}°({g.q2_sign:+d}); средняя ошибка {res:.2f} см.')
    for (q1, q2, r, z) in samples:
        _, (tx, tz), _ = g.fk(q1, q2)
        out(f'   поза {q1:5.0f}/{q2:3.0f}: замер ({r:5.1f}; {z:5.1f})  модель ({tx:5.1f}; {tz:5.1f})  расхождение {math.hypot(tx - r, tz - z):.2f} см')
    if res > MAX_RESIDUAL_CM and not force:
        out(f'НЕ записано: ошибка {res:.2f} см больше {MAX_RESIDUAL_CM} см. Скорее всего неверен какой-то замер (см. расхождения выше): '
            f'перемерьте поз с большим расхождением и повторите. Принудительно — флаг --force.')
        return None
    g.save(os.path.join(calib_dir, 'arm_geometry.json'))
    out(f'Записано: {os.path.join(calib_dir, "arm_geometry.json")}')
    lim = Planner(g).reach_limits(0.5)
    out('Полоса достижимости на уровне пола (высота 0.5 см): ' + (f'r = {lim[0]:.1f} … {lim[1]:.1f} см вперёд от оси плеча '
                                                               f'(ширина {lim[1] - lim[0]:.1f} см)' if lim else
                                                               'ПУСТО — рука до пола не достаёт, проверьте замеры/механику'))
    return g


def load_csv(path):
    rows = []
    with open(path, encoding='utf-8') as fh:
        for row in csv.reader(fh):
            if len(row) >= 4 and row[0].strip().replace('.', '').replace('-', '').isdigit():
                rows.append(tuple(float(x.replace(',', '.')) for x in row[:4]))
    return rows


def goto(link, pose, grip, rot_stop, hold_s=0.8, out=None):
    """Плавно (не быстрее ARM_SPEED/2) вести руку из текущей позы в pose; link.send каждые 50 мс."""
    cur = list(goto.cur)
    target = [pose[0], pose[1], grip]
    step = ARM_SPEED / 2 * 0.05
    while max(abs(cur[i] - target[i]) for i in range(3)) > 0.01:
        for i in range(3):
            cur[i] += max(-step, min(step, target[i] - cur[i]))
        link.send(0, 0, [rot_stop, cur[0], cur[1], cur[2]])
        link.poll()
        time.sleep(0.05)
    t0 = time.monotonic()
    while time.monotonic() - t0 < hold_s:
        link.send(0, 0, [rot_stop, cur[0], cur[1], cur[2]])
        link.poll()
        time.sleep(0.05)
    goto.cur = cur


goto.cur = [HOME[1], HOME[2], GRIP_CLOSED]


def run_arm(link, ask, calib_dir, force=False, out=print, poses=POSES):
    out(__doc__.split('ЗАМЕР ТОЧКИ ЗАХВАТА')[1].split('\n\n')[0].strip() + '\n')
    rot_stop = HOME[0]
    samples = []
    goto.cur = [HOME[1], HOME[2], GRIP_CLOSED]
    for (q1, q2) in poses:
        if not (LIMITS[1][0] <= q1 <= LIMITS[1][1] and LIMITS[2][0] <= q2 <= LIMITS[2][1]):
            continue
        if link is not None:
            goto(link, (q1, q2), GRIP_CLOSED, rot_stop)
        ans = ask(f'Поза нижний {q1}°, средний {q2}° (губки сомкнуты). Введите «r z» в см, «п» — пропустить, «к» — закончить: ').strip().lower()
        if ans in ('к', 'k', 'q', 'end'):
            break
        if ans in ('п', 'p', ''):
            continue
        try:
            r, z = (float(x) for x in ans.replace(',', '.').split()[:2])
        except ValueError:
            out('   не понял, пропускаю позу.')
            continue
        samples.append((q1, q2, r, z))
    if link is not None:
        goto(link, HOME[1:3], GRIP_CLOSED, rot_stop)
    if len(samples) < 6:
        out(f'Замеров {len(samples)} — нужно минимум 6. Ничего не записано.')
        return None
    return fit_and_save(samples, calib_dir, force, out)


# ============================ trim ============================
def run_trim(ask, calib_dir, out=print):
    p = os.path.join(calib_dir, 'calc_grasp.json')
    cfg = json.load(open(p, encoding='utf-8')) if os.path.exists(p) else {}
    out('Поправка прицела. После каждого пробного захвата посмотрите, где был предмет относительно губок в момент сжатия.\n'
        'Вводите «бок вылет» в см: бок — предмет ПРАВЕЕ губок (+) / левее (−); вылет — предмет ДАЛЬШЕ (+) / ближе (−).\n'
        'Пустая строка — закончить. Берётся среднее.\n')
    rows = []
    while True:
        a = ask(f'Попытка {len(rows) + 1}: ').strip()
        if not a:
            break
        try:
            y, r = (float(x) for x in a.replace(',', '.').split()[:2])
        except ValueError:
            out('   не понял.')
            continue
        rows.append((y, r))
    if not rows:
        out('Ничего не введено — файл не менялся.')
        return None
    dy, dr = sum(x[0] for x in rows) / len(rows), sum(x[1] for x in rows) / len(rows)
    cfg['bias_y_cm'] = round(cfg.get('bias_y_cm', 0.0) + dy, 2)
    cfg['bias_r_cm'] = round(cfg.get('bias_r_cm', 0.0) + dr, 2)
    os.makedirs(calib_dir, exist_ok=True)
    with open(p, 'w', encoding='utf-8') as fh:
        json.dump(cfg, fh, ensure_ascii=False, indent=2)
    out(f'Среднее по {len(rows)} попыткам: бок {dy:+.2f} см, вылет {dr:+.2f} см. Записано: bias_y_cm = {cfg["bias_y_cm"]}, '
        f'bias_r_cm = {cfg["bias_r_cm"]} ({p}). Проверьте ещё несколько захватов; если промахи ушли — готово.')
    return cfg


# ============================ main ============================
def main():
    ap = argparse.ArgumentParser(description='Калибровка «камера → рука» (комплекс 13_3)')
    ap.add_argument('mode', choices=('show', 'frames', 'arm', 'trim'))
    ap.add_argument('port', nargs='?', help='порт Uno (режим arm; по умолчанию ищется сам)')
    ap.add_argument('--csv', help='arm: замеры из файла «нижний,средний,r,z» вместо робота')
    ap.add_argument('--force', action='store_true', help='arm: записать, даже если ошибка подгонки велика')
    ap.add_argument('--calib', default=CALIB_DIR, help='папка калибровок (по умолчанию calib/data/ в корне комплекса)')
    args = ap.parse_args()
    if args.mode == 'show':
        return show(args.calib) or 0
    if args.mode == 'frames':
        run_frames(input, args.calib)
        return 0
    if args.mode == 'trim':
        run_trim(input, args.calib)
        return 0
    if args.csv:
        g = fit_and_save(load_csv(args.csv), args.calib, args.force) if len(load_csv(args.csv)) >= 6 else None
        if g is None and len(load_csv(args.csv)) < 6:
            print('В файле меньше 6 замеров.')
        return 0 if g else 1
    from robot_common_ver_13 import Link
    link = Link.open_real(args.port)
    time.sleep(0.5)
    try:
        return 0 if run_arm(link, input, args.calib, args.force) else 1
    finally:
        link.send(0, 0, HOME)


if __name__ == '__main__':
    sys.exit(main())
