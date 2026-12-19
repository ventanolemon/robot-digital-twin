# -*- coding: utf-8 -*-
r"""Полный прогон штатной автоматики 13_3 в симуляции: трубка в разных точках области видимости камер.

Робот стоит в начале координат. Трубка кладётся перед ним; программа 13_3 (подрежимы mission,
автомат auto и контроллер захвата) запускается командой «Пуск» и работает по кадрам двух камер
двойника. Записывается, чем закончился каждый заезд: трубка в захвате, потеряна или не взята.

Запуск: .venv\Scripts\python.exe run_vision_grasp.py [--spots 0,1,2] [--time 150] [--verbose]
Результат: out/vision_grasp/results.json, report.md
"""
import argparse
import json
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
import twin.stack13 as s13                                          # noqa: E402
from twin.geometry import load_geometry                             # noqa: E402

PROFILE = os.path.join(ROOT, 'model', 'sim13')
OUT = os.path.join(ROOT, 'out', 'vision_grasp')
FRONT = load_geometry()['params']['front_edge_x']['v']
# Кольцо из двух силиконовых трубочек POP IT: осевая линия — окружность радиуса 3,75 см, масса 20 г,
# податливый контакт (силикон). Те же параметры, что в tools/build_sim13.py.
RING = dict(kind='ring', ring_radius=0.0375, tube_radius=0.01, segments=20, mass=0.020,
            soft=(0.03, 0.85, 0.95, 0.002))
GRIP_KP = 4000.0                      # жёсткость серво захвата профиля симуляции, Н/м (как в tools/build_sim13.py)
# (см от переднего края до центра кольца, боковое смещение центра, см)
SPOTS = [(30, 0, 0), (30, 10, 0), (45, -15, 0), (20, -8, 0), (60, 0, 0), (15, 5, 0), (10, 0, 0), (40, 20, 0)]


def run_spot(spot, limit_s, verbose=False, tol=None, tol_x=None, trace_from=10.0, ambient=0.45,
             record=None):
    d_cm, y_cm, _ = spot
    with open(os.path.join(PROFILE, 'cameras.json'), encoding='utf-8') as fh:
        prof = json.load(fh)
    br = s13.build_bridge('ont', [dict(RING, pos=(FRONT + d_cm / 100.0, y_cm / 100.0))],
                          cameras=prof['cameras'], parts=prof['parts'], grip_kp=GRIP_KP)
    stack = s13.Stack13(br, folder=PROFILE, config=os.path.join(PROFILE, 'detector_config_sim.yaml'),
                        far_folder=os.path.join(PROFILE, 'far'),
                        far_config=os.path.join(PROFILE, 'far', 'detector_config_far_sim.yaml'), sim_clock=True,
                        frame_period=0.1, pre_m=0.04, tol=tol, tol_x=tol_x, sync_frames=True)
    manual = {'vl': 0.0, 'vr': 0.0, 'th': list(stack.robot.arm_target)}
    br.m.vis.headlight.ambient[:] = ambient                  # рассеянный свет; 0,1 — один верхний источник
    br.tw.battery.soc = 1.0                                         # робот заряжен: при 50 % программа 13_3 уходит на возврат
    for _ in range(500):                                            # 1 с: трубка легла на пол; стек держит руку
        br.step()
        stack.step(manual)
    stack.command('start')
    auto, grasp, mission = stack.robot.auto, stack.robot.auto.grasp, stack.mission
    t0, trace, last, lost, t_print = br.t, [], None, 0, br.t
    result = 'timeout'
    while br.t - t0 < limit_s:
        br.step()
        stack.step(manual)
        if record is not None:
            record(br, auto.state, mission.sub)
        if verbose and br.t - t0 >= max(10.0, trace_from) and br.t - t_print >= 0.5:
            t_print = br.t
            tube = br.body_pos('target_0')
            rx, ry, psi = float(br.d.qpos[0]), float(br.d.qpos[1]), br.tw.psi
            dx, dy = tube[0] - rx, tube[1] - ry
            fwd, left = dx * math.cos(psi) + dy * math.sin(psi), -dx * math.sin(psi) + dy * math.cos(psi)
            obs = [(round(o.x, 3), round(o.z, 3), round(o.phi)) for o in auto.perception().tubes]
            tip = [float(v) for v in br.d.sensordata[br.sens['tip']:br.sens['tip'] + 3]]
            tf = (tip[0] - rx) * math.cos(psi) + (tip[1] - ry) * math.sin(psi)
            tl = -(tip[0] - rx) * math.sin(psi) + (tip[1] - ry) * math.cos(psi)
            base = math.degrees(float(br.d.qpos[br.qpos['base_yaw']]))
            print('    %6.1f %-9s %-9s %-5s odom (%+.3f, %+.3f, %+5.0f°) трубка (%+.3f, %+.3f) кончик (%+.3f, %+.3f, %.3f) зазор %.3f основание %+.1f° вижу %s | %s' % (
                br.t - t0, auto.state, grasp.status, getattr(grasp, 'fine_phase', ''), auto.odom.x, auto.odom.z,
                math.degrees(auto.odom.th), -left, fwd, -tl, tf, tip[2], br.jaw_gap(), base, obs, (grasp.msg or mission.msg)[:90]))
        key = (mission.sub, auto.state, grasp.status)
        if key != last:
            if grasp.status == 'lost' and last is not None:
                lost += 1
            # При аварийном останове причина — в сообщении миссии, а не захвата.
            msg = mission.msg if mission.sub == 'Аварийный останов' else (grasp.msg or mission.msg)
            trace.append(dict(t=round(br.t - t0, 2), sub=mission.sub, stage=auto.state, status=grasp.status,
                              msg=msg[:140]))
            print('  %6.1f с  %-18s %-10s %-9s %s' % (br.t - t0, mission.sub, auto.state, grasp.status,
                                                      msg[:110]), flush=True)
            last = key
        if auto.state == 'ГОТОВО':
            result = 'done'
            break
        if grasp.status in ('fail', 'arm_fault') or lost >= 3 or mission.sub == 'Аварийный останов' or stack.error:
            result = grasp.status if grasp.status in ('fail', 'arm_fault') else ('stop' if mission.sub == 'Аварийный останов' or stack.error else 'lost')
            break
    # Где трубка относительно робота и захвата.
    tube = br.body_pos('target_0')
    rx, ry, psi = float(br.d.qpos[0]), float(br.d.qpos[1]), br.tw.psi
    dx, dy = tube[0] - rx, tube[1] - ry
    fwd, left = dx * math.cos(psi) + dy * math.sin(psi), -dx * math.sin(psi) + dy * math.cos(psi)
    tip = [float(v) for v in br.d.sensordata[br.sens['tip']:br.sens['tip'] + 3]]
    held = tube[2] > 0.05 and math.dist(tube, tip) < 0.07
    out = dict(spot=dict(d_cm=d_cm, y_cm=y_cm, yaw_deg=0), result=result, held=held,
               time_s=round(br.t - t0, 1), tries=getattr(grasp, 'tries', 0), replans=getattr(grasp, 'replans', 0), lost=lost,
               tube_robot_cm=[round(-left * 100, 1), round(fwd * 100, 1), round(tube[2] * 100, 1)],
               tube_tip_cm=round(math.dist(tube, tip) * 100, 1), opening_cm=round(br.jaw_gap() * 100, 1),
               robot_pose=[round(rx, 3), round(ry, 3), round(math.degrees(psi), 1)],
               message=(mission.msg if mission.sub == 'Аварийный останов' else (grasp.msg or mission.msg))[:200],
               error=stack.error, trace=trace)
    stack.close()
    return out


ASSUMPTIONS = [
    ('Объект', 'трубочка', 'кольцо из двух силиконовых трубочек POP IT: Ø трубки 2 см, радиус осевой линии 3,75 см '
     '(внешний Ø 9,5 см — по фото реального кольца), масса 20 г, податливый контакт solref 0,03 с',
     'реальные объекты — кольца; масса и податливость — допущения'),
    ('Жёсткость серво захвата', '400 Н/м в двойнике', '4000 Н/м',
     'при 1500 Н/м за допустимые 4° набирается 1,7 Н, а кольцу 20 г нужно от 2,5 Н; при 8000 губки раскачиваются'),
    ('Команда закрытия', 'обучается оператором', 'обучена по силе сжатия 3,0 Н',
     'сила сжатия должна удержать кольцо, а отклонение — уложиться в допуск 4°'),
    ('Поза руки в точке захвата', 'обучается оператором', '162° и 97°',
     'поза 163°/100° упирается челюстью в дальнюю дугу кольца при опускании от дорожной позы'),
    ('Последовательность захвата', 'открыть → опустить → сжать → поднять', 'без изменений',
     'прямое опускание от дорожной позы задевает дальнюю дугу кольца при части положений кольца (см. ниже)'),
    ('Допуск доводки по боковому смещению', '15 мм', 'задаётся параметром --tol-x', 'зазор между губками и трубкой — 5 мм на сторону'),
    ('Точка начала доводки', '25 см до позы захвата', '4 см', 'чтобы доводка шла по ближней камере: она видит пол до 12,6 см от края'),
    ('Зрение', 'vision_color_floor_ver_13: прямая трубка', 'добавлено распознавание кольца: окружность по нижней кромке пятна '
     'и по скелету, точки-кандидаты с шагом 1 см, привязанные к точке касания', 'кольцо нельзя описать одной точкой и осью'),
    ('Слияние двух камер', 'дальняя ведёт, пока трубка целиком в кадре', 'кандидаты ближней камеры главные, дальняя дополняет',
     'у кольца дальняя камера видит дальнюю дугу, ближняя — ближнюю'),
    ('Навигатор', 'препятствие по сонарам', 'сонаров нет: нулевое показание не считается препятствием', 'в двойнике сонары не установлены'),
    ('Условия прогона', 'реальное время', 'часы симуляции, синхронные кадры, рассеянный свет 0,45, заряд 100 %, камера 2 в 640×480',
     'иначе прогон зависел бы от скорости расчёта и просадки батареи двойника'),
]


def report(rows):
    names = {'done': 'взята', 'lost': 'потеряна', 'fail': 'не взята', 'timeout': 'не успел', 'stop': 'остановка',
             'arm_fault': 'отказ руки'}
    tol_x = sorted({r.get('tol_m', [.015])[0] * 1000 for r in rows})
    held = sum(r['held'] for r in rows)
    L = ['# Полный прогон 13.3 в симуляции: кольцо из трубочек POP IT, две камеры', '',
         'Робот в начале координат, перед ним кольцо из двух силиконовых трубочек POP IT. Камера 1 — верхнее крепление, '
         '70° вниз. Камера 2 стоит на нижнем ярусе на высоте 90,5 мм с наклоном 28° вниз. '
         'Программа 13.3 (подрежимы mission, автомат auto, контроллер захвата) запускается командой «Пуск» и работает '
         'по кадрам двух камер двойника.', '',
         '## Что изменено в симуляции по сравнению с комплексом 13.3', '',
         '| Что | В комплексе 13.3 | В симуляции | Почему |', '|---|---|---|---|']
    L += ['| %s | %s | %s | %s |' % a for a in ASSUMPTIONS]
    L += ['', '## Условия и результат', '',
          'Здесь проверяется мягкое кольцо POP IT. Жёсткому кольцу Pop Tube посвящён отдельный '
          '[прогон с контактами](../grasp/pop_tube/results.json).', '',
          'Допуск по боковому смещению в этих заездах составляет %s мм. '
          'При прямом опускании от дорожной позы губка может задеть дальнюю дугу кольца.' %
          ', '.join('%g' % v for v in tol_x), '',
          'Кольцо удержано в %d из %d заездов. Столбец «Итог» отражает состояние контроллера. '
          'Удержание проверяется отдельно по высоте центра кольца и расстоянию до захвата.' % (held, len(rows)), '',
          '## Итог по заездам', '',
          '| Центр кольца, см от края | Сбоку, см | Итог | Кольцо в захвате | Время, с | Попыток | Перезаходов | '
          'Где центр кольца (вправо, вперёд, высота), см |', '|---|---|---|---|---|---|---|---|']
    for r in rows:
        s = r['spot']
        L.append('| %d | %+d | %s | %s | %.0f | %d | %d | %s |' % (
            s['d_cm'], s['y_cm'], names.get(r['result'], r['result']), 'да' if r['held'] else 'нет',
            r['time_s'], r['tries'], r['replans'], r['tube_robot_cm']))
    L += ['', '## Ход каждого заезда', '']
    for i, r in enumerate(rows):
        s = r['spot']
        L += ['### Заезд %d: центр кольца в %d см от края, сбоку %+d см — %s' % (
            i + 1, s['d_cm'], s['y_cm'], names.get(r['result'], r['result'])), '',
              'Итоговое сообщение: «%s». Кольцо в захвате: %s. Попыток %d, перезаходов %d, потерь %d.' % (
                  r['message'], 'да' if r['held'] else 'нет', r['tries'], r['replans'], r['lost']), '',
              '| Время, с | Подрежим | Этап | Статус захвата | Сообщение |', '|---|---|---|---|---|']
        L += ['| %.1f | %s | %s | %s | %s |' % (e['t'], e['sub'], e['stage'], e['status'], e['msg']) for e in r['trace']]
        L.append('')
    return '\n'.join(L).rstrip() + '\n'



def main():
    ap = argparse.ArgumentParser(description='Полный прогон 13_3 по камерам в симуляции')
    ap.add_argument('--spots', default='', help='номера точек через запятую (по умолчанию все)')
    ap.add_argument('--time', type=float, default=150.0, help='предел времени на заезд, с')
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--tol', type=float, default=None, help='допуск доводки по x и z, м (по умолчанию 0,015 — как в комплексе)')
    ap.add_argument('--tol-x', type=float, default=None, help='допуск по боковому смещению, м (по умолчанию 0,015)')
    ap.add_argument('--trace-from', type=float, default=10.0, help='с какого момента печатать подробную трассировку, с')
    ap.add_argument('--ambient', type=float, default=0.45, help='фоновая составляющая света (0,1 — один верхний источник)')
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    idx = [int(v) for v in args.spots.split(',') if v.strip()] if args.spots else list(range(len(SPOTS)))
    results = os.path.join(OUT, 'results.json')
    rows = []                                   # заезды из прошлых запусков сохраняются: частичный прогон обновляет свои точки
    if args.spots and os.path.exists(results):
        try:
            with open(results, encoding='utf-8') as fh:
                rows = [r for r in json.load(fh) if isinstance(r, dict) and 'spot' in r]
        except (OSError, ValueError):
            rows = []
    for i in idx:
        t = time.perf_counter()
        print('заезд %d: трубка %s' % (i + 1, SPOTS[i]), flush=True)
        row = run_spot(SPOTS[i], args.time, args.verbose, args.tol, args.tol_x, args.trace_from, args.ambient)
        row['tol_m'] = [args.tol_x if args.tol_x is not None else (args.tol or 0.015), args.tol if args.tol is not None else 0.015]
        rows = [r for r in rows if (r['spot']['d_cm'], r['spot']['y_cm']) != (SPOTS[i][0], SPOTS[i][1])] + [row]
        rows.sort(key=lambda r: SPOTS.index((r['spot']['d_cm'], r['spot']['y_cm'], r['spot'].get('yaw_deg', 0)))
                  if (r['spot']['d_cm'], r['spot']['y_cm'], r['spot'].get('yaw_deg', 0)) in SPOTS else len(SPOTS))
        print('  → %s, в захвате: %s, %.0f с модельного времени (%.0f с расчёта), попыток %d, перезаходов %d' % (
            row['result'], row['held'], row['time_s'], time.perf_counter() - t, row['tries'], row['replans']), flush=True)
        with open(results, 'w', encoding='utf-8') as fh:
            json.dump(rows, fh, ensure_ascii=False, indent=1)
    with open(os.path.join(OUT, 'report.md'), 'w', encoding='utf-8') as fh:
        fh.write(report(rows))
    print('отчёт:', os.path.join(OUT, 'report.md'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
