# -*- coding: utf-8 -*-
r"""Захват цели с контактами в MuJoCo: четыре сочетания E-03 в двух вариантах и кадры.

Запуск: .venv\Scripts\python.exe run_grasp.py
Результаты: out/grasp/results.json, out/grasp/frame_*.png, out/grasp/iso_*.png, out/grasp/top_*.png
"""
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco

from twin.geometry import load_geometry
from twin.grasp import DURATION, GraspScenario
from twin.mujoco_bridge import MuJoCoBridge
from twin.twin import load_model

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'grasp')
CASES = ((0.10, 0.05), (0.07, 0.05), (0.07, 0.07), (0.10, 0.07))
ACROSS = ('v6', 0.10, 0.05)      # цель лежит поперёк движения (отдельный случай)
FRAMES = ('pre', 'close', 'lift', 'rotate', 'place', 'done')


ORIG = {}


def render(br, camera, path):
    # камеры следуют за роботом: их положение задаётся относительно текущего центра шасси
    cid = mujoco.mj_name2id(br.m, mujoco.mjtObj.mjOBJ_CAMERA, camera)
    if camera != 'view_top':
        if camera not in ORIG:
            ORIG[camera] = br.m.cam_pos[cid].copy()
        br.m.cam_pos[cid] = ORIG[camera] + [br.d.qpos[0], br.d.qpos[1], 0.0]
        mujoco.mj_forward(br.m, br.d)
    r = mujoco.Renderer(br.m, 720, 960)
    try:
        r.update_scene(br.d, camera=camera)
        plt.imsave(path, r.render())
    finally:
        r.close()


def render_top(br, geo, path, height=0.32):
    """Вид сверху на резервуар: камера view_top переносится над его центром (вверх кадра — вперёд робота)."""
    resv = next(p for p in geo['parts'] if p['name'] == 'reservoir')
    cid = mujoco.mj_name2id(br.m, mujoco.mjtObj.mjOBJ_CAMERA, 'view_top')
    ch = br.body_pos('chassis')
    c, s = math.cos(br.tw.psi), math.sin(br.tw.psi)
    rx, ry = resv['pos'][0], resv['pos'][1]
    br.m.cam_pos[cid] = [ch[0] + c * rx - s * ry, ch[1] + s * rx + c * ry, ch[2] + height]
    br.m.cam_quat[cid] = [0.7071068, 0.0, 0.0, -0.7071068]
    mujoco.mj_forward(br.m, br.d)
    r = mujoco.Renderer(br.m, 720, 960)
    try:
        r.update_scene(br.d, camera='view_top')
        plt.imsave(path, r.render())
    finally:
        r.close()


def run_across(model, geo, variant, stop, length):
    front = geo['params']['front_edge_x']['v']
    x_obj = front + stop + length / 2.0
    br = MuJoCoBridge(model, variant, contacts=True,
                      targets=[{'pos': (x_obj + 0.40, 0.0), 'length': length, 'axis': 'y'}])
    sc = GraspScenario(br, stop=stop, length=length)
    while br.t < 30.0 and not sc.finished:
        sc(br, br.t)
        br.step()
    return br, sc, sc.result()


def main():
    os.makedirs(OUT, exist_ok=True)
    model, geo = load_model(), load_geometry()
    front = geo['params']['front_edge_x']['v']
    results = {}
    for variant in ('v6', 'ont'):
        for stop, length in CASES:
            x_obj = front + stop + length / 2.0
            br = MuJoCoBridge(model, variant, contacts=True,
                              targets=[{'pos': (x_obj + 0.40, 0.0), 'length': length, 'axis': 'x'}])
            sc = GraspScenario(br, stop=stop, length=length)
            shots = set()
            while br.t < 30.0 and not sc.finished:
                sc(br, br.t)
                br.step()
                if variant == 'v6' and stop == 0.10 and length == 0.05:
                    for f in FRAMES:
                        if sc.step == f and f not in shots and sc.t_step > 0.6 * DURATION.get(f, 1.0):
                            shots.add(f)
                            render(br, 'view_grasp', os.path.join(OUT, 'frame_%s.png' % f))
                            if f in ('lift', 'done'):
                                render(br, 'view_iso', os.path.join(OUT, 'iso_%s.png' % f))
            res = sc.result()
            key = '%s: стоп %.0f см, цель %.0f см' % (variant, stop * 100, length * 100)
            results[key] = res
            render_top(br, geo, os.path.join(OUT, 'top_%s_%d_%d.png' % (variant, round(stop * 100), round(length * 100))))
            print('%s → в резервуаре %s, плашмя %s (наклон %.0f°), в переносе %.0f°, высота %.2f м, сжатие %.1f Н, '
                  'ток серво до %.2f А, 5 В мин. %.2f В, Pi отключался %s, энергия %.4f Вт·ч' % (
                      key, res['inside_reservoir'], res['placed_flat'], res['object_tilt_deg'], res['carry_tilt_deg'],
                      res['max_object_z'], res['max_squeeze_n'], res['max_servo_current_a'], res['min_5v'],
                      res['pi_brownout_ever'], res['energy_wh']))
    variant, stop, length = ACROSS
    br, sc, res = run_across(model, geo, variant, stop, length)
    key = '%s: стоп %.0f см, цель %.0f см, поперёк' % (variant, stop * 100, length * 100)
    results[key] = res
    print('%s → в резервуаре %s, макс. высота %.2f м, конечное положение %s' % (key, res['inside_reservoir'], res['max_object_z'], res['object_pos']))
    with open(os.path.join(OUT, 'results.json'), 'w', encoding='utf-8') as f:
        json.dump(results, f, ensure_ascii=False, indent=1)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
