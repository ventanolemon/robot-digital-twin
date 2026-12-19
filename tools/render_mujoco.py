# -*- coding: utf-8 -*-
r"""Экспорт MJCF, отчёт по геометрии и рендеры модели в MuJoCo.

Запуск:  .venv\Scripts\python.exe tools/render_mujoco.py
Результаты: out/mjcf/robot_v6.xml, robot_ont.xml, view_*.png, cam_*.png, grasp_*.png
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco

from twin.geometry import check, load_geometry, pose_for_target, report
from twin.mjcf import build_mjcf
from twin.twin import load_model

OUT = os.path.join(ROOT, 'out', 'mjcf')


def render(m, d, camera, path, h=720, w=960):
    try:
        r = mujoco.Renderer(m, h, w)
    except Exception as exc:
        print('рендер %s не удался: %s %s' % (camera, type(exc).__name__, exc))
        return False
    try:
        r.update_scene(d, camera=camera)
        plt.imsave(path, r.render())
        return True
    except Exception as exc:
        print('рендер %s не удался: %s %s' % (camera, type(exc).__name__, exc))
        return False
    finally:
        r.close()


def fallback_plot(geo, path):
    """Запасной вариант без OpenGL: вид сверху и сбоку по геометрической модели."""
    fig, ax = plt.subplots(1, 2, figsize=(13, 5))
    for p in geo['parts']:
        x, y, z = p['pos']
        sx, sy, sz = p['size']
        ax[0].add_patch(plt.Rectangle((x - sx / 2, y - sy / 2), sx, sy, fill=False, ec='tab:blue', lw=0.8))
        ax[0].text(x, y, p['name'], fontsize=5, ha='center', va='center')
        ax[1].add_patch(plt.Rectangle((x - sx / 2, z - sz / 2), sx, sz, fill=False, ec='tab:blue', lw=0.8))
    for w in geo['wheels']:
        x, y, z = w['pos']
        r = geo['shared']['wheel_d'] / 2
        width = geo['params']['wheel_w']['v']
        ax[0].add_patch(plt.Rectangle((x - r, y - width/2), 2 * r, width, fc='0.2'))
        ax[1].add_patch(plt.Circle((x, z), r, fc='0.2'))
    ax[0].set_aspect('equal'); ax[0].set_title('вид сверху (x — вперёд, y — влево)'); ax[0].set_xlabel('x, м'); ax[0].set_ylabel('y, м')
    ax[1].set_aspect('equal'); ax[1].set_title('вид сбоку (x — вперёд, z — вверх)'); ax[1].set_xlabel('x, м'); ax[1].set_ylabel('z, м')
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main():
    os.makedirs(OUT, exist_ok=True)
    model, geo = load_model(), load_geometry()
    with open(os.path.join(ROOT, 'model', 'geometry_report.md'), 'w', encoding='utf-8') as f:
        f.write(report(geo))
    targets = [{'kind': 'pop_tube', 'pos': (.37, 0.)}]
    for variant in ('v6', 'ont'):
        with open(os.path.join(OUT, 'robot_%s.xml' % variant), 'w', encoding='utf-8') as f:
            f.write(build_mjcf(geo, model, variant, contacts=True, targets=targets))
    bump = build_mjcf(geo, model, 'v6', contacts=True, bump=True)
    with open(os.path.join(OUT, 'robot_4wd_bump.xml'), 'w', encoding='utf-8') as f:
        f.write(bump)
    mb = mujoco.MjModel.from_xml_string(bump)
    db = mujoco.MjData(mb)
    mujoco.mj_resetDataKeyframe(mb, db, 0)
    db.qpos[0], db.qpos[2] = 0.145, 0.006
    mujoco.mj_step(mb, db, nstep=7500)
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = [0.24, 0, 0.055]
    camera.azimuth, camera.elevation, camera.distance = 168, -7, 0.32
    render(mb, db, camera, os.path.join(OUT, 'suspension.png'))
    m = mujoco.MjModel.from_xml_string(build_mjcf(geo, model, 'v6', contacts=True, targets=targets))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    ok = True
    for cam in ('view_iso', 'view_side', 'view_top'):
        ok &= render(m, d, cam, os.path.join(OUT, cam + '.png'))
    camera.lookat[:] = [0.105, 0, 0.145]
    camera.azimuth, camera.elevation, camera.distance = 201, -10, 0.37
    render(m, d, camera, os.path.join(OUT, 'front_unit.png'), h=900, w=1000)
    # Крупный план после штатных видов. Слабый блик показывает рисунок протектора.
    m.vis.headlight.ambient[:] = .53
    m.vis.headlight.diffuse[:] = .36
    m.vis.headlight.specular[:] = .12
    m.geom('floor').rgba[:] = [.49, .53, .58, 1]
    m.site_rgba[:, 3] = 0
    m.light_castshadow[:] = 0
    camera.lookat[:] = d.body('wheel_lf').xpos
    camera.azimuth, camera.elevation, camera.distance = 225, -24, .127
    ok &= render(m, d, camera, os.path.join(OUT, 'wheel.png'), h=560, w=720)
    if not ok:
        fallback_plot(geo, os.path.join(OUT, 'fallback.png'))
    # Проверка камер с кольцом в стартовой позиции профиля 13_3.
    mm = mujoco.MjModel.from_xml_string(build_mjcf(geo, model, 'v6', targets=targets))
    dd = mujoco.MjData(mm)
    mujoco.mj_resetDataKeyframe(mm, dd, 0)
    mujoco.mj_forward(mm, dd)
    for cam in ('cam_near', 'cam_far'):
        render(mm, dd, cam, os.path.join(OUT, cam + '.png'))
    # поза захвата цели на 10 см от переднего края
    front = geo['params']['front_edge_x']['v']
    pose = pose_for_target(geo, (front + 0.10, 0.0, 0.01))
    for jn, val in (('base_yaw', math.radians(pose['yaw_deg'])), ('lower_joint', math.radians(pose['q1'])),
                    ('middle_joint', math.radians(pose['q2']))):
        jid = mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_JOINT, jn)
        dd.qpos[mm.jnt_qposadr[jid]] = val
    mujoco.mj_forward(mm, dd)
    for cam in ('view_grasp', 'view_iso'):
        render(mm, dd, cam, os.path.join(OUT, 'grasp_%s.png' % cam))
    r = check(geo)
    print('вылет на полу %.3f м; поза захвата: невязка %.4f м, углы %s' % (r['reach_floor']['reach_from_front'], pose['dist'], pose['angles']))
    print('файлы в', OUT)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
