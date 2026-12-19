"""Audit assembled solids at the MuJoCo reset pose. Requires requirements-cad.txt."""

import argparse
import sys
import json
from pathlib import Path
import numpy as np
import trimesh as tr

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from twin.mujoco_bridge import MuJoCoBridge


def bodies(m, d):
    for i in range(m.ngeom):
        g = m.geom(i)
        if g.rgba[3] == 0 or g.type[0] not in (5, 6, 7):
            continue
        if g.type[0] == 7:
            k = g.dataid[0]
            a, b = m.mesh_vertadr[k], m.mesh_faceadr[k]
            t = tr.Trimesh(
                1000 * m.mesh_vert[a : a + m.mesh_vertnum[k]], m.mesh_face[b : b + m.mesh_facenum[k]]
            )
        elif g.type[0] == 6:
            t = tr.creation.box(2000 * g.size)
        else:
            t = tr.creation.cylinder(1000 * g.size[0], 2000 * g.size[1], sections=32)
        T = np.eye(4)
        T[:3, :3] = d.geom_xmat[i].reshape(3, 3)
        T[:3, 3] = d.geom_xpos[i] * 1000
        yield g.name, t.apply_transform(T)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim13', action='store_true', help='check the 70° and 28° camera profile')
    args = parser.parse_args()
    if args.sim13:
        from twin.stack13 import build_bridge

        profile = json.loads((ROOT / 'model/sim13/cameras.json').read_text(encoding='utf-8'))
        br = build_bridge('ont', [], **profile)
    else:
        br = MuJoCoBridge(contacts=True)
    meshes = dict(bodies(br.m, br.d))
    bounds = {k: m.bounds for k, m in meshes.items()}
    # The tyre gives the width at the sidewalls, the tread gives the diameter.
    wheel = np.array([box for name, box in bounds.items() if name.startswith('wheel_lf_')])
    bounds['wheel_lf'] = np.stack((wheel[:, 0].min(axis=0), wheel[:, 1].max(axis=0)))
    for k in (
        'lower_plate',
        'upper_plate',
        'wheel_lf',
        'shock_bracket_3',
        'camera_shoe',
        'sonar_mount',
        'bin_shell',
        'mlf',
    ):
        print(k, bounds[k].round(2).tolist(), flush=True)
    pairs = []
    for i, (a, u) in enumerate(meshes.items()):
        for b, v in list(meshes.items())[i + 1 :]:
            if not any(
                n.startswith(
                    (
                        'tray_',
                        'clip_',
                        'battery',
                        'axle_bolt',
                        'camera_shoe',
                        'shock_bracket',
                        'sonar_',
                        'servo_',
                        'bin_post',
                        'cam_',
                        'near_lens',
                        'far_lens',
                        'pivot_bracket',
                    )
                )
                for n in (a, b)
            ):
                continue
            if (np.minimum(bounds[a][1], bounds[b][1]) - np.maximum(bounds[a][0], bounds[b][0])).min() < 0.02:
                continue
            if not (u.is_volume and v.is_volume):
                print('non-solid', a, b)
                continue
            iv = tr.boolean.intersection([u, v], engine='manifold').volume
            if iv > 0.1:
                pairs.append((a, b, round(float(iv), 3)))
    print('Intersections mm3', pairs, flush=True)
    (ROOT / 'out').mkdir(exist_ok=True)
    report = 'fit_audit_sim13.json' if args.sim13 else 'fit_audit.json'
    (ROOT / 'out' / report).write_text(json.dumps(pairs, indent=2))
    print('clearance', min(box[0, 2] for name, box in bounds.items() if not name.startswith('wheel_')))
    return int(bool(pairs))


if __name__ == '__main__':
    raise SystemExit(main())
