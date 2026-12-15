"""Parametric printing masters in mm. Run with tools/requirements-cad.txt."""

from pathlib import Path
import math
import json
import numpy as np
import manifold3d as md
import trimesh as tr

DIR = Path(__file__).resolve().parents[1] / 'model/4wd/meshes'
M = md.Manifold
audit = {}


def block(x, y, z, l, w, h):
    return M.cube((l, w, h), center=True).translate((x, y, z + h / 2))


def cyl(x, y, z, d, h, n=32):
    return M.cylinder(h, d / 2, circular_segments=n).translate((x, y, z))


def pad(x, y, z, l, w, h, r=2):
    return M.batch_hull(
        [cyl(x + i * (l / 2 - r), y + j * (w / 2 - r), z, r * 2, h, 20) for i in (-1, 1) for j in (-1, 1)]
    )


def slot(x, y, z, d, h, dx=0, dy=0):
    return M.batch_hull([cyl(x + i * dx / 2, y + i * dy / 2, z, d, h) for i in (-1, 1)])


def read(name):
    t = tr.load(DIR / (name + '.stl'))
    assert t.is_volume, name
    return M(md.Mesh(np.array(t.vertices, dtype='f'), np.array(t.faces, dtype='uint32')))


def save(name, solid):
    assert solid.status() == md.Error.NoError and not solid.is_empty(), name
    mesh = solid.to_mesh()
    t = tr.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts)
    t.export(DIR / (name + '.stl'))
    # Check what actually survived STL float32 serialization.
    t = tr.load(DIR / (name + '.stl'))
    assert t.is_volume and t.body_count == 1, (name, t.is_volume, t.body_count)
    audit[name] = dict(
        size_mm=t.extents.round(3).tolist(),
        volume_mm3=round(t.volume, 1),
        triangles=len(t.faces),
        watertight=bool(t.is_watertight),
    )
    print(name, t.extents.round(3), len(t.faces), flush=True)


def deck_hole(x, y):
    # Recessed M3 pan head. Straight clearance hole below the recess.
    return cyl(x, y, -1, 3.4, 8) + cyl(x, y, 1.45, 6.6, 6)


def tray(name, L, W, anchors, clamps):
    # Long direction = local X. PCB lands on the two 1.4 mm edge rails.
    t = pad(0, 0, 0, L + 5, W + 1, 3.5)
    for x in clamps:
        for i in (-1, 1):
            y = i * (W / 2 + 6)
            tab = pad(x, y - i * 1.6, 0, 12, 16, 3.5, 2.4)
            t += tab
            t -= cyl(x, y, -0.1, 2.9, 5) + cyl(x, y, -0.1, 5.7, 1.9)
    for i in (-1, 1):
        t += block(0, i * (W / 2 - 1.4), 3.45, L, 2.4, 1.45)
        for j in (-1, 1):
            t += block(i * (L / 2 + 1.35), j * (W / 2 - 5), 3.45, 1.7, 6, 2.85)
    for x in (-L * 0.28, 0, L * 0.28):
        t -= pad(x, 0, -1, L * 0.20, W - 17, 8, 2.8)
    for x, y in anchors:
        t -= deck_hole(x, y)
    save('tray_' + name, t)


def pcb_parts():
    tray('uno', 69, 53, [(-30, -24), (-30, 24), (20, -24), (20, 24)], [-16, 15])
    tray('pi', 85, 56, [(x, y) for x in (-22, 20) for y in (-24, 24)], [-27, 27])
    tray('pca', 62, 25, [(x, y) for x in (-24, 24) for y in (-7, 7)], [-14, 14])
    # Base of the clip sits on the tab, 1.4 + 1.6 mm above it is the PCB top.
    clip = pad(0, 6, 0, 9, 11.8, 2.6, 1)
    clip += block(0, 1.1, 2.5, 9, 2, 2.3)
    clip += block(0, 0.45, 3.08, 9, 3.3, 1.72)
    clip -= slot(0, 6.3, -1, 2.9, 5, dy=3.6)
    save('pcb_clamp', clip)


def battery():
    # 73 along X, 60 along Y. The measured 38 mm may reference either end.
    t = pad(0, 0, 0, 78, 65, 5, 3)
    for i in (-1, 1):
        for j in (-1, 1):
            t += pad(i * 37.75, j * 21, 4.9, 2.4, 16, 6.1, 1)
            t += pad(i * 20, j * 31.4, 4.9, 18, 2.2, 6.1, 1)
        t -= slot(0, i * 20, -1, 3.5, 8, dx=5)
        t -= slot(0, i * 20, -1, 6.8, 3.8, dx=5)
        t -= pad(i * 17, 0, -1, 22, 29, 8, 4)
        for x in (-21, 29):
            # Captive M3 nuts. Fasten the pack to the saddle before installing
            # the unit on the chassis from below.
            t -= cyl(x, i * 24, -1, 3.4, 8) + cyl(x, i * 24, 2.25, 6.65, 4, 6)
        t -= cyl(0.75, i * 35, -1, 7.8, 14)
    save('battery_saddle', t)


def servo():
    # Local +Z points along the output shaft, seated at the origin on X,Y.
    # 22.8 x 12.2 x 28.5 including spline. Both tabs removed on the actual robot.
    s = pad(-5.3, 0, 0, 22.8, 12.2, 21.8, 1.0)
    s += cyl(0, 0, 21.7, 11.9, 2.1) + cyl(-6.3, 0, 21.7, 5.8, 2.1)
    # Shoulder seats inside the gear recess, the end passes the 3 mm bore.
    s += cyl(0, 0, 23.7, 4.85, 3.25) + cyl(0, 0, 26.9, 2.7, 1.6)
    s -= cyl(0, 0, 25.9, 1.65, 4)
    save('micro_servo', s)


def tube():
    # Rib peaks define the outside, the collision envelope follows the centreline.
    n, k = 256, 24
    points = []
    faces = []
    for i in range(n):
        t = math.tau * i / n
        c, s = math.cos(t), math.sin(t)
        normal = np.array([28.5 * c, 35 * s, 0.0])
        normal /= np.linalg.norm(normal)
        radius = 12.65 + 0.85 * math.cos(64 * t)
        for j in range(k):
            a = math.tau * j / k
            points.append([35 * c, 28.5 * s, 0] + radius * (normal * math.cos(a) + [0, 0, math.sin(a)]))
            a0 = i * k + j
            b0 = ((i + 1) % n) * k + j
            a1 = i * k + (j + 1) % k
            b1 = ((i + 1) % n) * k + (j + 1) % k
            faces.extend([[a0, b0, b1], [a0, b1, a1]])
    save('pop_tube', M(md.Mesh(np.array(points, dtype='f'), np.array(faces, dtype='uint32'))))


def suspension():
    # Two per axle. The slot clears the spring and the recess nests the upper eye.
    p = pad(0, 0, 0, 30, 10, 20, 1.1)
    for x in (-9.5, 9.5):
        p -= cyl(x, 0, -1, 3.35, 22)
    p -= block(0, 0, -1, 14.4, 12, 16.9)
    for y in (-4.6, 4.6):
        p -= block(0, y, 15.8, 14.4, 2.8, 2.2)
    p -= block(0, 0, 17.9, 16.3, 12, 3)
    p -= cyl(0, 0, -1, 3.5, 23)
    save('shock_support', p)
    save('shock_front', p - block(15, 0, 4.7, 2.6, 12, 16))
    # Lift the arm pivots 3 mm to match the measured Ø72 axle centre.
    fork = tr.load(DIR / 'pivot_bracket.stl')
    v = np.array(fork.vertices, dtype='f')
    # Shorten the web above the bearing, preserving round holes at the foot.
    v[:, 2] += 3 * np.clip((-v[:, 2] - 19) / 4, 0, 1)
    fork = M(md.Mesh(v, np.array(fork.faces, dtype='uint32')))
    save('pivot_72', fork)
    # Retain the 45 degree camera mount at its measured height. A step at
    # the front frees the space over the raised lower camera.
    b = read('rear_bridge')
    b += block(12.1, 0, 0, 1.8, 34, 13)
    b += block(20, 0, 10, 18, 34, 3)
    for y in (-12, 12):
        b -= cyl(18, y, 9, 3.2, 6)
    save('bridge_camera', b)


def sonar():
    # STL X is vertical. The slot spans 72..74.2, its top flange clears
    # the two posts and the front ends of the new supports.
    s = read('sonar_user') - block(76, 0, 55.55, 6, 54, 6)
    for side in (-1, 1):
        s -= cyl(0, 0, 0, 8, 15).rotate((0, 90, 0)).translate((66, 35 * side, 45))
        for y in (12 * side, 24 * side):
            s -= (
                M.cylinder(2.3, 1.48, 3.78, circular_segments=32).rotate((0, 90, 0)).translate((75.75, y, 45))
            )
    save('sonar_fit', s)
    bolt = cyl(0, 0, -9, 2.7, 11)
    bolt += M.cylinder(1.95, 1.35, 3.22, circular_segments=32).translate((0, 0, 1.85))
    bolt += cyl(0, 0, -8.3, 6.2, 2.5, 6)
    save('sonar_bolt', bolt)


if __name__ == '__main__':
    pcb_parts()
    battery()
    servo()
    tube()
    # Deck rows are 84 mm apart, bin ears 86. Two blind pilots differ by 1 mm.
    post = cyl(0, 0, 0, 8.8, 25, 6) - cyl(-0.5, 0, -1, 2.5, 10) - cyl(0.5, 0, 16, 2.5, 10)
    save('standoff_25', post)
    suspension()
    sonar()
    (DIR.parent / 'fittings.json').write_text(json.dumps(audit, indent=2), encoding='utf-8')
