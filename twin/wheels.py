"""Shared wheel visuals. Dimensions in mm, +Z towards the outside of the robot."""
import math
import xml.etree.ElementTree as ET
from functools import lru_cache


def polar(r, angle, z):
    return r * math.cos(angle), r * math.sin(angle), z


class Mesh:
    """Join closed cross-sections to form revolved profiles and bevelled solids."""

    def __init__(self):
        self.vertices = []
        self.faces = []

    def ring(self, points):
        start = len(self.vertices)
        self.vertices.extend(points)
        return list(range(start, len(self.vertices)))

    def join(self, a, b):
        for i in range(len(a)):
            self.faces.extend(((a[i-1], a[i], b[i]), (a[i-1], b[i], b[i-1])))

    def lathe(self, profile, count=64):
        # Closed counterclockwise meridian in the (radius, axial position) plane.
        rings = [self.ring(polar(r, math.tau*i/count, z) for i in range(count)) for r, z in profile]
        for i in range(len(rings)):
            self.join(rings[i-1], rings[i])

    def block(self, outline, center, project):
        """Sweep from the base to a chamfered face. The top follows the tread curvature."""
        x0, y0 = center
        bottom, top = self.ring(project(x0, y0, h) for h in (0, 1))
        rings = [self.ring(project(x0 + (x-x0)*s, y0 + (y-y0)*s, h) for x, y in outline)
                 for s, h in ((1, 0), (.96, .85), (.86, 1))]
        self.join(rings[0], rings[1])
        self.join(rings[1], rings[2])
        for i in range(len(outline)):
            self.faces.extend(((bottom, rings[0][i], rings[0][i-1]),
                               (top, rings[2][i-1], rings[2][i])))

    def xml(self):
        return dict(vertex=' '.join(f'{v:.7g}' for p in self.vertices for v in p),
                    face=' '.join(str(i) for f in self.faces for i in f))


def tyre_meshes():
    tyre, tread = Mesh(), Mesh()
    side = [(22.7, 14.5), (23.6, 15.9), (24.2, 16.45), (24.5, 16.45),
            (24.8, 16.25), (26.0, 16.96), (26.35, 17.38), (26.6, 17.38),
            (26.8, 17.19), (28.5, 17.5), (30.1, 16.9), (31.6, 15.4),
            (32.45, 13.2), (32.8, 10)]
    tyre.lathe([(r, -z) for r, z in side] + side[::-1])

    # Stagger the left and right halves by half a pitch. Both the centre lugs
    # and the shoulders are laid out on the unrolled circumference.
    centre = [(-5, 1.4), (-4, .55), (2.2, .55), (3, 1.4), (3, 3.1),
              (5, 4.4), (5, 6.8), (4.2, 7.6), (-1.2, 7.6), (-2, 6), (-5, 4.4)]
    shoulder = [(-5, 9.1), (-3, 8.25), (2, 8.25), (3.2, 9.2), (3.2, 11.6),
                (5, 13.5), (5, 15.3), (3, 17.15), (-2.4, 17.15), (-4, 15.3),
                (-4, 13.5), (-5, 12)]
    for i in range(20):
        for sign in (1, -1):
            angle = math.tau * (i + (.5 if sign < 0 else 0)) / 20

            def project(u, z, height):
                base = 32.45 - .125 * max(0, z-12)**2
                crown = 36 - .06 * max(0, z-7) - .105 * max(0, z-11)**2
                return polar(base + height*(crown-base), angle + sign*u/36, sign*z)

            tread.block(centre, (0, 4), project)
            angle += sign * math.pi / 20
            tread.block(shoulder, (0, 12.6), project)
    return tyre, tread


def rim_meshes():
    rim, hub, hardware = Mesh(), Mesh(), Mesh()
    # Rolled outer lip, inner barrel, spindle sleeve and recessed centre.
    rim.lathe([(19.5, -14), (22.3, -14), (22.7, -13.6), (22.7, 14.5),
               (23.45, 15.8), (23.1, 16.25), (22.7, 16.25), (22.4, 15.9),
               (20.65, 15.9), (20.45, 16.1), (19.8, 16.1), (19.45, 15.6),
               (19.1, 14), (19.1, 11.5), (19.5, 10.8)])
    hub.lathe([(2.1, -15.5), (5, -15.5), (5.5, -15), (5.5, -7),
               (19.5, -7), (19.5, 10.8), (18.6, 10.2), (18.6, -5.5),
               (5.5, -5.5), (5.5, 4), (2.1, 4)])
    rim.lathe([(2.1, 4), (6, 4), (6.45, 4.45), (6.45, 8.5), (6, 9), (2.1, 9)])
    hub.lathe([(1.4, 9), (4.5, 9), (4.5, 9.6), (4.1, 10), (1.4, 10)])
    hardware.lathe([(1.5, 10), (3.55, 10), (3.55, 11.6), (3.15, 12), (1.5, 12)], 6)
    hub.block([polar(1.45, math.tau*k/6, 0)[:2] for k in range(6)],
              (0, 0), lambda u, v, h: (u, v, 10 + h*2.35))

    # Six pairs of splayed spokes, with a deep offset between hub and flange.
    spoke = [(6.4, .12), (19.2, 3.7), (19.2, 6.5), (17.8, 6.1), (6.4, 1.95)]
    for i in range(6):
        for sign in (-1, 1):
            def project(r, u, height):
                return polar(r, math.tau*i/6 + sign*u/r, 4.8 + .48*(r-6.4) + height*2.8)

            rim.block(spoke[::sign], (12, 2.55), project)

    for count, radius, z, size in ((12, 21.55, 15.9, .66), (6, 5.35, 9, .52)):
        hexagon = [polar(size, math.tau*k/6, 0)[:2] for k in range(6)]
        for i in range(count):
            x, y, _ = polar(radius, math.tau*(i+.5)/count, z)
            hardware.block(hexagon, (0, 0), lambda u, v, h: (x+u, y+v, z+h*.55))
    return rim, hub, hardware


@lru_cache(maxsize=1)
def wheel_meshes():
    tyre, tread = tyre_meshes()
    rim, hub, hardware = rim_meshes()
    return dict(tyre=tyre.xml(), tread=tread.xml(), rim=rim.xml(),
                hub=hub.xml(), hardware=hardware.xml())


COLOURS = dict(tyre='.112 .118 .13 1', tread='.175 .18 .19 1', rim='.065 .30 .73 1',
               hub='.084 .097 .12 1', hardware='.75 .8 .86 1')


def add_wheel_visuals(assets, body, side, diameter, width):
    """Reuse five visual meshes on the four rotating bodies. Contact is the original cylinder."""
    if assets.find("mesh[@name='wheel_tyre']") is None:
        scale = f'{diameter/72} {diameter/72} {width/35}'
        for part, mesh in wheel_meshes().items():
            ET.SubElement(assets, 'mesh', mesh, name='wheel_' + part, scale=scale)
        ET.SubElement(assets, 'material', name='wheel_rubber', specular='.1', shininess='.22')
        ET.SubElement(assets, 'material', name='wheel_metal', specular='.7', shininess='.48')
    for part, rgba in COLOURS.items():
        ET.SubElement(body, 'geom', name=body.get('name') + '_' + part, type='mesh',
                      mesh='wheel_' + part, euler=f'{-side*math.pi/2} 0 0', rgba=rgba,
                      material='wheel_metal' if part in ('rim', 'hardware') else 'wheel_rubber',
                      mass='0', contype='0', conaffinity='0')
