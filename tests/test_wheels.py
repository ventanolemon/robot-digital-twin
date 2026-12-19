"""Wheel contact, visual alignment, mesh topology and colour isolation."""
import math
import unittest
from collections import Counter

import numpy as np

try:
    import mujoco
except ImportError:
    mujoco = None

from twin.mujoco_bridge import MuJoCoBridge


PARTS = ('tyre', 'tread', 'rim', 'hub', 'hardware')


@unittest.skipUnless(mujoco, 'нужен пакет mujoco')
class TestWheels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        br = MuJoCoBridge(contacts=True)
        cls.m, cls.d, cls.wheels = br.m, br.d, br.geo['wheels']

    def setUp(self):
        mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
        mujoco.mj_forward(self.m, self.d)

    def vertices(self, wheel, part):
        name = wheel + '_' + part
        geom = self.d.geom(name)
        mesh = self.m.geom(name).dataid[0]
        first, count = self.m.mesh_vertadr[mesh], self.m.mesh_vertnum[mesh]
        points = self.m.mesh_vert[first:first+count]
        return points @ geom.xmat.reshape(3, 3).T + geom.xpos - self.d.body(wheel).xpos

    def test_original_cylinder_is_only_contact_and_mass(self):
        for wheel in self.wheels:
            name = wheel['name']
            body, cylinder = self.m.body(name), self.m.geom(name + '_geom')
            self.assertEqual(cylinder.type[0], mujoco.mjtGeom.mjGEOM_CYLINDER)
            self.assertGreater(cylinder.contype[0], 0)
            self.assertEqual(cylinder.rgba[3], 0)
            np.testing.assert_allclose(cylinder.size[:2], [.036, .0175])
            np.testing.assert_allclose(self.m.joint(wheel['joint']).axis, [0, 1, 0])
            self.assertAlmostEqual(body.mass[0], .025)
            np.testing.assert_allclose(body.ipos, [0, 0, 0])
            np.testing.assert_allclose(body.iquat, cylinder.quat)
            np.testing.assert_allclose(body.inertia, [1.065208333e-5, 1.065208333e-5, 1.62e-5])
            for part in PARTS:
                geom = self.m.geom(name + '_' + part)
                self.assertEqual(geom.bodyid[0], body.id)
                self.assertEqual(geom.dataid[0], self.m.mesh('wheel_' + part).id)
                self.assertEqual((geom.contype[0], geom.conaffinity[0]), (0, 0))
                self.assertEqual(geom.rgba[3], 1)

    def test_outward_hubs_dimensions_and_rotation(self):
        for wheel in self.wheels:
            name = wheel['name']
            parts = {part: self.vertices(name, part) for part in PARTS}
            points = np.vstack(list(parts.values()))
            self.assertAlmostEqual(np.hypot(points[:, 0], points[:, 2]).max(), .036, places=7)
            self.assertAlmostEqual(np.ptp(points[:, 1]), .035, places=7)
            side = np.sign(wheel['pos'][1])
            self.assertGreater((parts['hardware'][:, 1] * side).min(), .008)
            self.d.joint(wheel['joint']).qpos[0] += math.pi / 2
            mujoco.mj_forward(self.m, self.d)
            for part, before in parts.items():
                expected = before[:, [2, 1, 0]] * [1, 1, -1]
                np.testing.assert_allclose(self.vertices(name, part), expected, atol=1e-8)

    def test_closed_wound_meshes(self):
        for part in PARTS:
            mesh = self.m.mesh('wheel_' + part).id
            start = self.m.mesh_faceadr[mesh]
            triangles = self.m.mesh_face[start:start + self.m.mesh_facenum[mesh]]
            edges = Counter((face[i-1], face[i]) for face in triangles for i in range(3))
            self.assertTrue(all(n == 1 and a != b and edges[b, a] == 1
                                for (a, b), n in edges.items()), part)

    def test_wheel_colours_are_ignored_by_ring_masks(self):
        from twin.ring_navigation import green, red

        rgb = np.array([self.m.geom('wheel_lf_' + part).rgba[:3] for part in PARTS])
        light = np.linspace(.35, 1.6, 24)[:, None, None]
        bgr = np.clip(255 * light * rgb[:, ::-1], 0, 255).astype(np.uint8)
        self.assertFalse(green(bgr).any())
        self.assertFalse(red(bgr).any())
