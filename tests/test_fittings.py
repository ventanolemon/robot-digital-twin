import math
import unittest

try:
    import mujoco as mj
except ImportError:
    mj = None
import numpy as np

from twin.mujoco_bridge import MuJoCoBridge
from twin.suspension import mesh_data
from twin.grasp import GraspScenario


def bounds(name):
    v = np.fromstring(mesh_data(name + '.stl')[0], sep=' ').reshape(-1, 3)
    return v.min(0), v.max(0)


class Fittings(unittest.TestCase):
    @unittest.skipUnless(mj, 'нужен пакет mujoco')
    def test_mixed_targets(self):
        targets = [
            dict(kind='pop_tube', pos=(0.35, 0)),
            dict(kind='pop_tube', pos=(0.5, 0), axis='y', mass=0.04),
            dict(kind='ring', pos=(0.65, 0), tube_radius=0.008, segments=24),
            dict(pos=(0.8, 0), length=0.07, yaw=0.3),
        ]
        br = MuJoCoBridge(contacts=True, targets=targets)
        m, d = br.m, br.d
        self.assertEqual(m.geom('target_0_geom').dataid[0], m.geom('target_1_geom').dataid[0])
        self.assertEqual(m.body('target_2').geomnum[0], 24)
        self.assertEqual(m.geom('target_3_geom').type[0], mj.mjtGeom.mjGEOM_CYLINDER)
        for i, (z, mass) in enumerate(((0.014, 0.05), (0.014, 0.04), (0.0085, 0.02), (0.0105, 0.05))):
            name = f'target_{i}'
            self.assertAlmostEqual(d.body(name).xpos[2], z)
            self.assertAlmostEqual(m.body(name).mass[0], mass)
        self.assertAlmostEqual(m.body_mass.sum(), 2 + 0.05 + 0.04 + 0.02 + 0.05)

    def test_print_dimensions(self):
        for name, size in [
            ('micro_servo', (22.8, 12.2, 28.5)),
            ('axle_tower', (26, 47, 15.5)),
            ('axle_saddle', (32, 47, 27)),
            ('camera_shoe', (22, 46.8, 31)),
            ('shock_support', (30, 10, 20)),
            ('shock_front', (30, 10, 20)),
            ('pop_tube', (97, 84, 27)),
            ('lower_plate', (280, 90, 2)),
        ]:
            lo, hi = bounds(name)
            np.testing.assert_allclose(hi - lo, size, atol=0.002)
        for h in (25, 60):
            self.assertAlmostEqual(bounds('standoff_' + str(h))[1][2], h)

    @unittest.skipUnless(mj, 'нужен пакет mujoco')
    def test_photo_revision(self):
        b=MuJoCoBridge(contacts=True)
        m,d=b.m,b.d
        def vertices(name,frame):
            g=m.geom(name)
            k=g.dataid[0]
            start=m.mesh_vertadr[k]
            v=m.mesh_vert[start:start+m.mesh_vertnum[k]]
            world=v@d.geom(name).xmat.reshape(3,3).T+d.geom(name).xpos
            return 1000*(world-d.body(frame).xpos)@d.body(frame).xmat.reshape(3,3)
        for servo,pocket,frame in [('servo_lower','base_attach','arm_base'),
                                   ('servo_middle','link2_geom','link2')]:
            wall=vertices(pocket,frame)[:,1]
            floor=wall[np.isclose(wall,-15.75,atol=.001)]
            self.assertGreater(len(floor),3)
            self.assertAlmostEqual(vertices(servo,frame)[:,1].min()-floor.mean(),5,places=3)
        for station,x in [(1,-105),(3,105)]:
            tower=vertices(f'shock_bracket_{station}','chassis')
            saddle=vertices(f'pivot_bracket_{station}','chassis')
            self.assertAlmostEqual(tower[:,2].min(),73,places=3)
            self.assertAlmostEqual(saddle[:,2].max(),71,places=3)
            for i in (-1,1):
                for j in (-1,1):
                    bolt=vertices(f'axle_bolt_{station}_{i}_{j}','chassis')
                    pos=(bolt.max(0)+bolt.min(0))[:2]/2
                    np.testing.assert_allclose(pos,[x+i*9.5,j*20],atol=.001)
                    for verts in [tower,saddle,vertices('lower_plate','chassis')]:
                        distances=np.linalg.norm(verts[:,:2]-pos,axis=1)
                        self.assertGreaterEqual(sum(abs(distances-(1.5 if verts is not tower and verts is not saddle else 1.65))<.08),8)
        self.assertAlmostEqual(vertices('camera_shoe','chassis')[:,2].max(),106,places=3)

    @unittest.skipUnless(mj, 'нужен пакет mujoco')
    def test_mounting_pattern(self):
        b = MuJoCoBridge(contacts=True)
        m, d = b.m, b.d
        np.testing.assert_allclose(d.geom('lower_plate').xpos[2], 0.072, atol=0.00001)
        np.testing.assert_allclose(d.geom('upper_plate').xpos[2], 0.134, atol=0.00001)
        for tag in ('lf', 'rf', 'lr', 'rr'):
            wheel = d.geom('wheel_' + tag + '_geom')
            self.assertAlmostEqual(abs(wheel.xpos[0]) + 0.036, 0.140)
            self.assertAlmostEqual(abs(wheel.xpos[1]) - 0.0175, 0.0725)
            self.assertAlmostEqual(wheel.xpos[2], 0.036)
        for y in (-24, -12, 12, 24):
            np.testing.assert_allclose(d.geom(f'sonar_bolt_{y}').xpos[:2], [0.131, 0.001 * y], atol=1e-5)
        self.assertEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, 'sonar_bolt_0'), -1)
        self.assertFalse(b.sonar_adr)
        self.assertAlmostEqual(d.camera('cam_far').xpos[2], 0.0905)
        self.assertAlmostEqual(d.camera('cam_near').xmat[8], math.sqrt(0.5))
        self.assertEqual(sum(m.geom(i).name.startswith('clip_screw_') for i in range(m.ngeom)), 12)

    @unittest.skipUnless(mj, 'нужен пакет mujoco')
    def test_real_hole_and_floor_contacts(self):
        b = MuJoCoBridge(contacts=True, targets=[dict(kind='pop_tube', pos=(0.37, 0))])
        m, d = b.m, b.d
        self.assertAlmostEqual(m.body('target_0').mass[0], 0.05)
        # 32 discrete segments leave room in the centre. Visual hull is disabled.
        self.assertEqual(m.geom('target_0_geom').contype[0], 0)
        for j in range(32):
            g = d.geom(f'target_0_rib_{j}')
            self.assertGreater(np.linalg.norm(g.xpos[:2] - [0.37, 0]), 0.027)
        mj.mj_step(m, d, nstep=800)
        self.assertAlmostEqual(d.body('target_0').xpos[2], 0.0135, delta=0.0006)
        self.assertFalse(any(d.warning.number))
        sc = GraspScenario(b)
        self.assertLess(sc._tilt(), 0.1)
        d.qpos[-7:-4] = sc.resv['pos']
        mj.mj_forward(m, d)
        self.assertFalse(sc.result()['inside_reservoir'])
        self.assertFalse(sc.result()['placed_flat'])
