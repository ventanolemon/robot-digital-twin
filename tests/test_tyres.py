"""Mechanical tyre checks independent of the viewer's deformed mesh."""
import math
import unittest

import numpy as np

try:
    import mujoco as mj
except ModuleNotFoundError as exc:
    raise unittest.SkipTest('нужен пакет mujoco') from exc

from run_viewer import Sim
from twin.stands import LANES


TAGS = ('lf', 'rf', 'lr', 'rr')


def axle_inertia(b, name):
    """Diagonal term of the generalized mass matrix, excluding motor armature."""
    dof = next(w['dof'] for w in b.wheels if w['name'] == name)
    return b.d.qM[b.m.dof_Madr[dof]] - b.m.dof_armature[dof]


class TestTyres(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rigid = Sim(stand='terrain', lane='curbs', tyres='rigid').br
        cls.tread = Sim(stand='terrain', lane='curbs', tyres='tread').br

    def setUp(self):
        for b in (self.rigid, self.tread):
            mj.mj_resetDataKeyframe(b.m, b.d, 0)
            b.d.qpos[1] = LANES['curbs']
            mj.mj_forward(b.m, b.d)

    def test_change_and_reset_at_same_start(self):
        s = Sim(stand='terrain', lane='rough')
        self.assertEqual(s.snapshot['tyres'], 'tread')
        self.assertEqual(len(s.snapshot['tel']['tyres']['lf']['radial_mm']), 40)
        s._apply(dict(cmd='drive', vl=50, vr=50))
        s._apply(dict(cmd='stand', stand='terrain', lane='rough', tyres='rigid'))
        self.assertEqual(s.snapshot['tyres'], 'rigid')
        self.assertEqual(s.snapshot['manual']['vl'], 0.)
        self.assertEqual(s.snapshot['tel']['tyres']['lf']['radial_mm'], [])
        s._apply(dict(cmd='reset'))
        self.assertEqual(s.snapshot['tyres'], 'rigid')
        self.assertEqual(s.snapshot['lane'], 'rough')
        with self.assertRaises(ValueError):
            s._apply(dict(cmd='stand', stand='terrain', tyres='unknown'))
        self.assertEqual(s.br.tyres, 'rigid')
        s._apply(dict(cmd='stand',stand='blocks',tyres='tread'))
        self.assertEqual(s.br.tyres, 'tread')
        s._apply(dict(cmd='classic'))
        self.assertEqual(s.br.tyres, 'rigid')
        self.assertNotIn('tyres',s.snapshot['tel'])

    def test_mass_and_load_path(self):
        a, b = self.rigid, self.tread
        self.assertAlmostEqual(mj.mj_getTotalmass(a.m), mj.mj_getTotalmass(b.m))
        for tag in TAGS:
            # Include the moving rubber segments in both mass and spin inertia.
            name = 'wheel_' + tag
            self.assertAlmostEqual(a.m.body(name).subtreemass[0], b.m.body(name).subtreemass[0])
            self.assertAlmostEqual(axle_inertia(a, name), axle_inertia(b, name), places=10)
        for br, expected in ((a, '_geom'), (b, '_lug_')):
            mj.mj_step(br.m, br.d, nstep=500)
            floor = br.m.geom('floor').id
            touching = set()
            for c in br.d.contact:
                if floor in c.geom and c.efc_address >= 0 and br.d.efc_force[c.efc_address] > 0:
                    name = br.m.geom(int(sum(c.geom) - floor)).name
                    self.assertTrue(name.startswith('wheel_') and expected in name, name)
                    touching.add(name.split('_')[1])
            self.assertEqual(touching, set(TAGS))

    def test_compression_load_and_rebound(self):
        b = self.tread
        m, d = b.m, b.d
        weight = mj.mj_getTotalmass(m) * -m.opt.gravity[2]

        def settle(extra):
            d.xfrc_applied[m.body('chassis').id, 2] = -extra
            mj.mj_step(m, d, nstep=500)
            self.assertFalse(d.warning.number.any())
            self.assertTrue(np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all())
            state = b.tyre_state()
            loads = [state[tag]['load_n'] for tag in TAGS]
            self.assertAlmostEqual(sum(loads), weight + extra, delta=.03 * weight)
            self.assertGreater(min(loads), 0)
            np.testing.assert_allclose(loads[::2], loads[1::2], rtol=.05)
            for tag in TAGS:
                # Transform the most compressed sector to world coordinates.
                profile = state[tag]['radial_mm']
                angle = math.tau * np.argmax(profile) / len(profile)
                rotation = d.body('wheel_' + tag).xmat.reshape(3, 3)
                direction = rotation @ [math.cos(angle), 0, math.sin(angle)]
                self.assertLess(direction[2], -.8)
            compression = np.mean([state[tag]['compression_mm'] for tag in TAGS])
            # The hub must physically move closer to the floor even though
            # the chassis has a separate compliant suspension.
            height = np.mean([d.body('wheel_' + tag).xpos[2] for tag in TAGS])
            return compression, height

        initial, free_height = settle(0)
        loaded, loaded_height = settle(.3 * weight)
        self.assertGreater(initial, 0)
        self.assertGreater(loaded, initial)
        self.assertLess(loaded_height, free_height)
        recovered, _ = settle(0)
        self.assertAlmostEqual(recovered, initial, delta=.1 * initial)
        # In free fall no tyre should retain a load or a flattened contact patch.
        d.qpos[2] += .3
        mj.mj_step(m, d, nstep=50)
        for tyre in b.tyre_state().values():
            self.assertEqual(tyre['load_n'], 0)
            self.assertLess(max(map(abs, tyre['radial_mm'])), .1 * initial)

    def test_slip_uses_actual_radius_of_loaded_wheel(self):
        # Prescribe pure rolling on one side and sliding on the other.
        for b in (self.rigid, self.tread):
            m, d = b.m, b.d
            mj.mj_step(m, d, nstep=500)
            axle = next(w['dof'] for w in b.wheels if w['name'] == 'wheel_lf')
            speed = 10 * d.body('wheel_lf').xpos[2]
            d.qvel[:] = 0
            d.qvel[0], d.qvel[axle] = speed, 10.
            mj.mj_forward(m, d)
            state = b.tyre_state()
            self.assertGreater(state['lf']['load_n'], 0)
            self.assertLess(state['lf']['slip_m_s'], .005)
            self.assertAlmostEqual(state['rf']['slip_m_s'], speed, delta=.005)

    def test_curb_contact_depends_on_tread_phase(self):
        def reach(b):
            # Fix the axle height and move the undeformed wheel up to the
            # 16 mm edge. Detect first contact without taking a dynamics step,
            # so neither friction nor suspension compliance can cause the effect.
            m, d = b.m, b.d
            curb = m.geom('curbs_4')
            edge = curb.pos[0] - curb.size[0]
            offset = d.body('wheel_lf').xpos[0]
            axle = next(w['qpos'] for w in b.wheels if w['name'] == 'wheel_lf')
            d.qpos[2] += .001
            distances = []
            for angle in np.linspace(0, math.tau/20, 25):
                d.qpos[axle] = angle
                low, high = .02, .04
                for _ in range(16):
                    gap = (low + high) / 2
                    d.qpos[0] = edge - offset - gap
                    mj.mj_fwdPosition(m, d)
                    if any(curb.id in c.geom and
                           m.geom(int(sum(c.geom) - curb.id)).name.startswith('wheel_lf_')
                           for c in d.contact):
                        low = gap
                    else:
                        high = gap
                distances.append(gap)
            return distances

        rigid, tread = reach(self.rigid), reach(self.tread)
        np.testing.assert_allclose(rigid, math.sqrt(.036**2 - (.037 - .016)**2), atol=1e-5)
        self.assertGreater(np.ptp(tread), 1e-5)
        self.assertAlmostEqual(tread[0], tread[-1], delta=1e-5)

    def test_lugs_transmit_longitudinal_force_at_curb(self):
        s = Sim(stand='terrain', lane='curbs', tyres='tread')
        s._apply(dict(cmd='drive', vl=42, vr=42))
        m, d = s.br.m, s.br.d
        curb = m.geom('curbs_0').id
        forces = np.empty(6)
        lugs, edge_forces = set(), []
        for _ in range(600):
            s.step()
            for i, c in enumerate(d.contact):
                if curb not in c.geom or c.efc_address < 0:
                    continue
                name = m.geom(int(sum(c.geom) - curb)).name
                if name.startswith('wheel_lf_lug_'):
                    mj.mj_contactForce(m, d, i, forces)
                    # Resolve the two tangential components onto world +X.
                    fx = forces[1:3] @ c.frame.reshape(3, 3)[1:, 0]
                    if forces[0] > 0 and abs(fx) > .01:
                        lugs.add(name)
                        if abs(c.frame[0]) > .05:  # leading edge, not the flat top
                            edge_forces.append(fx if c.geom[0] == curb else -fx)
            if d.body('wheel_lf').xpos[0] > m.geom(curb).pos[0]:
                break
        self.assertGreater(len(lugs), 1)
        self.assertTrue(any(fx > 0 for fx in edge_forces))
        self.assertGreater(d.body('wheel_lf').xpos[0], m.geom(curb).pos[0])
        self.assertFalse(d.warning.number.any())

    def test_side_echo_stops_new_tyres_without_contact(self):
        s = Sim(stand='blocks', tyres='tread')
        s._apply(dict(cmd='block', index=0, x=.52, y=.11))
        s._apply(dict(cmd='drive', vl=100, vr=100))
        for _ in range(900):
            s.step()
        self.assertIsNone(s.br.course.contact)
        self.assertEqual(s.br.tw.uno.sonar_stop, (False, True, False))
        self.assertTrue(s.br.tw.uno.drive_locked)
        self.assertLess(abs(s.br.d.qvel[0]), .01)
        self.assertFalse(s.br.d.warning.number.any())
