"""Electrical power balance and release of the driving stands' motor brake."""
import unittest

from twin.twin import Twin, load_model


MODEL = load_model()


class TestMotorBrake(unittest.TestCase):
    def test_generator_current_and_power_balance_in_both_directions(self):
        # Prescribe rotor speed until the electrical transient dies away.
        def spin(speed):
            tw = Twin(MODEL)
            tw.external_mech = tw.dynamic_brake = True
            for motor in tw.wheels:
                motor.omega = speed * motor.sigma
            for _ in range(20):
                tw.step()
            return tw

        idle = spin(0.)
        for speed in (250., -250.):
            tw = spin(speed)
            self.assertAlmostEqual(tw.battery.i_dis, idle.battery.i_dis)
            for channel, bridge in enumerate(tw.bridges):
                self.assertTrue(bridge.braking)
                self.assertEqual(bridge.duty, 0.)
                self.assertGreater(bridge.p_loss, 0.)
                self.assertAlmostEqual(bridge.p_loss, -bridge.v_motor() * bridge.i_out)
                mechanical = copper = 0.
                for motor in tw.wheels[channel::2]:
                    # Two identical parallel windings share the same brake path.
                    expected = -motor.k * motor.omega / (motor.r + 2 * bridge.r_brake)
                    self.assertAlmostEqual(motor.i, expected)
                    mechanical -= motor.k * motor.omega * motor.i
                    copper += motor.r * motor.i**2
                self.assertAlmostEqual(mechanical, copper + bridge.p_loss)

    def test_explicit_stop_releases_on_new_drive_without_reversing_pwm(self):
        tw = Twin(MODEL)
        tw.dynamic_brake = True
        tw.pi.vl = tw.pi.vr = 40
        tw.run(.5)
        self.assertGreater(tw.v, .2)
        tw.pi.vl = tw.pi.vr = 0
        tw.run(.55)
        self.assertTrue(all(h.braking and h.duty == 0 for h in tw.bridges))
        self.assertFalse(tw.uno.drive_locked)
        self.assertEqual(tw.uno.integ, [0., 0.])
        self.assertGreater(tw.v, 0.)
        tw.run(1.)
        self.assertLess(abs(tw.v), .01)
        tw.pi.vl = tw.pi.vr = -40
        tw.run(1.4)
        self.assertTrue(all(not h.braking for h in tw.bridges))
        self.assertLess(tw.v, -.2)

    def test_old_models_and_forced_bridge_are_unchanged(self):
        tw = Twin(MODEL)
        tw.step()
        self.assertFalse(any(h.braking for h in tw.bridges))
        tw.dynamic_brake = True
        tw.step()
        self.assertTrue(all(h.braking for h in tw.bridges))
        tw.force_bridge = [(0.4, True), (0.4, False)]
        tw.step()
        self.assertTrue(all(not h.braking and h.duty == .4 for h in tw.bridges))


class TestBrakeOnStand(unittest.TestCase):
    def test_sonar_brakes_then_permits_a_fresh_reverse_command(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest('нужен пакет mujoco')
        from run_viewer import Sim

        sim = Sim(stand='blocks', tyres='tread')
        b = sim.br
        self.assertTrue(b.tw.dynamic_brake)
        sim._apply(dict(cmd='drive', vl=100, vr=100))
        for _ in range(700):
            sim.step()
            if b.tw.uno.drive_locked:
                break
        self.assertTrue(b.tw.uno.drive_locked)
        self.assertTrue(all(h.braking and h.duty == 0 for h in b.tw.bridges))
        # Inertia is retained, each rotor is generating a counter-torque.
        x = b.d.qpos[0]
        self.assertGreater(b.d.qvel[0], .05)
        self.assertTrue(all(w.omega * w.i < 0 for w in b.tw.wheels))
        for _ in range(350):
            sim.step()
        stopped = b.d.qpos[0]
        self.assertGreater(stopped, x)
        self.assertLess(abs(b.d.qvel[0]), .01)
        self.assertIsNone(b.course.contact)
        self.assertTrue(b.tw.uno.front_blocked)
        sim._apply(dict(cmd='drive', vl=-40, vr=-40))
        for _ in range(200):
            sim.step()
        self.assertTrue(all(not h.braking for h in b.tw.bridges))
        self.assertLess(b.d.qpos[0], stopped - .05)
        self.assertFalse(b.d.warning.number.any())
