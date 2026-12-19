"""Stationary picking. No USB, no camera or network access."""
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from lab_near.near_pick import load_table
from lab_near.pick_control import Lock, Pick, Point, Table, from_vision

PROFILE = Path(__file__).resolve().parents[1]/'model/sim13/near_pick.json'


class TestPointSelection(unittest.TestCase):
    def setUp(self):
        self.table = load_table(PROFILE, 'simulation_only')
        self.gate = Lock(self.table)

    def test_visible_rim_not_centre_and_shoulder_frame(self):
        # The centre is tempting but hollow. The measured mount has a nonzero offset.
        obs = NS(color='розовый', t=4., curved=True, conf=.9, ring=(.0475, .2, .0375),
                 cands=[(.0475, .2, 0, 0), (.01, .2, 7, 0)])
        frame = NS(near_ok=True, near=[obs], t=4.)
        mount = NS(calibrated=True, arm_yaw_deg=7,
                   robot_to_arm=lambda x,z: (100*(z-.13), 100*(x-.01)))
        pts = from_vision(frame, mount, 'розовый')
        self.assertEqual(len(pts), 1)
        self.assertAlmostEqual(pts[0].x, 0)
        self.assertAlmostEqual(pts[0].y, 70)
        self.assertAlmostEqual(pts[0].phi, 0)
        self.assertFalse(from_vision(frame, mount, 'зелёный'))
        frame.near.append(obs)
        self.assertFalse(from_vision(frame, mount, 'розовый'))
        frame.near.pop()
        obs.t = 3
        self.assertFalse(from_vision(frame, mount, 'розовый'))

    def test_new_consistent_frames_only(self):
        for t, x in [(1,0), (1,0), (1,0), (1.15,1), (1.3,-3), (1.45,-2)]:
            self.assertIsNone(self.gate.observe(t, t, [Point(x,70)]))
        p = self.gate.observe(1.6, 1.6, [Point(-2.5,70)])
        self.assertEqual(p, Point(-2.5,70))

    def test_lost_frame_or_delay_resets_confirmation(self):
        for stamp, now, points in [(1,1,[Point(0,70)]), (1.1,1.1,[Point(0,70)]),
                                   (1.2,1.2,[]), (1.3,1.3,[Point(0,70)]),
                                   (1.4,1.4,[Point(0,70)]), (1.5,2.1,[Point(0,70)])]:
            self.assertIsNone(self.gate.observe(stamp, now, points))
        self.assertEqual(self.gate.reason, 'stale_frame')

    def test_no_extrapolation_no_blind_rotation(self):
        for p in (Point(5,70), Point(0,70,45), Point(0,61), Point(0,90), Point(float('nan'),70)):
            with self.assertRaises(ValueError):
                self.table.plan(p)
        with self.assertRaises(ValueError):
            load_table(PROFILE, 'measured')
        with self.assertRaises(ValueError):
            Table([[70,100,100,100,100]]*2, 124, 72, [125,80])

    def test_interpolated_angles(self):
        steps = dict(self.table.plan(Point(-1,86)))
        self.assertEqual(steps['hover'], (132,73,124))
        self.assertEqual(steps['descend'], (159,106,124))
        self.assertEqual(steps['close'][0:2], steps['descend'][0:2])
        self.assertEqual(steps['close'][2], steps['lift'][2])


class TestController(unittest.TestCase):
    def setUp(self):
        self.pick = Pick(load_table(PROFILE, 'simulation_only'), Point(0,70), (90,90,124), 0)

    def test_frozen_feedback_stops_even_below_tracking_threshold(self):
        for i in range(1,14):
            cmd = self.pick.tick(i*.05, (90,90,124))
        self.assertIsNone(cmd)
        self.assertEqual(self.pick.error, 'no_progress_hover')
        self.assertIsNone(self.pick.tick(.7, self.pick.ref))

    def test_loaded_jaws_take_partial_steps_without_widening_feedback_window(self):
        p = self.pick
        p.i = 2
        p.ref = (160, 101, 81.5)
        p.plan[p.i] = ('close', (160, 101, 79))
        # A full step to 80 would be 4.4° ahead of the measured angle.
        step = p.tick(.05, (160, 101, 84.4))
        self.assertEqual(step, (160, 101, 80.4))
        self.assertEqual(p.stage, 'close')
        for i in range(2, 14):
            step = p.tick(i*.05, (160, 101, 84.4))
        self.assertIsNone(step)
        self.assertEqual(p.error, 'no_progress_close')

    def test_no_descent_if_target_moved(self):
        for i in range(1,80):
            if self.pick.tick(i*.05, self.pick.ref, lambda: [Point(0,80)]) is None:
                break
        self.assertEqual(self.pick.error, 'target_moved_or_lost')
        self.assertEqual(self.pick.ref[2], 124)

    def test_feedback_timeout(self):
        self.assertIsNone(self.pick.tick(.1, self.pick.ref))
        self.assertEqual(self.pick.stage, 'abort')

    def test_single_shot(self):
        seen = []
        for i in range(1,350):
            if self.pick.stage not in seen:
                seen.append(self.pick.stage)
            if self.pick.tick(i*.05, self.pick.ref, lambda: [Point(1,71)]) is None:
                break
        self.assertEqual(seen, ['hover','descend','close','lift','done'])
        self.assertIsNone(self.pick.tick(i*.05+.05, self.pick.ref))


if __name__ == '__main__':
    unittest.main()
