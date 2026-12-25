"""Offline tests. Every serial byte goes to a memory-only Uno."""
import io
import unittest
from unittest.mock import patch

from lab_near.pick_control import Point, paired_segment
from lab_near.direct_arm import paired_pick, pair_link, measure

if __package__:
    from .test_pair_link import PairPort
else:
    from test_pair_link import PairPort


def fixture():
    # Synthetic transfer functions for the fake port only.
    return dict(source='measured',
                table=dict(rows=[[60, 50, 82, 60, 90], [80, 54, 85, 63, 94]],
                           opened=90, closed=65, lift=[51, 82]),
                home=[40, 70], via=[[45, 77]],
                CH4=[[40, 450, 150], [80, 850, 550]],
                CH8=[[70, 1000, 700], [100, 1300, 1000]],
                min_A1_by_A0_mV=[[100, 660], [230, 680], [370, 800], [600, 850]],
                tolerance_mV=[14, 14], open_A2_mV=[2580, 2595],
                contact_A2_mV=[2730, 2770])


class RoboticPort(PairPort):
    def __init__(self):
        super().__init__()
        self.a0, self.a1, self.a2 = 150, 700, 2589
        self.freeze = False
        self.freeze_jaw = False
        self.jaw = None
        self.readings = iter([2625, 2664, 2685, 2718, 2754, 2754])
        self.history = []
        self.next_scan = 50

    def write(self, message):
        cmd = message.decode().strip()
        if cmd.startswith('PAIR '):
            _, a, b, _, *jaw = cmd.split()
            self.history.append((int(a), int(b), jaw))
            self.a0 = int(a)-300
            if not self.freeze:
                self.a1 = int(b)-300
            if self.jaw and not jaw and not self.freeze_jaw:
                self.a2 = next(self.readings)
            self.jaw = jaw
        return super().write(message)

    def readline(self):
        line = super().readline()
        # Replies can delay a complete ADC line but cannot cancel all future
        # scans if queries repeat at the same interval.
        if not self.replies and (not line or line.startswith(b'T ')) and self.at >= self.next_scan:
            stamp = self.next_scan
            self.next_scan += 50
            data = ' '.join(f'A{i}={round(mv*16/3)}/{mv}'
                            for i, mv in enumerate((self.a0, self.a1, self.a2)))
            return f'T {stamp} {data}\r\n'.encode()
        return line


class Cycle(unittest.TestCase):
    def setUp(self):
        self.port = RoboticPort()
        clock = patch.object(measure.time, "monotonic", lambda: self.port.at/1000)
        clock.start()
        self.addCleanup(clock.stop)
        self.link = pair_link.PairSession(self.port, io.StringIO(), io.StringIO())
        self.plan = paired_pick.BenchPlan(fixture())
        self.point = Point(0, 60)
        self.controller = paired_pick.PairedCycle(self.link, self.plan, self.observe)

    def observe(self):
        return self.port.at/1000, [self.point]

    def test_both_axes_advance_with_elbow_leading(self):
        route = list(paired_segment((10, 20), (30, 40), 1.0))
        self.assertEqual(route[-1], (30, 40))
        for a, b in route[:-1]:
            self.assertGreater(b-20, a-10)
        for a, b in zip([(10, 20)] + route, route):
            self.assertTrue(all(0 < end-start <= 1.00001 for start, end in zip(a, b)))

    def test_end_to_end_preserves_shoulder_during_closure_and_returns(self):
        self.controller.run()
        frames = self.port.history
        self.assertEqual(frames[-1], (450, 1000, []))
        self.assertEqual({(a,b) for a,b,g in frames if g}, {(650,1200)})
        self.assertEqual(sorted({int(g[0]) for a,b,g in frames if g}, reverse=True),
                         [937,907,877,847,820,800])
        self.assertEqual(self.port.a2, 2754)
        self.assertEqual(self.port.commands.count('OFF'), 2)
        self.assertEqual(self.port.commands[-1], 'MASK')

    def test_no_shoulder_advance_past_stalled_elbow(self):
        self.port.freeze = True
        with self.assertRaisesRegex(RuntimeError, 'stalled|clear'):
            self.controller.run()
        self.assertLess(max(a for a,b,g in self.port.history), 500)
        self.assertFalse(any(g for a,b,g in self.port.history))
        self.assertFalse(self.port.ticks)

    def test_mismatched_channel_refuses_before_first_move(self):
        self.port.elbow = "CH9"
        with self.assertRaisesRegex(RuntimeError, "CH9 firmware"):
            self.controller.run()
        self.assertFalse(self.port.history)
        self.assertEqual(self.port.commands[-2:], ["?", "MASK9"])

    def test_measured_ch9_profile_and_unambiguous_channel(self):
        profile = fixture()
        profile["CH9"] = profile["CH8"]
        with self.assertRaisesRegex(ValueError, "exactly one"):
            paired_pick.BenchPlan(profile)
        del profile["CH8"]
        self.port.elbow = "CH9"
        self.controller.plan = paired_pick.BenchPlan(profile)
        self.controller.run()
        self.assertEqual(self.port.commands[-1], "MASK9")
        self.assertEqual(self.port.a2, 2754)
        profile["CH9"][0][1] = 760
        self.assertEqual(paired_pick.BenchPlan(profile).compile(self.point)[0].pulses[1], 760)
        profile["CH9"][0][1] = 759
        with self.assertRaises(ValueError):
            paired_pick.BenchPlan(profile)

    def test_no_lift_on_stationary_open_jaws(self):
        self.port.freeze_jaw = True
        with self.assertRaisesRegex(RuntimeError, 'NO_START'):
            self.controller.run()
        self.assertEqual(self.port.history[-1][:2], (650,1200))

    def test_moved_target_before_descent(self):
        self.controller.observations = lambda: (self.port.at/1000,
                                                [] if self.port.history else [self.point])
        with self.assertRaisesRegex(RuntimeError, 'Target moved'):
            self.controller.run()
        self.assertEqual(max(a for a,b,g in self.port.history), 550)

    def test_stale_image_never_authorises_a_move(self):
        self.controller.observations = lambda: (0., [self.point])
        with self.assertRaisesRegex(RuntimeError, 'confirmed'):
            self.controller.run()
        self.assertFalse(self.port.history)

    def test_reject_uncalibrated_and_interior_obstruction(self):
        profile = fixture()
        profile['source'] = 'simulation_only'
        with self.assertRaises(ValueError):
            paired_pick.BenchPlan(profile)
        profile = fixture()
        profile['min_A1_by_A0_mV'].insert(1, [190, 1000])
        with self.assertRaisesRegex(ValueError, 'support'):
            paired_pick.BenchPlan(profile).compile(self.point)
        with self.assertRaises(ValueError):
            self.plan.compile(Point(40,60))



    def test_camera_calibration_required(self):
        from types import SimpleNamespace as NS
        with self.assertRaises(ValueError):
            paired_pick.PairedCycle.from_camera(self.link, self.plan, lambda: None,
                                               NS(calibrated=False), 'pink')
        self.assertFalse(self.port.commands)

    def test_camera_to_home(self):
        from types import SimpleNamespace as NS
        def latest():
            t = self.port.at / 1000.
            obs = NS(color='pink', t=t, curved=True, conf=.9, ring=(.03, .06, .03),
                     cands=[(0., .06, 0.)])
            return NS(near_ok=True, t=t, near=[obs])
        frames = NS(calibrated=True, arm_yaw_deg=0, robot_to_arm=lambda x,z: (100*z,100*x))
        paired_pick.PairedCycle.from_camera(self.link, self.plan, latest, frames, 'pink').run()
        self.assertEqual(self.port.history[-1], (450, 1000, []))
        self.assertEqual(self.port.a2, 2754)
