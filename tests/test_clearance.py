"""Wheels must not run over or drag objects that the rover remembers."""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from twin.clearance import SIDE, moved, outline_gap, pivot_room, straight_room
from twin.gather import Gather
from twin.sonars import NO_ECHO_MM, directions
from twin.spatial import SpatialMemory, Track
from twin.workspace import WorkArea

POSE = (0., 0., 0.)


class TestSweep(unittest.TestCase):
    def test_outline(self):
        self.assertLess(outline_gap(0., 0.), 0.)
        self.assertAlmostEqual(outline_gap(.241, 0.), .10)
        self.assertAlmostEqual(outline_gap(0., SIDE+.05), .05)

    def test_rear_wheel_catches_a_ring_beside_the_rover(self):
        ring = [((0., -.24), .06)]
        # The rear right corner swings into it on a left turn first.
        room = pivot_room(POSE, math.pi, ring)
        self.assertLess(room, 1.2)
        self.assertGreater(room, 0.)
        self.assertEqual(pivot_room(POSE, math.tau, [((0., -.60), .06)]), math.tau)
        turned = moved(POSE, turn=room)
        self.assertLess(math.dist(turned[:2], (.065, 0.)), .07)

    def test_moving_away_is_always_possible(self):
        close = [((.17, 0.), .06)]
        self.assertEqual(straight_room(POSE, .10, close), 0.)
        self.assertEqual(straight_room(POSE, -.10, close), .10)
        # A neighbour beside the lane does not block a straight step.
        self.assertEqual(straight_room(POSE, .13, [((.36, .19), .06)]), .13)

    def test_border_is_part_of_the_sweep(self):
        area = WorkArea(-1., 1., -1., 1.)
        self.assertEqual(pivot_room((0., 0., 0.), math.tau, [], area), math.tau)
        self.assertLess(pivot_room((-.83, 0., 0.), math.pi, [], area), math.pi)


class TestProtection(unittest.TestCase):
    def setUp(self):
        self.nav = Gather(WorkArea(-1.2, 2.4, -1.55, 1.55))
        self.nav.start(0., gather=True)
        self.nav.grid[self.nav.inside] = -5
        self.nav.seen[self.nav.inside] = True
        self.clear = (900, 900, 900)
        self.allowed = directions([False]*3)

    def test_turn_goes_the_other_way_or_makes_room(self):
        nav = self.nav
        nav.stage, nav.path, nav.aim = 'frontier', [(0., .6)], 1.4
        nav.memory.items = [Track(1, (0., -.24), 0., hits=4, kind='ring', best=.4)]
        # Whatever is chosen, the simulated wheels never enter the ring.
        pose, ring, avoided = nav.pose, (0., -.24), False
        for _ in range(400):
            nav.aim = math.remainder(1.4-pose[2], math.tau)
            if abs(nav.aim) < .1 and not nav.shift:
                break
            left, right = nav.protect_wheels(1., (-30., 30.) if nav.aim > 0 else (30., -30.),
                                             self.clear, self.allowed)
            avoided |= bool(nav.spin or nav.shift)
            pose = nav.pose = moved(pose, (left+right)*1e-4, (right-left)*1e-3)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            dx, dy = ring[0]-pose[0], ring[1]-pose[1]
            self.assertGreater(outline_gap(dx*c+dy*s, dy*c-dx*s), .0475)
        self.assertTrue(avoided)
        self.assertLess(abs(math.remainder(1.4-pose[2], math.tau)), .2)

    def test_free_pivot_is_not_changed(self):
        self.nav.aim = 1.
        self.assertEqual(self.nav.protect_wheels(1., (-30., 30.), self.clear, self.allowed), (-30., 30.))

    def test_routes_keep_wheels_off_other_objects(self):
        nav = self.nav
        nav.memory.items = [Track(1, (1.5, 0.), 0., hits=5, kind='ring', best=.8),
                            Track(2, (.75, .05), 0., hits=5, kind='flex', best=.5)]
        nav.memory.items[1].state = 'deferred'
        (_, obj, route), = nav.routes(0.)
        self.assertEqual(obj.id, 1)
        self.assertTrue(route, 'the straight way runs over the deferred loop')
        points = [nav.pose[:2], *route]
        for a, b in zip(points, points[1:]):
            for k in range(21):
                p = tuple(u+(v-u)*k/20 for u, v in zip(a, b))
                self.assertGreater(math.dist(p, (.75, .05)), SIDE+.039)

    def test_neighbours_do_not_forbid_a_straight_approach(self):
        nav = self.nav
        nav.memory.items = [Track(1, (.34, .02), 0., hits=2, kind='flex', best=.34),
                            Track(2, (.36, .13), 0., hits=2, kind='flex', best=.38),
                            Track(3, (.36, -.12), 0., hits=2, kind='oval', best=.38)]
        self.assertIn(1, [obj.id for _, obj, _ in nav.routes(0.)])

    def test_no_blind_reverse(self):
        nav = Gather(WorkArea(-1.2, 2.4, -1.55, 1.55))
        self.assertFalse(nav.open_behind(.12))
        nav.trail.append((-.12, 0., 0.))
        self.assertTrue(nav.open_behind(.12))

    def test_stuck_rover_retreats_and_then_asks_for_help(self):
        nav = self.nav
        nav.stage = 'frontier'
        motion = SimpleNamespace(velocity=.2, wheel_speed=.2, yaw_rate=0.)
        nav.push(0., (22., 22.), motion)
        self.assertEqual(nav.push(2.6, (22., 22.), motion), (0., 0.))
        self.assertLess(nav.shift[0], 0.)
        self.assertTrue(nav.rough)
        for k in range(1, 5):
            nav.push(3.*k, (22., 22.), motion)
            nav.push(3.*k+2.6, (22., 22.), motion)
        self.assertFalse(nav.active)
        self.assertIn('застряли', nav.phase)

    def test_ramp_is_bypassed_while_exploring(self):
        nav = self.nav
        nav.stage = 'frontier'
        level = SimpleNamespace(up=(-.02, 0., 1.))
        ramp = SimpleNamespace(up=(.10, 0., .995))
        self.assertFalse(any(nav.leave_ramp(1., level) for _ in range(5)))
        self.assertEqual([nav.leave_ramp(1., ramp) for _ in range(3)], [False, False, True])
        self.assertTrue(nav.rough)

    def test_payload_echo_matches_only_the_ring(self):
        nav = self.nav
        nav.selected = Track(1, (.35, 0.), 1., kind='flex', local=(.35, .02))
        low, high = nav.payload_range(1.)
        self.assertTrue(low < 175 < high)
        self.assertFalse(low < 320 < high)
        self.assertIsNone(nav.payload_range(2.), 'an old picture excuses nothing')


class TestPhantoms(unittest.TestCase):
    def test_moved_object_is_forgotten_only_in_plain_view(self):
        m = SpatialMemory()
        for t in (.1, .2):
            m.update(t, POSE, [(0., .6, 'ring')])
        self.assertEqual(len(m.items), 1)
        for k in range(20):
            m.update(1+.1*k, POSE, [], lambda p: False)
        self.assertEqual(len(m.items), 1)
        for k in range(8):
            m.update(4+.1*k, POSE, [], lambda p: True)
        self.assertEqual(m.items, [])
        for t in (6., 6.1):
            m.update(t, POSE, [(.3, .6, 'ring')])
        self.assertEqual(m.items[0].id, 2, 'an identifier is never reused')


if __name__ == '__main__':
    unittest.main()
