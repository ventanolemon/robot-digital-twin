"""Map border, pose correction by the walls and the rear fence."""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from twin.exploration import CELL, HALF, Explorer
from twin.gather import Gather
from twin.sonars import NO_ECHO_MM, directions
from twin.workspace import BEAMS, Fence, Localizer, WorkArea

AREA = WorkArea(-1.2, 2.4, -1.55, 1.55)


def echoes(pose, area=AREA):
    probe = Localizer(area)
    return tuple(round(1000*probe.expected(pose, beam)) for beam in BEAMS)


class TestMapBorder(unittest.TestCase):
    def test_long_echo_and_drift_do_not_leave_the_area(self):
        nav = Explorer(AREA)
        # The pose is 10 cm too far ahead, so every wall echo ends outside.
        for k in range(72):
            yaw = k*math.tau/72
            nav.observe((1.3, .9, yaw), tuple(mm+100 for mm in echoes((1.3, .9, yaw))))
        self.assertFalse(np.any(nav.seen & ~nav.inside))
        rows, cols = np.nonzero(nav.seen)
        x, y = (cols+.5)*CELL-HALF, (rows+.5)*CELL-HALF
        self.assertGreaterEqual(x.min(), AREA.left-CELL)
        self.assertLessEqual(x.max(), AREA.right+CELL)
        self.assertGreaterEqual(y.min(), AREA.bottom-CELL)
        self.assertLessEqual(y.max(), AREA.top+CELL)
        self.assertGreater(nav.grid[nav.cell(AREA.right, .9)], 0)
        room = (AREA.right-AREA.left)*(AREA.top-AREA.bottom)
        self.assertLessEqual(nav.status()['coverage'], room+.01)
        self.assertEqual(nav.status()['area'], AREA.bounds)

    def test_unknown_ground_behind_the_wall_attracts_nobody(self):
        nav = Explorer(AREA)
        nav.pose = (1.9, 0., 0.)
        # Everything inside is known. Only the ground outside is not.
        nav.seen[nav.inside] = True
        nav.grid[nav.inside] = -5
        nav.plan()
        self.assertEqual(nav.path, [])
        # An unseen corner far away is still found, beyond the old 1.1 m limit.
        i, j = nav.cell(-1., -1.3)
        nav.seen[i-3:i+4, j-3:j+4] = False
        nav.grid[i-3:i+4, j-3:j+4] = 0
        nav.plan()
        self.assertTrue(nav.path)
        self.assertLess(math.dist(nav.path[-1], (-1., -1.3)), .6)
        self.assertTrue(all(AREA.gap(*p) > .19 for p in nav.path))

    def test_without_area_nothing_changes(self):
        nav = Explorer()
        self.assertTrue(nav.inside.all())
        self.assertIsNone(nav.status()['area'])
        motion = SimpleNamespace(x=.4, y=-.2, yaw=.3)
        self.assertEqual(nav.locate(motion, (500, 500, 500)), (.4, -.2, .3))


class TestLocalizer(unittest.TestCase):
    def drive(self, area=AREA, slip=.10, obstacle=None):
        """A turn at a true position while the odometry slides sideways."""
        loc = Localizer(area)
        loc.step((0., 0., 0.), echoes((0., 0., 0.)))
        for k in range(1, 121):
            yaw = math.remainder(k*math.tau/60, math.tau)
            mm = echoes((0., 0., yaw))
            if obstacle and obstacle(yaw):
                mm = tuple(min(v, 600) for v in mm)
            loc.step((slip*k/120, -slip*k/120, yaw), mm)
        return loc

    def test_walls_remove_drift(self):
        pose = self.drive().pose
        self.assertLess(math.hypot(*pose[:2]), .02)
        self.assertLess(abs(pose[2]), .02)
        # The same drift stays without the walls.
        self.assertGreater(math.hypot(*self.drive(area=None).pose[:2]), .13)

    def test_obstacles_are_not_taken_for_walls(self):
        pose = self.drive(slip=0., obstacle=lambda yaw: abs(yaw) < 1.).pose
        self.assertLess(math.hypot(*pose[:2]), .02)

    def test_missing_echo_is_no_information(self):
        loc = Localizer(AREA)
        loc.step((0., 0., 0.), (NO_ECHO_MM,)*3)
        loc.step((.1, 0., 0.), (NO_ECHO_MM,)*3)
        self.assertEqual(loc.used, 0)
        self.assertAlmostEqual(loc.pose[0], .1)

    def test_lost_position_is_found_after_a_full_turn(self):
        loc = Localizer(AREA)
        loc.step((0., 0., 0.), None)
        jumps = 0
        for k in range(200):
            yaw = math.remainder(k*math.tau/80, math.tau)
            # The odometry claims (0, 0), the rover stands at (.9, -.6).
            loc.step((0., 0., yaw), echoes((.9, -.6, yaw)))
            jumps += loc.jump is not None
        self.assertEqual(jumps, 1)
        self.assertLess(math.dist(loc.pose[:2], (.9, -.6)), .05)

    def test_relocation_moves_recent_objects_and_clears_the_map(self):
        from twin.spatial import Track
        nav = Gather(AREA)
        nav.memory.frame = 10.
        nav.memory.items = [Track(1, (.5, 0.), 9.9), Track(2, (.5, .5), 1.)]
        nav.seen[30:34, 30:34] = True
        nav.relocated((.3, -.1))
        self.assertFalse(nav.seen.any())
        self.assertAlmostEqual(nav.memory.items[0].point[0], .8)
        self.assertEqual(nav.memory.items[1].point, (.5, .5))


class TestFence(unittest.TestCase):
    def setUp(self):
        self.fence = Fence(AREA, 1.4)

    def test_reverse_slows_down_and_stops_before_the_wall(self):
        free = self.fence.limit((1., 0., 0.), 0., .5, -60., -60.)
        self.assertEqual(free, (-60., -60.))
        self.assertIsNone(self.fence.reason)
        near = self.fence.limit((-.95, 0., 0.), 0., .5, -60., -60.)
        self.assertGreater(near[0], -60.)
        self.assertEqual(self.fence.reason, 'rear')
        self.assertEqual(self.fence.limit((-1.03, 0., 0.), 0., .5, -60., -60.), (0., 0.))
        # Forward and pivots stay with the operator.
        self.assertEqual(self.fence.limit((-1.03, 0., 0.), 0., .5, 40., 40.), (40., 40.))
        self.assertEqual(self.fence.limit((-1.03, 0., 0.), 0., .5, -30., 30.), (-30., 30.))

    def test_climbing_leaves_only_the_way_down(self):
        up = -math.sin(math.radians(40))   # the rear is raised
        self.assertEqual(self.fence.limit((0., 0., 0.), up, .5, -50., -50.), (0., 0.))
        self.assertEqual(self.fence.reason, 'tilt')
        self.assertEqual(self.fence.limit((0., 0., 0.), up, .5, 50., 50.), (50., 50.))
        self.fence.limit((0., 0., 0.), 0., .5, 0., 0.)
        self.assertEqual(self.fence.limit((1., 0., 0.), 0., .5, -50., -50.), (-50., -50.))
        # The steepest ramp is not a wall.
        ramp = math.sin(math.radians(9))
        self.assertEqual(self.fence.limit((1., 0., 0.), ramp, .5, 50., 50.), (50., 50.))


class TestDrivingIntoBorder(unittest.TestCase):
    def test_full_reverse_stays_on_the_floor(self):
        try:
            from run_viewer import Sim
        except ModuleNotFoundError as exc:
            self.skipTest(str(exc))
        for stand, lane in (('empty', 'hill'), ('terrain', 'slope')):
            with self.subTest(stand=stand):
                sim = Sim(stand=stand, lane=lane, objects=[])
                sim.monitor = False
                d = sim.br.d
                while sim.br.t < 4.:
                    if sim.br.k % 25 == 0:
                        sim._apply(dict(cmd='drive', vl=-100, vr=-100))
                    sim.step()
                self.assertGreater(d.body('chassis').xmat[8], .99)
                self.assertGreater(d.qpos[0], -1.06)
                self.assertLess(d.qpos[0], -.9)
                self.assertLess(d.qpos[2], .01)
                nav = sim.explorer
                self.assertFalse(np.any(nav.seen & ~nav.inside))
                self.assertLess(abs(nav.pose[0]-d.qpos[0]), .08)

    def test_edit_keeps_position_and_clears_map(self):
        try:
            from run_viewer import Sim
        except ModuleNotFoundError as exc:
            self.skipTest(str(exc))
        sim = Sim(stand='empty', objects=[])
        sim.monitor = False
        while sim.br.t < 1.5:
            if sim.br.k % 25 == 0:
                sim._apply(dict(cmd='drive', vl=40, vr=40))
            sim.step()
        before = sim.explorer.pose
        sim._apply(dict(cmd='obstacle', action='add', kind='wall_x', x=1.5, y=-1.))
        self.assertFalse(sim.command_error, sim.command_error)
        for _ in range(60):
            sim.step()
        self.assertGreater(before[0], .2)
        self.assertLess(math.dist(sim.explorer.pose[:2], sim.br.d.qpos[:2]), .04)


if __name__ == '__main__':
    unittest.main()
