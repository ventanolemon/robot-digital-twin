"""Navigation decisions from measurements only."""
from types import SimpleNamespace
import unittest

from twin.exploration import Explorer
from twin.sonars import NO_ECHO_MM, directions


class TestExplorer(unittest.TestCase):
    def setUp(self):
        self.nav = Explorer()
        self.motion = SimpleNamespace(x=0., y=0., yaw=0., yaw_rate=0., valid=True)
        self.clear = (NO_ECHO_MM,)*3
        self.allowed = directions([False]*3)

    def test_no_echo_not_free_and_hit_on_axis(self):
        nav = self.nav
        nav.observe((0.,0.,0.), self.clear)
        self.assertEqual(nav.seen.sum(), 9)
        nav.observe((0.,0.,0.), (.8*1000,*self.clear[1:]))
        self.assertGreater(nav.grid[nav.cell(.971,0)], 0)
        self.assertLess(nav.grid[nav.cell(.6,0)], 0)
        self.assertFalse(nav.seen[nav.cell(1.4,0)])
        self.assertTrue(any(d == -1 for d in nav.status()['grid']))

    def test_no_plan_through_wall_or_unknown(self):
        nav = self.nav
        nav.seen[29:42,28:51] = True
        nav.grid[nav.seen] = -5
        nav.grid[29:42,40] = 5
        nav.plan()
        self.assertTrue(nav.path)
        self.assertTrue(all(nav.cell(*p)[1] <= 36 for p in nav.path))
        self.assertTrue(all(nav.grid[nav.cell(*p)] < 0 for p in nav.path))

    def test_missing_measurement_stops(self):
        nav = self.nav
        nav.start(0.)
        self.assertEqual(nav.tick(.8,self.motion,self.clear,self.allowed), (0.,0.))
        self.assertFalse(nav.active)
        nav.start(1.)
        self.motion.valid = False
        self.assertEqual(nav.tick(1.15,self.motion,self.clear,self.allowed), (0.,0.))
        self.assertFalse(nav.active)

    def test_blocked_does_not_back_up_blindly(self):
        nav = self.nav
        nav.start(0.)
        nav.last_camera = .4
        self.assertEqual(nav.tick(.45,self.motion,(100,80,70),directions([True]*3)), (0.,0.))
        self.assertFalse(nav.active)
