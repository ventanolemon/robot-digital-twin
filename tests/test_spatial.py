"""Object identities, choice and recovery without access to any MuJoCo state."""
import math
from types import SimpleNamespace
import unittest

from twin.gather import Gather
from twin.sonars import directions, NO_ECHO_MM
from twin.spatial import SpatialMemory, Track


class TestMemory(unittest.TestCase):
    def setUp(self):
        self.m = SpatialMemory()
        self.pose = (0., 0., 0.)

    def test_two_frames_odom_rotation_and_revisit(self):
        m = self.m
        m.update(.1, self.pose, [(0., 1., 'flex')])
        m.update(.1, self.pose, [(0., 1., 'flex')])
        self.assertFalse(m.items)
        m.update(.2, (1., -1., math.pi/2), [(0., 1., 'flex')])
        self.assertEqual(len(m.items), 1)
        p = m.items[0]
        self.assertAlmostEqual(p.point[0], 1.)
        self.assertAlmostEqual(p.point[1], 0.)
        m.update(2., self.pose, [])
        m.update(40., (.01,.18,0.), [(0., 1., 'flex')])
        m.update(40.1, (.01,.18,0.), [(0., 1., 'flex')])
        self.assertEqual([(obj.id,obj.hits) for obj in m.items], [(1,4)])
        self.assertGreater(p.point[1], .08)

    def test_two_simultaneous_detections_cannot_claim_one_id(self):
        for t in (.1,.2):
            self.m.update(t, self.pose, [(.05,.9,'ring'), (-.05,.9,'ring')])
        self.m.update(.3, self.pose, [(-.04,.9,'ring'), (.04,.9,'ring')])
        a,b = self.m.items
        self.assertGreater(a.point[1], 0.)
        self.assertLess(b.point[1], 0.)
        self.assertEqual([a.hits,b.hits], [3,3])

    def test_occluded_single_frame_expires_and_retry_requires_sighting(self):
        m = self.m
        for t in (0.,1.):
            m.update(t, self.pose, [(0., .5, 'cube')])
        self.assertFalse(m.items)
        m.update(1.1, self.pose, [(0., .5, 'cube')])
        p, = m.items
        m.defer(p, 2.)
        m.update(3., self.pose, [(0., .5, 'cube')])
        self.assertEqual(p.state, 'deferred')
        m.update(8., self.pose, [])
        self.assertEqual(p.state, 'deferred')
        m.update(9., self.pose, [(0., .5, 'cube')])
        self.assertEqual(p.state, 'seen')
        with self.assertRaises(ValueError):
            m.confirm(p)
        p.state = 'pickup'
        m.confirm(p)
        for t in (10.,10.1):
            m.update(t, self.pose, [(0., .5, 'cube')])
        self.assertEqual(m.collected, [1])
        self.assertEqual(len(m.items), 1)
        self.assertEqual(p.state, 'collected')


class TestGather(unittest.TestCase):
    def setUp(self):
        self.nav = Gather()
        self.nav.start(0., gather=True)
        self.motion = SimpleNamespace(x=0.,y=0.,yaw=0.,yaw_rate=0.,velocity=0.,valid=True)
        self.clear = (NO_ECHO_MM,)*3
        self.allowed = directions([False]*3)

    def test_full_reservoir_keeps_next_loop_on_floor(self):
        n = self.nav
        n.bin_full = True
        n.memory.items = [Track(1, (.35, 0.), 0., kind='flex')]
        self.assertEqual(n.choose(.1), (0., 0.))
        self.assertEqual(n.phase, 'Резервуар заполнен')
        self.assertFalse(n.active)
        self.assertIsNone(n.selected)
        self.assertEqual(n.memory.items[0].state, 'seen')
        self.assertEqual(n.memory.collected, [])

    def test_cost_depends_on_pose_and_clearance(self):
        n = self.nav
        n.memory.items = [Track(1,(-.65,0.),0.), Track(2,(.65,0.),0.)]
        self.assertEqual([p.id for _,p,_ in n.routes(0.)], [2,1])
        n.pose = (0.,0.,math.pi)
        self.assertEqual([p.id for _,p,_ in n.routes(0.)], [1,2])
        n.memory.items[0].point = (-.95,0.)
        n.grid[:,n.cell(-.4,0.)[1]] = 5
        self.assertEqual([p.id for _,p,_ in n.routes(0.)], [2])

    def test_success_replans_and_failure_does_not_score(self):
        n = self.nav
        n.memory.items = [Track(1,(.5,0.),0.), Track(2,(.8,-.5),0.)]
        n.choose(.2)
        self.assertEqual(n.queue, [1,2])
        n.selected.state, n.picking = 'pickup', True
        n.finish_pickup(.3, False)
        self.assertEqual(n.memory.items[0].state, 'deferred')
        self.assertFalse(n.memory.collected)
        n.tick(.65, self.motion, self.clear, self.allowed)
        self.assertEqual(n.selected.id, 2)
        n.selected.state, n.picking = 'pickup', True
        n.finish_pickup(.7, True)
        n.tick(1.05, self.motion, self.clear, self.allowed)
        self.assertEqual(n.stage, 'scan')
        self.assertTrue(n.active)
        self.assertEqual(n.memory.collected, [2])
        self.assertFalse(n.queue)

    def test_use_cleared_space_before_sweeping_with_empty_queue(self):
        n = self.nav
        n.memory.items = [Track(1,(.38,0.),.0,hits=2)]
        n.choose(.1)
        n.selected.state, n.picking = 'pickup', True
        n.finish_pickup(.3, True)
        echoes = (610,480,610)
        n.tick(.65,self.motion,echoes,self.allowed)
        self.assertEqual(n.stage, 'clearance')
        self.assertEqual(n.tick(.72,self.motion,echoes,self.allowed), (20.,20.))
        n.memory.frame = .8
        self.motion.x = .31
        self.assertEqual(n.tick(.8,self.motion,echoes,self.allowed), (0.,0.))
        self.assertEqual(n.stage, 'scan')
        self.assertTrue(n.active)
        self.assertEqual(n.memory.collected, [1])

    def test_empty_queue_clearance_requires_echo_and_drive_permission(self):
        for echoes,zones in ((self.clear,[False]*3), ((450,80,300),[False,True,False])):
            n = Gather()
            n.start(0., gather=True)
            n.memory.frame = .5
            n.probe_start, n.deadline, n.stage = (0.,0.), 3., 'clearance'
            self.assertEqual(n.tick(.55,self.motion,echoes,directions(zones)), (0.,0.))
            self.assertEqual(n.stage, 'scan')

    def test_can_pivot_away_from_blocked_side_on_route(self):
        n = self.nav
        n.memory.frame = .4
        n.stage, n.path, n.deadline = 'frontier', [(0.,-.3)], 5.
        left, right = n.tick(.45, self.motion, (250,80,400), directions([False,True,False]))
        self.assertGreater(left, right)
        self.assertAlmostEqual(left + right, 0.)
        self.assertTrue(n.path)

    def test_long_detour_uses_only_measured_passage_and_replans(self):
        nav = self.nav
        # A U-shaped detour is known but a fresh image still sees the cube.
        nav.grid[21:49,30:58] = -3
        nav.grid[24:46,43] = 4
        nav.memory.items = [Track(1,(1.4,0.),.4,hits=6)]
        nav.memory.frame = .4
        nav.choose(.4)
        self.assertEqual(nav.stage, 'probe')
        self.assertEqual(nav.tick(.45,self.motion,(820,340,500),self.allowed), (22.,22.))
        self.motion.x = .37
        self.assertEqual(nav.tick(.55,self.motion,(450,220,200),self.allowed), (0.,0.))
        self.assertEqual(nav.stage, 'resume')
        self.assertEqual(nav.memory.items[0].state, 'seen')
        self.assertFalse(nav.memory.collected)

    def test_no_probe_through_unknown_or_blocked_region(self):
        for echoes in (self.clear, (120,100,110)):
            nav = Gather()
            nav.start(0., gather=True)
            nav.memory.items = [Track(1,(1.4,0.),.4,hits=6)]
            nav.memory.frame = .4
            nav.choose(.4)
            nav.stage = 'probe'
            nav.probe_start = (0.,0.)
            self.assertEqual(nav.tick(.45,self.motion,echoes,self.allowed), (0.,0.))
            self.assertEqual(nav.memory.items[0].state, 'deferred')

    def test_stale_camera_and_blocked_scan_stop(self):
        n = self.nav
        self.assertEqual(n.tick(.65,self.motion,self.clear,self.allowed),(0.,0.))
        self.assertFalse(n.active)
        n.start(1., gather=True)
        n.memory.frame = 1.4
        self.assertEqual(n.tick(1.45,self.motion,(80,80,80),directions([True]*3)),(0.,0.))
        self.assertFalse(n.active)
        self.assertFalse(n.mission)
