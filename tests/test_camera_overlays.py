"""Stand cameras, including the exact frames used by navigation."""
import base64
import unittest

import numpy as np

try:
    import cv2
    import mujoco
except ModuleNotFoundError as exc:
    raise unittest.SkipTest(str(exc)) from exc

from run_viewer import Sim
from twin.diagnostic_views import diagnostics
from twin.object_vision import object_observations, stand_overlay


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


class StandCameraTest(unittest.TestCase):
    def scene(self, name, objects=None):
        sim = Sim(stand=name, objects=objects)
        self.addCleanup(lambda: sim.monitor and sim.monitor.close())
        sim._monitor_cameras()
        self.assertFalse(sim.command_error, sim.command_error)
        return sim

    def test_default_corrugated_ring_is_outlined_on_both_cameras_and_marked_on_rim(self):
        sim = self.scene('blocks')
        obs = diagnostics(sim)
        self.assertEqual(obs['color'], 'multi')
        u, v = obs['grip_px']
        self.assertLess(abs(u-240), 10)
        for camera in ('near', 'far'):
            with self.subTest(camera=camera):
                def read(layer):
                    return decode(base64.b64decode(obs['frames'][camera+'-'+layer]))
                raw, marked, mask = read('raw'), read('overlay'), read('mask')
                self.assertGreater(np.count_nonzero(mask[:, :, 0] > 127), 200)
                self.assertGreater(cv2.absdiff(raw, marked).sum(), 50000)
                if camera == 'near':
                    self.assertGreater(int(mask[v, u, 0]), 127)
                    self.assertLess(int(marked[v, u, 0]), 95)
                    self.assertGreater(int(marked[v, u, 1]), 170)
                else:
                    # Default yellow obstacle stands in the centre of the far image.
                    self.assertLess(int(mask[250, 240, 0]), 32)

    def test_each_type_has_a_visible_near_candidate_and_raw_is_unchanged(self):
        for kind, x, y in [('flex', .208, .0214), ('oval', .21, .014),
                           ('ring', .212, .0375), ('cube', .37, 0.)]:
            with self.subTest(kind=kind):
                sim = self.scene('empty', [dict(kind=kind, x=x, y=y)])
                raw = decode(sim.views.images['near'])
                original = raw.copy()
                _, mask, (u, v) = stand_overlay(raw, 'near')
                self.assertGreater(mask[v, u], 0)
                self.assertEqual(sim.views.grip_px, (u, v))
                self.assertEqual(object_observations(None, raw)[0][-1], kind)
                self.assertIsNone(stand_overlay(raw, 'near', show_grip=False)[2])
                np.testing.assert_array_equal(raw, original)
                sim.monitor.close()
                sim.monitor = None

    def test_pick_matches_selected_track_and_disappears_without_evidence(self):
        sim = self.scene('empty', [dict(kind='flex', x=.365, y=y) for y in (-.057,.057)])
        raw = decode(sim.views.images['near'])
        def candidate(left):
            return stand_overlay(raw, 'near', target=('flex', .365, left))[2]
        self.assertLess(candidate(.057)[0], 240)
        self.assertGreater(candidate(-.057)[0], 240)
        self.assertIsNone(candidate(.25))
        self.assertIsNone(stand_overlay(raw, 'near', target=('oval', .365, .057))[2])
        sim._apply(dict(cmd='object', action='clear'))
        sim._monitor_cameras()
        self.assertIsNone(sim.views.grip_px)
        self.assertFalse(decode(sim.views.images['near-mask']).any())

    def test_distant_target_has_contour_but_no_false_grip(self):
        sim = self.scene('empty', [dict(kind='flex', x=.62, y=0.)])
        self.assertIsNone(sim.views.grip_px)
        self.assertGreater(decode(sim.views.images['far-mask']).max(), 127)
        self.assertFalse(decode(sim.views.images['near-mask']).any())
