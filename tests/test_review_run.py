"""Archived Test versus current viewer replays. No simulator server required."""
from contextlib import closing
import subprocess
import unittest
from unittest.mock import patch

import numpy as np

from tools import review_run as review


class ReplayReview(unittest.TestCase):
    def check_source(self, source, counts):
        for stiffness, count in zip(('soft', 'medium', 'firm'), counts):
            with self.subTest(source=source, stiffness=stiffness):
                with closing(review.open_replay(source, stiffness)) as rep:
                    self.assertEqual(len(rep.frames), count)
                    self.assertEqual(rep.delivered, stiffness != 'firm')
                    picks = list(review.keyframes(rep))
                    self.assertEqual(sorted(set(picks)), picks)
                    for i in picks:
                        rep.seek(i * rep.dt)
                        self.assertEqual(rep.index, i)
                        np.testing.assert_array_equal(rep.br.d.qpos, rep.frames[i][2])
                    self.assertEqual(bool(review.in_bin(rep.br)), rep.delivered)

    def test_current_no_git(self):
        with patch.object(review.subprocess, 'run', side_effect=AssertionError('unexpected Git call')):
            self.check_source('current', (587, 587, 591))

    def test_original_recordings(self):
        try:
            review.read_recording('test', 'medium')
        except RuntimeError as error:
            self.skipTest(f'No local Test archive: {error}')
        self.check_source('test', (589, 587, 591))

    def test_rejects_unknown_names_before_git(self):
        with patch.object(review.subprocess, 'run') as run:
            for source, stiffness in [('origin/Test', 'soft'), ('test', '../firm')]:
                with self.assertRaises(ValueError):
                    review.read_recording(source, stiffness)
            run.assert_not_called()

    def test_integrity_checked_before_unpacking(self):
        with patch.object(review.subprocess, 'run') as run, patch.object(review.gzip, 'GzipFile') as unpack:
            run.return_value.stdout = b'wrong recording'
            with self.assertRaisesRegex(ValueError, 'Контрольная сумма'):
                review.read_recording('test', 'soft')
            unpack.assert_not_called()
            argv = run.call_args.args[0]
            self.assertIn('--no-lazy-fetch', argv)
            self.assertIn('--no-replace-objects', argv)
            self.assertEqual(argv[-1], f'{review.TEST}:experiments/viewer/replays/flex-soft.json.gz')

    def test_no_silent_fallback_when_history_missing(self):
        with patch.object(review.subprocess, 'run', side_effect=subprocess.CalledProcessError(128, 'git')):
            with self.assertRaisesRegex(RuntimeError, review.TEST):
                review.read_recording('test', 'firm')

    def test_incompatible_recording(self):
        data = review.read_recording('current', 'soft')
        data['frames'][1][2][0] = float('nan')
        with patch.object(review, 'read_recording', return_value=data):
            with self.assertRaisesRegex(ValueError, 'Координаты'):
                review.open_replay('current', 'soft')
