"""Офлайн-проверка отбора измерений для одной ступени сервотестера."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'robot_main_ver_13'))
from point_feedback_sample import analyze


def packet(frame, **changes):
    adc = dict(frames=frame, errors=7, ok=True, fault=None, mux=5, gain=0, raw=8000)
    adc.update(changes)
    return dict(observe=True, adc=adc)


def aligned(i, mv=1500):
    return dict(packet(10 + 6*i, mux=6, raw=0), control_frame_t=2 + .3*i,
                control_points=dict(paired=True, arm=dict(mv=[0, mv, None]),
                                    offset_ms=[None, -100, None]))


class TestFeedbackSample(unittest.TestCase):
    def test_time_and_channel_separate_from_latest_adc(self):
        rows = []
        for i, mv in enumerate([1501, 1504, 1503, 1500, 1507]):
            first, repeat = aligned(i, mv), aligned(i, mv)
            repeat['adc']['frames'] += 1
            repeat['control_frame_t'] += .051
            repeat['control_points']['offset_ms'][1] = -150
            rows.extend([first, first, repeat])
        result = analyze(rows, 8)
        self.assertEqual(result, dict(input='AIN1', channel='CH8', source='arm.mv',
                                      count=5, median_mv=1503, spread_mv=7, stable=True))
        self.assertEqual(result, analyze(rows, 'ain1'))
        self.assertEqual(result, analyze(rows, 'CH8'))
        for channel in ('CH4', 'CH6', 'CH9'):
            with self.assertRaises(ValueError):
                analyze(rows, channel)

    def test_no_extra_votes_from_old_adc_or_old_aligned_sample(self):
        rows = [aligned(i) for i in range(4)]
        duplicate = aligned(4)
        duplicate['adc']['frames'] = rows[-1]['adc']['frames']
        with self.assertRaises(ValueError):
            analyze(rows + [duplicate], 'CH8')
        old = aligned(3)
        old['adc']['frames'] += 2
        with self.assertRaises(ValueError):
            analyze(rows + [old], 'CH8')

    def test_faults_and_bad_measurements_excluded(self):
        for bad in (dict(errors=8), dict(ok=False), dict(fault=1), dict(gain=1)):
            with self.subTest(bad=bad):
                rows = [aligned(i) for i in range(5)]
                rows[-1]['adc'].update(bad)
                with self.assertRaises(ValueError):
                    analyze(rows, 8)
        for mv in (0, None, float('nan'), 5101):
            with self.assertRaises(ValueError):
                analyze([aligned(i, mv) for i in range(5)], 8)

    def test_adc_fallback_after_two_adjacent_mux_frames(self):
        rows = []
        for i in range(5):
            frame = 10 + i*6
            rows.extend([packet(frame, raw=1), packet(frame), packet(frame+1, raw=8000+i),
                         packet(frame+2, mux=6, raw=0)])
        result = analyze(rows, 'AIN1')
        self.assertEqual((result['source'], result['count']), ('adc.raw', 5))
        self.assertEqual(result['median_mv'], 1500.375)
        self.assertEqual(result['spread_mv'], .75)
        self.assertTrue(result['stable'])

    def test_missing_alignment_and_other_inputs_unpowered(self):
        rows = [packet(i) for i in range(1, 7)]
        for row in rows:
            row.update(control_points=dict(arm=dict(mv=[None, 1500, 0]), offset_ms=None,
                                           paired=False))
        self.assertEqual(analyze(rows, 'CH8')['count'], 5)
        with self.assertRaises(ValueError):
            analyze(rows[:-1], 'CH8')

    def test_no_fallback_after_skips_changed_mux_or_errors(self):
        for rows in ([packet(2*i) for i in range(1, 15)],
                     [packet(i, mux=4 + i % 2) for i in range(1, 15)],
                     [packet(i, gain=i % 2) for i in range(1, 15)],
                     [packet(i, errors=i//2) for i in range(1, 15)],
                     [packet(i, raw=0) for i in range(1, 15)],
                     [packet(i, ok=bool(i % 2)) for i in range(1, 15)]):
            with self.assertRaises(ValueError):
                analyze(rows, 'CH8')

    def test_no_mixing_sources_or_sessions(self):
        with self.assertRaises(ValueError):
            analyze([aligned(i) for i in range(4)] + [packet(50), packet(51)], 8)
        with self.assertRaises(ValueError):
            analyze([aligned(i) for i in range(5)] + [packet(1)], 8)

    def test_large_spread_reported_without_removing_outlier(self):
        result = analyze([aligned(i, 1513 if i == 3 else 1500) for i in range(5)], 8)
        self.assertEqual((result['median_mv'], result['spread_mv']), (1500, 13))
        self.assertFalse(result['stable'])


if __name__ == '__main__':
    unittest.main()
