"""Проверка ответов /vision.json старого наблюдателя без сети и устройств."""
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / p) for p in ('common', 'robot_main_ver_13')]
from point_observer_ver_13 import Observer, observe, synchronized


def reply(frame, *, paired=True, **adc):
    stamp = 1 + .3 * frame
    state = dict(target=dict(color='розовый', px=[424, 497], size=[1280, 960]),
                 arm=dict(mv=[1500, 1200, 1100]), paired=paired,
                 offset_ms=[-80, 20, 120] if paired else None,
                 status='готово' if paired else 'ожидание')
    reading = dict(frames=10 + 3 * frame, errors=0, ok=True, raw=8000, mux=4, gain=0)
    reading.update(adc)
    return dict(observe=True, near_ok=True, t=stamp, control_frame_t=stamp,
                control_points=state, adc=reading)


class TestPointObserver(unittest.TestCase):
    def test_delayed_samples_complete_same_camera_frame_once(self):
        mon = Observer()
        for i in range(4):
            self.assertFalse(mon.add(reply(i, paired=False, frames=9 + 3*i)))
            self.assertEqual(mon.add(reply(i)), i >= 2)
            self.assertFalse(mon.add(reply(i, frames=11 + 3*i)))
        self.assertEqual((mon.frames, mon.targets, mon.pairs, mon.stable), (4, 4, 4, 2))

    def test_frozen_counter_and_repeated_camera_frames(self):
        mon = Observer()
        for i in range(5):
            self.assertFalse(mon.add(reply(i, frames=7)))
        self.assertEqual((mon.pairs, mon.stable), (1, 0))
        self.assertFalse(mon.add(reply(4, frames=10)))
        self.assertFalse(mon.add(reply(5, frames=13)))
        self.assertTrue(mon.add(reply(6, frames=16)))

    def test_invalid_live_sample_overrides_cached_arm(self):
        for bad in [dict(raw=0), dict(raw=None), dict(raw=-1), dict(raw=30000),
                    dict(mux=7), dict(gain=1), dict(fault='ошибка'), dict(ok=False)]:
            with self.subTest(bad=bad):
                mon = Observer()
                mon.add(reply(0))
                mon.add(reply(1))
                self.assertFalse(synchronized(reply(2, **bad)))
                self.assertFalse(mon.add(reply(2, **bad)))
                self.assertFalse(mon.add(reply(3)))
                self.assertEqual(mon.stable, 0)

    def test_unpaired_frame_breaks_series(self):
        mon = Observer()
        for i in range(5):
            self.assertFalse(mon.add(reply(i, paired=i != 2)))
        self.assertTrue(mon.add(reply(5)))

    def test_report_counts_triples_without_duplicate_http_samples(self):
        replies = [io.BytesIO(json.dumps(reply(i)).encode()) for i in (0, 1, 2, 2)]
        with patch('point_observer_ver_13.build_opener') as http, patch('time.sleep'), \
                patch('time.monotonic', side_effect=[0, 0, 0, 0, .1, .1, .2, .2, .3, .3, 1]), \
                patch('sys.stdout', new_callable=io.StringIO) as out:
            http.return_value.open.side_effect = replies
            observe(None, .5, None)
        self.assertIn('Устойчивых совпадений по трём кадрам 1.', out.getvalue())


if __name__ == '__main__':
    unittest.main()
