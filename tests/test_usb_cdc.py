"""Isolated transport checks. No USB device, twin instance or real sleep."""
import unittest

from twin.usb_cdc import UsbCdc, UsbFault


class TestUsbCdc(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.arrivals = []
        self.reply = b"S IDLE 10 459 3282 2265 0 0 0 0\n"

    def advance(self, dt):
        self.now += dt

    def exchange(self, data):
        self.arrivals.append((self.now, data))
        return self.reply

    def port(self, **kwargs):
        return UsbCdc(lambda: self.now, kwargs.pop("advance", self.advance),
                      kwargs.pop("exchange", self.exchange), **kwargs)

    def request(self, p, data=b"STATUS\n"):
        self.assertEqual(p.write(data), len(data))
        return p.readline()

    def test_8n1_frame_and_flush(self):
        p = self.port()
        self.assertEqual(self.request(p), self.reply)
        trace = p.last
        self.assertEqual(trace.sent_s, 0)
        self.assertAlmostEqual(trace.delivered_s, .001 + 7 * 10 / 115200)
        self.assertEqual(self.arrivals, [(trace.delivered_s, b"STATUS\n")])
        self.assertAlmostEqual(trace.first_s, .005)
        self.assertAlmostEqual(trace.last_s, .009)
        self.assertEqual(trace.read_s, self.now)
        self.assertFalse(trace.timed_out)
        self.assertEqual((p.stats.tx_packets, p.stats.rx_packets), (1, 2))
        self.assertEqual((p.stats.tx_bytes, p.stats.rx_bytes), (7, len(self.reply)))

    def test_full_packet_overlap_and_slow_uart(self):
        self.reply = b"O" * 200 + b"\n"
        p = self.port(baudrate=9600)
        self.assertEqual(self.request(p, b"A" * 69 + b"\n"), self.reply)
        self.assertEqual(p.stats.tx_packets, 2)
        self.assertAlmostEqual(p.last.delivered_s, .001 + 70 * 10 / 9600)
        self.assertGreater(p.last.last_s - p.last.first_s, .19)
        # Total transfer duration is unrelated to the gap timeout.
        self.assertGreater(self.now, p.timeout)
        self.assertFalse(p.last.timed_out)

    def test_host_delay_does_not_delay_the_wire(self):
        p = self.port(fault=lambda t, data: UsbFault(host_delay_s=.130))
        self.assertEqual(self.request(p), self.reply)
        self.assertAlmostEqual(self.now, .130)
        self.assertAlmostEqual(p.last.last_s, .009)
        self.assertEqual(p.stats.timeouts, 0)

    def test_device_time_counts_against_timeout(self):
        def slow(data):
            self.advance(.094)
            return self.reply

        p = self.port(exchange=slow)
        self.assertEqual(self.request(p), b"")
        self.assertTrue(p.last.timed_out)
        self.assertIsNone(p.last.first_s)
        self.assertEqual(p.readline(), self.reply)

    def test_host_delay_masks_slow_transfer(self):
        p = self.port(fault=lambda t, data: UsbFault(host_delay_s=.060, delay_s=.109))
        self.assertEqual(self.request(p), self.reply)
        self.assertGreater(self.now, .109)
        self.assertLess(self.now, .155)

    def test_late_reply_survives_timeout_and_is_identified(self):
        p = self.port(fault=lambda t, data: UsbFault(delay_s=.120) if t == 0 else None)
        old = self.reply
        self.assertEqual(self.request(p), b"")
        self.assertTrue(p.last.timed_out)
        self.assertAlmostEqual(self.now, .095)
        self.reply = b"new\n"
        self.assertEqual(self.request(p), old)
        self.assertEqual(p.last.stale_bytes, len(old))
        self.assertEqual(p.readline(), self.reply)
        self.assertEqual(p.last.stale_bytes, 0)
        self.assertEqual(p.stats.stale_bytes, len(old))
        self.assertEqual((p.stats.reads, p.stats.writes), (3, 2))

    def test_partial_read_and_delayed_tail(self):
        p = self.port(fault=lambda t, data: UsbFault(pause_after=3, pause_s=.110))
        self.assertEqual(self.request(p), b"S I")
        self.assertAlmostEqual(self.now - p.last.last_s, .095)
        self.assertEqual(p.stats.partial, 1)
        self.assertEqual(p.readline(), self.reply[3:])

    def test_short_pause_still_in_one_packet(self):
        self.reply = b"OK\n"
        p = self.port(fault=lambda t, data: UsbFault(pause_after=1, pause_s=.0001))
        self.assertEqual(self.request(p), self.reply)
        self.assertEqual(p.stats.rx_packets, 1)
        self.assertAlmostEqual(self.now, .005)

    def test_drop_and_truncate(self):
        p = self.port(fault=lambda t, data: UsbFault(drop=True) if data == b"X\n"
                      else UsbFault(truncate=len(self.reply) - 1))
        self.assertEqual(self.request(p, b"X\n"), b"")
        self.assertEqual(self.request(p), self.reply[:-1])
        self.assertEqual((p.stats.timeouts, p.stats.partial), (2, 1))
        self.assertEqual(p.stats.dropped, len(self.reply) + 1)

    def test_reset_before_delivery(self):
        def advance(dt):
            self.advance(dt)
            if not p.stats.resets:
                p.reset()

        p = self.port(advance=advance)
        self.assertEqual(self.request(p), b"")
        self.assertFalse(self.arrivals)
        self.assertTrue(p.is_open)
        self.assertEqual(self.request(p), self.reply)

    def test_reset_during_exchange_cancels_answer(self):
        def reboot(data):
            p.reset()
            return self.reply

        p = self.port(exchange=reboot)
        self.assertEqual(self.request(p), b"")
        self.assertAlmostEqual(self.now, p.timeout)
        self.assertEqual(p.stats.resets, 1)
        self.assertEqual(p.stats.rx_packets, 0)

    def test_reset_discards_pending_late_bytes(self):
        p = self.port(fault=lambda t, data: UsbFault(delay_s=.120) if t == 0 else None)
        self.assertEqual(self.request(p), b"")
        p.reset()
        self.reply = b"new\n"
        self.assertEqual(self.request(p), self.reply)
        self.advance(.2)
        self.assertEqual(p.in_waiting, 0)

    def test_disconnect_during_read_and_reopen(self):
        def advance(dt):
            self.advance(dt)
            if not p.stats.disconnects:
                p.disconnect()

        p = self.port(advance=advance)
        with self.assertRaises(OSError):
            self.request(p)
        with self.assertRaises(OSError):
            p.write(b"HELLO\n")
        p.connect()
        self.assertEqual(self.request(p), self.reply)
        p.close()
        self.assertFalse(p.is_open)
        self.assertEqual(p.stats.disconnects, 1)

    def test_pending_input_and_buffer_reset(self):
        self.reply = b"a\nb\nc\n"
        p = self.port(timeout=0.)
        p.write(b"HELLO\n")
        self.assertEqual(p.readline(), b"")
        self.advance(.05)
        self.assertEqual(p.in_waiting, 6)
        self.assertEqual(p.readline(), b"a\n")
        self.assertEqual(p.in_waiting, 4)
        p.reset_input_buffer()
        self.assertEqual(p.in_waiting, 0)

    def test_queue_overflow(self):
        p = self.port(buffer_size=8, fault=lambda t, data: UsbFault(host_delay_s=.020))
        with self.assertRaises(BufferError):
            p.write(b"long command\n")
        self.assertEqual(self.request(p), self.reply[:8])
        self.assertEqual(p.stats.dropped, len(self.reply) - 8)
        self.assertGreater(p.stats.overruns, 1)

    def test_invalid_intervals(self):
        for settings in (dict(timeout=-1), dict(flush_s=-1), dict(baudrate=0),
                         dict(frame_s=0), dict(packet_size=0), dict(buffer_size=0)):
            with self.assertRaises(ValueError):
                self.port(**settings)
        for settings in (dict(pause_s=-1), dict(delay_s=float("nan")), dict(truncate=-1)):
            with self.assertRaises(ValueError):
                UsbFault(**settings)
        with self.assertRaises(RuntimeError):
            self.request(self.port(advance=lambda dt: None))


if __name__ == "__main__":
    unittest.main()
