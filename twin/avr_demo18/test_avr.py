"""Optional integration tests. Run python -m unittest twin.avr_demo18.test_avr."""
from pathlib import Path
import shutil
import unittest

from . import AvrUno

MODULE = Path(__file__).resolve().parent
DEPENDENCY = MODULE.parents[1] / "out" / "avr18-node"
MV = (459, 3282, 2265)
OFF = (0,) * 6


@unittest.skipUnless(shutil.which("node") and any(
    (p / "node_modules/avr8js").is_dir() for p in (DEPENDENCY, MODULE)
), "Install Node and the pinned avr8js dependency")
class AvrTest(unittest.TestCase):
    def setUp(self):
        self.uno = AvrUno().__enter__()
        self.addCleanup(self.uno.close)
        self.uno.step(50, MV)
        self.assertEqual(self.uno.exchange(b"HELLO\n"), b"DEMO18 1\r\n")

    def test_clock_and_uart_accounting(self):
        u = self.uno
        begin = u.last["uptime_ms"] - u.last["last_ms"]
        for _ in range(10):
            u.step(25, MV)
            self.assertRegex(u.exchange(b"STATUS\n"), rb"^S IDLE \d+ 459 3282 2265 0 0 0 0\r\n$")
            m = u.last
            self.assertEqual(m["rx_cycles"] + m["processing_cycles"] + m["tx_cycles"], m["cycles"])
            self.assertEqual(m["processing_s"], m["processing_cycles"] / 16_000_000)
            self.assertLess(0, m["processing_cycles"])
            self.assertLess(m["first_ms"], m["last_ms"])
            self.assertLess(m["last_ms"], 10)
        self.assertAlmostEqual(m["uptime_ms"] - m["last_ms"] - begin, 250, delta=.02)
        self.assertTrue(m["watchdog"])
        self.assertEqual(m["i2c_hz"], 100_000)
        self.assertEqual(m["baud"], 117647)
        self.assertTrue(0 < m["peak_stack_bytes"] < 2048)
        self.assertEqual(u.outputs(), OFF)

    def test_encoder_edges_and_reset(self):
        u = self.uno
        u.step(50, MV, (12, -7))
        self.assertEqual(u.exchange(b"STATUS\n").split()[6:8], [b"12", b"-7"])
        u.reset()
        u.step(60, (378, 3285, 2277))
        self.assertRegex(u.exchange(b"STATUS\n"), rb"^S IDLE \d+ 378 3285 2277 0 0 0 0\r\n$")
        self.assertEqual(u.last["boots"], 2)
        self.assertEqual(u.outputs(), OFF)
        self.assertEqual(u.exchange(b"ARM\n"), b"ERR STATE\r\n")  # HELLO forgotten

    def test_adc_loss_is_not_serial_loss(self):
        u = self.uno
        u.missing(adc=True)
        u.step(260, MV)
        self.assertRegex(u.exchange(b"STATUS\n"), rb"^S IDLE \d+ -1 -1 -1 0 0 0 0\r\n$")
        u.missing()
        u.step(80, MV)
        self.assertEqual(u.exchange(b"STATUS\n").split()[3:6], [b"459", b"3282", b"2265"])

    def test_nack_during_startup_reports_fault(self):
        u = self.uno
        u.missing(pca=True)
        u.reset()
        u.step(30, MV)
        self.assertEqual(u.exchange(b"STATUS\n").split()[1], b"FAULT")
        self.assertEqual(u.exchange(b"WHY\n"), b"OFF\r\n")

    def test_pwm_and_application_watchdog(self):
        u = self.uno
        for request in (b"ARM\n", b"POSE 455 1500 1117\n", b"DRIVE 25 400 5000\n"):
            u.step(30, MV)
            self.assertEqual(u.exchange(request), b"OK\r\n")
        self.assertEqual(u.outputs(), (63, 63, 93, 307, 229, 0))
        u.step(400, MV)
        self.assertEqual(u.exchange(b"WHY\n"), b"WATCHDOG\r\n")
        self.assertEqual(u.outputs(), OFF)
        self.assertEqual(u.last["boots"], 1)

    def test_invalid_requests_stay_out_of_emulator(self):
        for invalid in (b"STATUS", b"\n", b"HELLO\nARM\n", b"\0\n"):
            with self.assertRaises(ValueError):
                self.uno.exchange(invalid)
        self.assertEqual(self.uno.exchange(b"WHY\n"), b"NONE\r\n")
