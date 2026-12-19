"""Offline fixtures for the isolated Uno sensor logger. Never open a real port."""
import csv
import io
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import MagicMock, patch

from tools import grip_serial


def sample(seq=0, us=0, flags=3, counts=(8, 6, -3, -2)):
    body = struct.pack('<4sBBHI', b'GRP1', flags, 10, seq, us)
    body += struct.pack('<6h', 8192, -4096, 16384, -131, 262, 655)
    body += struct.pack('<4i', *counts)
    crc = 0xFFFF
    for byte in body:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xFFFF
    return body + crc.to_bytes(2, 'little')


class TestGripSerial(unittest.TestCase):
    def test_partial_reads_noise_signed_values_and_units(self):
        output = io.StringIO()
        frame = sample()
        self.assertEqual(len(frame), 42)
        data = b'trailing fragment' * 4 + frame + b'GRP'
        result = grip_serial.convert((bytes([b]) for b in data), output)
        header, row = list(csv.reader(io.StringIO(output.getvalue())))
        self.assertEqual(','.join(header), 't,ax,ay,az,gx,gy,gz,enc_lf,enc_rf,enc_lr,enc_rr')
        self.assertEqual(list(map(float, row)), [0, 500, -250, 1000, -1, 2, 5, 8, 6, -3, -2])
        self.assertEqual(result.mask, 10)
        self.assertTrue(result.eeprom)
        self.assertEqual(result.rows, 1)

    def test_drop_bad_crc_and_failed_imu_without_compressing_time(self):
        bad = bytearray(sample(2, 20000))
        bad[18] ^= 0x80
        raw = sample(0, 0, flags=0) + sample(1, 10000) + bad + sample(3, 30000, flags=2)
        output = io.StringIO()
        result = grip_serial.convert([raw, sample(4, 40000)], output)
        self.assertEqual((result.bad_crc, result.bad_imu, result.missing), (1, 2, 1))
        rows = list(csv.DictReader(io.StringIO(output.getvalue())))
        self.assertEqual([float(r['t']) for r in rows], [0, .03])
        with self.assertRaises(ValueError):
            grip_serial.convert([bad + sample(flags=0)], io.StringIO())

    def test_clock_sequence_and_encoder_rollover(self):
        n = 2**31
        first = sample(65535, 2**32-5000, counts=(n-1, -n, 3, 4))
        second = sample(0, 5000, counts=(-n, n-1, 4, 3))
        decoder = grip_serial.Decoder()
        _, row = list(decoder.feed(first + second))
        self.assertEqual(row[-4:], (n, -n-1, 4, 3))
        self.assertAlmostEqual(float(row[0]), .01)
        self.assertEqual(decoder.missing, 0)
        with self.assertRaises(ValueError):
            list(decoder.feed(sample(1, 4000)))

    def test_read_only_port_and_offline_replay(self):
        serial = MagicMock()
        port = serial.Serial.return_value.__enter__.return_value
        raw = sample(1, 10000) + sample(2, 20004)
        port.read.side_effect = [raw[:20], raw[20:]]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            capture, csv1, csv2 = path/'log.bin', path/'log.csv', path/'replay.csv'
            with patch.dict('sys.modules', serial=serial), patch('sys.stderr', io.StringIO()):
                with patch.object(grip_serial.time, 'monotonic', side_effect=[0, 1, 2, 3]):
                    grip_serial.main(['--port', 'fake', '--seconds', '3', '--raw', str(capture),
                                      '--csv', str(csv1)])
                grip_serial.main(['--input', str(capture), '--csv', str(csv2)])
                with self.assertRaises(SystemExit):
                    grip_serial.main(['--input', str(capture), '--csv', str(csv1)])
            self.assertEqual(capture.read_bytes(), raw)
            self.assertEqual(csv1.read_bytes(), csv2.read_bytes())
            self.assertIn('0.010004,', csv2.read_text())
            serial.Serial.assert_called_once_with('fake', 115200, timeout=.1)
            port.write.assert_not_called()
