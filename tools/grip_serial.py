"""Read the independent grip_sensors bench stream. No serial commands."""
import argparse
from binascii import crc_hqx
from contextlib import ExitStack
import csv
import math
from pathlib import Path
import struct
import sys
import time


HEADER = ('t', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'enc_lf', 'enc_rf', 'enc_lr', 'enc_rr')
MAGIC = b'GRP1'
FRAME = struct.Struct('<4sBBHI6h4iH')


class Decoder:
    """Resynchronise at a verified frame boundary, including across short USB reads."""

    def __init__(self):
        self.buffer = bytearray()
        self.seq = self.us = self.mask = self.counts = None
        self.elapsed = self.rows = self.bad_crc = self.missing = self.bad_imu = 0
        self.eeprom = False

    def feed(self, chunk):
        self.buffer.extend(chunk)
        while len(self.buffer) >= FRAME.size:
            i = self.buffer.find(MAGIC)
            if i < 0:
                del self.buffer[:1-len(MAGIC)]
                break
            del self.buffer[:i]
            if len(self.buffer) < FRAME.size:
                break
            _, flags, mask, seq, us, *values, crc = FRAME.unpack_from(self.buffer)
            if crc_hqx(self.buffer[:FRAME.size-2], 0xFFFF) != crc:
                self.bad_crc += 1
                del self.buffer[0]
                continue
            del self.buffer[:FRAME.size]
            if flags & ~3 or mask > 31:
                raise ValueError('Неизвестная конфигурация GRP1')
            if self.seq is not None:
                steps = (seq - self.seq) & 0xFFFF
                dt = (us - self.us) & 0xFFFFFFFF
                if not steps or not 0 < dt < 2**31 or mask != self.mask:
                    raise ValueError('Изменились часы или конфигурация Uno. Разделите запись.')
                self.missing += steps - 1
                if self.rows:
                    self.elapsed += dt
            self.seq, self.us, self.mask, self.eeprom = seq, us, mask, bool(flags & 2)
            if not flags & 1:
                self.bad_imu += 1
                continue
            # Signs and side assignment are already corrected by the sketch.
            counts = values[6:]
            if self.counts is not None:
                counts = [old + ((new - old + 2**31) % 2**32 - 2**31)
                          for new, old in zip(counts, self.counts)]
            self.counts = counts
            self.rows += 1
            yield (f'{self.elapsed / 1e6:.6f}',
                   *(f'{v * 1000 / 16384:.6f}' for v in values[:3]),
                   *(f'{v / 131:.6f}' for v in values[3:6]), *counts)


def read_port(port, seconds, raw):
    import serial
    with serial.Serial(port, 115200, timeout=.1) as stream:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = stream.read(256)
            if raw is not None:
                raw.write(data)
            yield data


def convert(chunks, output):
    reader = Decoder()
    writer = csv.writer(output)
    writer.writerow(HEADER)
    for chunk in chunks:
        writer.writerows(reader.feed(chunk))
    if not reader.rows:
        raise ValueError(f'Нет достоверных кадров GRP1. Ошибок CRC {reader.bad_crc}, MPU {reader.bad_imu}.')
    return reader


def main(argv=None):
    parser = argparse.ArgumentParser(description='Чтение GRP1 с Uno или из двоичного файла')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--port', help='Явно выбранный порт скетча grip_sensors')
    source.add_argument('--input', type=Path, help='Запись GRP1')
    parser.add_argument('--seconds', type=float, default=10., help='Длительность чтения порта')
    parser.add_argument('--raw', type=Path, help='Параллельно сохранить поток порта без изменений')
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.input and args.raw:
        parser.error('--raw предназначен для записи с --port')
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('Длительность должна быть положительной')
    try:
        with ExitStack() as stack:
            if args.input:
                stream = stack.enter_context(args.input.open('rb'))
                chunks = iter(lambda: stream.read(8192), b'')
            else:
                raw = stack.enter_context(args.raw.open('xb')) if args.raw else None
                chunks = read_port(args.port, args.seconds, raw)
            output = stack.enter_context(args.csv.open('x', newline='', encoding='utf8'))
            reader = convert(chunks, output)
    except (ValueError, OSError, ImportError) as exc:
        parser.exit(1, f'{exc}\n')
    origin = 'EEPROM' if reader.eeprom else 'по умолчанию'
    print(f'Строк {reader.rows}, маска {reader.mask:05b} ({origin}), '
          f'ошибок CRC {reader.bad_crc}, пропусков номеров {reader.missing}, '
          f'ошибок MPU {reader.bad_imu}, остаток {len(reader.buffer)} байт.', file=sys.stderr)


if __name__ == '__main__':
    main()
