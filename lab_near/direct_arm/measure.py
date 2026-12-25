"""One direct PWM session on the Pi. Without --channel and --pulses, only sample."""

import argparse
import csv
import re
import signal
import sys
import time
from pathlib import Path


SCAN = re.compile(r"T (\d+) A0=(-?\d+)/(-?\d+) A1=(-?\d+)/(-?\d+) A2=(-?\d+)/(-?\d+)")
STATUS = re.compile(r"PCA mode1=(\d+) pre=(\d+) CH(\d+)=(OFF|\d+ ticks)")
NO_PULSE = ("", "", "", "", "")
HEADER = ("pi_ms", "phase", "step", "channel", "pulse_us", "ticks", "cmd_uno_ms",
          "uno_ms", "A0_raw", "A0_mV", "A1_raw", "A1_mV", "A2_raw", "A2_mV")


class Session:
    def __init__(self, port, raw, samples):
        self.port, self.raw = port, raw
        self.writer = csv.writer(samples)
        self.writer.writerow(HEADER)
        self.start = time.monotonic()
        self.log("CLOCK", f"pi_monotonic_ns={round(self.start * 1e9)}")
        self.pending = b""
        self.phase = "boot"
        self.setting = NO_PULSE
        self.count = 0
        self.use_mask9 = False

    def log(self, direction, text):
        ms = round(1000 * (time.monotonic() - self.start), 3)
        self.raw.write(f"{ms:.3f}\t{direction}\t{text}\n")
        return ms

    def send(self, cmd):
        data = (cmd + "\n").encode("ascii")
        if self.port.write(data) != len(data):
            raise RuntimeError(f"Short serial write for {cmd}")
        self.log("TX", cmd)

    def collect(self, seconds, expect=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pending += self.port.readline()
            if not self.pending.endswith(b"\n"):
                if len(self.pending) > 512:
                    self.log("RX", repr(self.pending))
                    self.pending = b""
                continue
            line = self.pending.rstrip(b"\r\n").decode("ascii", errors="backslashreplace")
            self.pending = b""
            ms = self.log("RX", line)
            if self.phase == "boot":
                # A reset can put READY right after a partial line from the old sketch.
                if line.endswith(("READY CH4 OFF", "READY ALL OFF")):
                    return
                continue
            scan = SCAN.fullmatch(line)
            if scan:
                self.writer.writerow((ms, self.phase, *self.setting, *scan.groups()))
                self.count += 1
            elif expect and (match := re.fullmatch(expect, line)):
                return match.groups()
            elif line.startswith(("ERR ", "READY ", "END ")):
                raise RuntimeError(line)
        if expect:
            raise RuntimeError(f"No reply matching {expect}")

    def status(self, channel=None, ticks=None):
        self.send("?")
        mode, pre, ch, value = self.collect(0.4, STATUS)
        if ticks is None:
            if value != "OFF" or (channel is not None and int(ch) != channel):
                raise RuntimeError(f"Expected OFF, got CH{ch}={value}")
        elif (int(ch) != channel or value != f"{ticks} ticks"
              or int(mode) & 0x70 != 0x20 or int(pre) != 121):
            raise RuntimeError(f"Unexpected PCA state: mode={mode} pre={pre} CH{ch}={value}")

    def verify_off_mask(self):
        if self.use_mask9:
            self.send("MASK9")
            self.collect(0.4, "OFFMASK9 31")
        else:
            self.send("MASK")
            self.collect(0.4, "OFFMASK 15")

    def off(self):
        self.phase = "stopping"
        self.send("OFF")
        (which,) = self.collect(0.4, r"OK (ALL|CH4) OFF")
        self.setting = NO_PULSE
        self.status()
        if which == "ALL" or self.use_mask9:
            self.verify_off_mask()

    def run(self, args):
        self.use_mask9 = args.channel == 9
        try:
            self.collect(2.5)  # READY after auto-reset, or an already-running Uno
            self.off()
            self.send("ADC ON")
            self.phase = "baseline"
            self.collect(args.baseline_ms / 1000)
            for step, us in enumerate(args.pulses, 1):
                channel = args.channel
                ticks = (us * 25 + 61) // 122
                self.phase = "changing"
                duration = f" {args.hold_ms}" if args.timed else ""
                self.send(f"CH{channel} {us}{duration}")
                (cmd_ms,) = self.collect(0.4, rf"OK CH{channel} {us} us ticks={ticks} ms=(\d+)")
                self.setting = (step, channel, us, ticks, cmd_ms)
                short = args.timed and args.hold_ms < 70
                if not short:
                    self.status(channel, ticks)
                    if self.use_mask9:
                        self.send("MASK9")
                        self.collect(0.07, "OFFMASK9 15")
                self.phase = "hold"
                if args.timed:
                    self.collect(args.hold_ms / 1000 + 0.4, rf"END CH{channel} ms=\d+")
                    self.setting = NO_PULSE
                    self.phase = "gap"
                    if short:
                        self.status(channel)
                    if self.use_mask9:
                        self.verify_off_mask()
                    if step < len(args.pulses):
                        self.collect(0.1)
                else:
                    self.collect(args.hold_ms / 1000)
        finally:
            # Always send OFF, including on an interrupted hold or lost reply.
            try:
                self.off()
            except Exception as exc:
                raise RuntimeError(f"OFF NOT CONFIRMED. Cut servo power. {exc}") from exc
        self.phase = "tail"
        self.collect(args.tail_ms / 1000)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--channel", type=int, choices=(4, 6, 8, 9, 11))
    p.add_argument("--pulses", help="comma-separated microseconds in command order")
    p.add_argument("--hold-ms", type=int, default=400)
    p.add_argument("--timed", action="store_true",
                   help="Uno ends each pulse train after --hold-ms (30..5000); pause 100 ms between steps")
    p.add_argument("--baseline-ms", type=int, default=1000)
    p.add_argument("--tail-ms", type=int, default=450)
    args = p.parse_args()
    if (args.channel is None) != (args.pulses is None):
        p.error("Specify both --channel and --pulses or omit both for passive sampling")
    try:
        args.pulses = [] if args.pulses is None else [int(s) for s in args.pulses.split(",")]
    except ValueError:
        p.error("Expected integer pulses in microseconds")
    if args.channel == 9:
        if not args.timed or not 30 <= args.hold_ms <= 300:
            p.error("CH9 requires --timed and --hold-ms 30..300")
        if any(not 760 <= us <= 1980 for us in args.pulses):
            p.error("CH9 requires 760..1980 us in the mounted elbow profile")
    minimum = 449 if args.channel == 4 and args.timed and args.hold_ms <= 300 else 500
    if any(not minimum <= us <= 2500 for us in args.pulses):
        p.error(f"Expected {minimum}..2500 us. Below 500 requires CH4 --timed --hold-ms 30..300")
    if args.hold_ms <= 0 or min(args.baseline_ms, args.tail_ms) < 0:
        p.error("Hold time must be positive and sampling times nonnegative")
    if args.timed and not 30 <= args.hold_ms <= 5000:
        p.error("--timed requires --hold-ms between 30 and 5000")
    return args


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    args = parse_args()
    import serial

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    args.out.mkdir(parents=True, exist_ok=False)
    with (args.out / "raw.log").open("x", buffering=1) as raw, \
            (args.out / "samples.csv").open("x", newline="", buffering=1) as samples, \
            serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.2, exclusive=True) as port:
        session = Session(port, raw, samples)
        session.run(args)
        print(f"OFF confirmed, {session.count} scans in {args.out}")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, KeyboardInterrupt) as exc:
        print(f"Session interrupted: {exc}", file=sys.stderr)
        sys.exit(1)
