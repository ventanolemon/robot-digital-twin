"""Close CH6 in finite steps. Only a settled, increasing A2 permits another step."""

import argparse
import csv
import signal
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from statistics import median

if __package__:
    from . import measure
else:
    import measure


# Approximate CH6 positions from bench data, in mV and nominal microseconds.
# Only used to approach from the current opening. They do not measure force.
# The last point bounds travel at the smallest pulse tested with the ring.
# It is not a position to reach. Stop at any opening on loss of progress.
POSITION = ((1437, 1931), (1494, 1880), (1866, 1610), (2058, 1430),
            (2349, 1177), (2523, 1020), (2589, 967), (2625, 937), (2664, 907),
            (2685, 877), (2718, 847), (2754, 820), (2775, 800))
STEP_US = 45
LEAD_US = 65
FINE_FROM_MV = 2250
FINE_STEP_US = 30
FINE_LEAD_US = 30
MIN_US = POSITION[-1][1]
CONTACT_FROM_MV = 2745
CONTACT_STEP_US = 20
BURST_MS = 120
FIRST_MS = 265
PROGRESS_MV = 9
MAX_STEPS = 40


def estimated_us(mv):
    for (a, u), (b, v) in zip(POSITION, POSITION[1:]):
        if mv <= b:
            return round(u + (mv - a) * (v - u) / (b - a))
    return MIN_US


def next_closure(before, previous_us):
    """Shared CH6 step for the direct and paired transports."""
    if before >= POSITION[-1][0] or previous_us == MIN_US:
        return None, "TRAVEL_LIMIT"
    fine = before >= FINE_FROM_MV
    lead, stride = (FINE_LEAD_US, FINE_STEP_US) if fine else (LEAD_US, STEP_US)
    if before >= CONTACT_FROM_MV:
        lead = stride = CONTACT_STEP_US
    us = max(MIN_US, estimated_us(before) - lead)
    if before < CONTACT_FROM_MV:
        us = max(820, us)
    if previous_us is not None:
        us = max(us, previous_us - stride)
        if us >= previous_us - 4:
            return None, "LAG"
    return us, None


def closure_result(step, us, before, after):
    delta = after - before
    if delta < PROGRESS_MV:
        return ("REVERSED" if delta <= -PROGRESS_MV else
                "NO_START" if step == 1 else "NO_PROGRESS")
    if delta > 150:
        return "JUMP"
    if us == MIN_US or after >= POSITION[-1][0]:
        return "TRAVEL_LIMIT"
    return None


def settled(window):
    """Five fresh scans, not spanning a dropout. Reject moving windows."""
    if len(window) < 5:
        return None
    times, values = zip(*window)
    if any(not 30 <= (b - a) % (1 << 32) <= 85 for a, b in zip(times, times[1:])):
        return None
    if max(values) - min(values) > 6:
        return None
    return median(values)


class GripSession(measure.Session):
    def __init__(self, port, raw, samples):
        self.window = deque(maxlen=5)
        self.steps = []
        super().__init__(port, raw, samples)

    def log(self, direction, text):
        timestamp = super().log(direction, text)
        if direction == "RX":
            if text == "ADC unavailable":
                self.window.clear()
            elif self.phase in ("baseline", "settle"):
                scan = measure.SCAN.fullmatch(text)
                if scan:
                    at, *_, raw, mv = map(int, scan.groups())
                    if not 1400 <= mv <= 3050 or abs(raw * 3 - mv * 16) > 8:
                        raise RuntimeError(f"Invalid A2 sample {raw}/{mv}")
                    self.window.append((at, mv))
        return timestamp

    def position(self, phase):
        # Discard the transition even if the first scan after OFF looks plausible.
        self.phase = "wait"
        self.collect(0.16)
        self.window.clear()
        self.phase = phase
        deadline = time.monotonic() + 1.6
        while time.monotonic() < deadline:
            self.collect(0.055)
            mv = settled(self.window)
            if mv is not None:
                self.log("A2", f"{phase} {mv} mV")
                return mv
        raise RuntimeError("A2 missing or unstable while PWM off")

    def burst(self, step, us, *, start_ms=FIRST_MS):
        ticks = (us * 25 + 61) // 122
        duration = start_ms if step == 1 else BURST_MS
        self.phase = "changing"
        self.send(f"CH6 {us} {duration}")
        (start,) = self.collect(0.4, rf"OK CH6 {us} us ticks={ticks} ms=(\d+)")
        self.setting = (step, 6, us, ticks, start)
        self.phase = "hold"
        self.status(6, ticks)
        (end,) = self.collect(duration / 1000 + 0.4, r"END CH6 ms=(\d+)")
        self.setting = measure.NO_PULSE
        self.phase = "stopping"
        self.status(6)
        self.verify_off_mask()
        return (int(end) - int(start)) % (1 << 32)

    def close_until_stop(self, max_steps=MAX_STEPS):
        if not 1 <= max_steps <= MAX_STEPS:
            raise ValueError("Invalid step count")
        try:
            self.collect(2.5)
            self.off()
            self.send("ADC ON")
            self.collect(0.4, "OK ADC ON")
            before = self.position("baseline")
            previous_us = None
            reason = "STEP_LIMIT"
            for step in range(1, max_steps + 1):
                us, stop = next_closure(before, previous_us)
                if stop:
                    reason = stop
                    break
                actual_ms = self.burst(step, us)
                after = self.position("settle")
                delta = after - before
                self.steps.append((step, us, actual_ms, before, after, delta))
                msg = f"{step}: CH6 {us} us {actual_ms} ms A2 {before} -> {after} ({delta:+d} mV)"
                self.log("STEP", msg)
                print(msg, flush=True)
                stop = closure_result(step, us, before, after)
                if stop:
                    reason = stop
                    break
                before, previous_us = after, us
            self.log("STOP", reason)
            return reason
        except (OSError, RuntimeError, KeyboardInterrupt) as exc:
            self.log("ABORT", str(exc) or "Interrupted")
            raise
        finally:
            try:
                self.off()
            except Exception as exc:
                raise RuntimeError(f"OFF NOT CONFIRMED. Cut servo power. {exc}") from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--steps", type=int, default=MAX_STEPS)
    args = parser.parse_args()
    if not 1 <= args.steps <= MAX_STEPS:
        parser.error(f"--steps must be 1..{MAX_STEPS}")
    import serial

    signal.signal(signal.SIGTERM, measure.interrupt)
    signal.signal(signal.SIGHUP, measure.interrupt)
    folder = args.out or Path(datetime.now().strftime("grip_%Y%m%d_%H%M%S_%f"))
    folder.mkdir(parents=True, exist_ok=False)
    with (folder / "raw.log").open("x", buffering=1) as raw, \
            (folder / "samples.csv").open("x", newline="", buffering=1) as samples, \
            serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.2, exclusive=True) as port:
        session = GripSession(port, raw, samples)
        try:
            reason = session.close_until_stop(args.steps)
            print(f"{reason} | OFF confirmed | {folder}", flush=True)
            session.phase = "tail"
            session.collect(0.85)
        finally:
            with (folder / "steps.csv").open("x", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("step", "us", "actual_ms", "before_mV", "after_mV", "delta_mV"))
                writer.writerows(session.steps)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, KeyboardInterrupt) as exc:
        print(f"Grip interrupted: {exc}", file=sys.stderr)
        sys.exit(1)
