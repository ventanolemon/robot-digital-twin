"""Short instruction-level cross-checks for DEMO18, no hardware access.

Build the local dependency once via npm ci in out/avr18-node using the two
adjacent package*.json files. Start AvrUno as a context manager. Its input
ticks are cumulative left/right encoder edge counts and mv is AIN0..2.
"""
from __future__ import annotations

import json
import math
from operator import index
from pathlib import Path
import shutil
import subprocess


class AvrUno:
    """Adapter for request/response simulations with an external USB clock.

    The clock calls step over the *whole* request interval, including UART
    time. The AVR has already advanced over its previous exchange, so only
    the remaining cycles are run on the next call. Time starts with the
    application UART ready. Reset bypasses the bootloader in the same way.
    """

    def __init__(self):
        self.last = {}
        self._process = None
        self._credit_ms = 0.0
        self._segments = []
        self._missing = {}

    def __enter__(self):
        if self._process is not None:
            raise RuntimeError("AVR already running")
        node = shutil.which("node")
        module = Path(__file__).resolve().parent
        dependency = module.parents[1] / "out" / "avr18-node" / "node_modules" / "avr8js"
        if not node or not (dependency.is_dir() or (module / "node_modules/avr8js").is_dir()):
            raise RuntimeError("Install Node >=20.19 and run npm ci in out/avr18-node")
        self._process = subprocess.Popen(
            [node, str(module / "run.cjs"), "--stdio"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding="utf-8",
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        self.last = {}
        self._credit_ms = 0.0
        self._segments.clear()
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        process = self._process
        if process is not None:
            self._process = None
            try:
                process.stdin.close()
                process.wait(timeout=3)
            except (subprocess.TimeoutExpired, BrokenPipeError):
                process.kill()
                process.wait()
            finally:
                process.stdout.close()

    def _send(self, **data):
        process = self._process
        if process is None:
            raise RuntimeError("Use 'with AvrUno() as uno'")
        process.stdin.write(json.dumps(data | self._missing, allow_nan=False) + "\n")
        process.stdin.flush()
        line = process.stdout.readline()
        if not line:
            raise RuntimeError("AVR simulation exited unexpectedly")
        result = json.loads(line)
        if "error" in result:
            raise RuntimeError("AVR simulation: " + result["error"])
        return result

    def reset(self):
        self._segments.clear()
        self._credit_ms = 0.0
        self.last = self._send(reset=True)

    def step(self, ms: int, mv: tuple[int, int, int], ticks=(0, 0)):
        if self._process is None:
            raise RuntimeError("AVR is closed")
        if not math.isfinite(ms) or not 0 <= ms <= 60000:
            raise ValueError("Expected an interval in [0, 60000] ms")
        mv, ticks = tuple(map(index, mv)), tuple(map(index, ticks))
        if len(mv) != 3 or not all(-6144 <= v <= 6143 for v in mv):
            raise ValueError("Expected three ADS1115 inputs in mV")
        if len(ticks) != 2 or not all(-2**31 <= t < 2**31 for t in ticks):
            raise ValueError("Expected two signed 32-bit encoder counts")
        args = (mv, ticks)
        if self._segments and self._segments[-1][1] == args:
            ms += self._segments.pop()[0]
        self._segments.append((ms, args))

    def _flush(self, **payload):
        parts = self._segments
        self._segments = []
        for i, (ms, (mv, ticks)) in enumerate(parts):
            used = min(self._credit_ms, ms)
            self._credit_ms -= used
            remaining = ms - used
            while remaining > 3000:
                self._send(wait_ms=3000, mv=mv, ticks=ticks)
                remaining -= 3000
            if i == len(parts) - 1:
                return self._send(wait_ms=remaining, mv=mv, ticks=ticks, **payload)
            elif remaining:
                self._send(wait_ms=remaining, mv=mv, ticks=ticks)
        return self._send(**payload)

    def missing(self, *, pca=False, adc=False):
        self._flush()
        self._missing = dict(no_pca=bool(pca), no_ads=bool(adc))

    def outputs(self):
        return tuple(self._flush()["outputs"])

    def exchange(self, request: bytes) -> bytes:
        if not isinstance(request, bytes) or not request.endswith(b"\n"):
            raise ValueError("Expected one LF-terminated request")
        command = request[:-1].removesuffix(b"\r").decode("ascii")
        if not 1 <= len(command) <= 64 or not command.isprintable():
            raise ValueError("Expected one printable command, 1..64 characters")
        self.last = self._flush(command=command)
        self._credit_ms += self.last["last_ms"]
        return self.last["line"].encode("ascii")
