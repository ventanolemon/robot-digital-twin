"""Run the unmodified DEMO18 controller in its C++17 software bench.

Only pipes to a local executable are used. One process per MCU isolates the
sketch's globals, including function-local statics, on every power cycle.
The caller supplies milliseconds and complete lines; wire time, boot delay
and serial faults belong to the transport and power models.
"""

import hashlib
import os
import platform
import queue
import shutil
import subprocess
import tempfile
import threading
from operator import index
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "demo18" / "firmware"
BENCH = FIRMWARE / "tests"
WINDOWS = os.name == "nt"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


def build_bench() -> Path:
    """Compile the existing bench once per toolchain and firmware revision."""
    choices = [os.environ["CXX"]] if "CXX" in os.environ else [
        "g++", "clang++", "c++", "C:/msys64/ucrt64/bin/g++.exe"]
    compiler = next((path for c in choices if (path := shutil.which(c))), None)
    if not compiler:
        raise FileNotFoundError("Set CXX to a C++17 compiler (g++ or clang++)")
    compiler = Path(compiler).absolute()
    flags = ["-O2", "-std=c++17", "-I", str(BENCH)]
    if WINDOWS:
        flags.append("-static")
    source = BENCH / "bench.cpp"
    key = hashlib.sha256(str((platform.machine(), compiler, compiler.stat().st_mtime_ns,
                              flags)).encode())
    for path in [source, FIRMWARE / "controller.cpp", FIRMWARE / "firmware.ino",
                 *sorted(BENCH.rglob("*.h"))]:
        key.update(path.name.encode())
        key.update(path.read_bytes())
    cache = ROOT / "out" / "uno_native" / key.hexdigest()[:24]
    exe = cache / ("bench.exe" if WINDOWS else "bench")
    if exe.is_file():
        return exe
    cache.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ["PATH"])
    with tempfile.TemporaryDirectory(dir=cache) as tmp:
        output = Path(tmp) / exe.name
        result = subprocess.run([compiler, *flags, source, "-o", output], env=env,
                                capture_output=True, timeout=90, creationflags=NO_WINDOW)
        if result.returncode:
            raise RuntimeError("Building DEMO18 bench: " + result.stderr.decode(errors="replace"))
        try:
            output.replace(exe)
        except PermissionError:  # a concurrent builder already started this EXE on Windows
            if not exe.is_file():
                raise
    return exe


def _read_lines(stream, replies):
    try:
        for line in stream:
            replies.put(line.replace(b"\r\n", b"\n"))
    finally:
        replies.put(b"")


class NativeUno:
    """Single-owner synchronous Uno. Use as a context manager.

    The bench clocks the sketch at 1 ms and emulates ADC, PCA and encoders.
    Hardware watchdog, instruction timing and analogue effects are external.
    Timeout is a wall-clock guard on the child process, not a serial timeout.
    """

    def __init__(self):
        self.executable = build_bench()
        self._child = None
        self._missing = (False, False)
        self.reset()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def reset(self):
        """Discard pending steps and reboot only this virtual MCU."""
        self.close()
        self._ticks = (0, 0)
        self._pending = None
        self._replies = queue.SimpleQueue()
        self._child = subprocess.Popen([str(self.executable)], stdin=subprocess.PIPE,
                                       stdout=subprocess.PIPE, creationflags=NO_WINDOW)
        self._reader = threading.Thread(target=_read_lines, daemon=True,
                                        args=(self._child.stdout, self._replies))
        self._reader.start()
        if any(self._missing):
            self.missing(pca=self._missing[0], adc=self._missing[1])

    def close(self):
        proc = self._child
        if proc is None:
            return
        self._child = None
        try:
            proc.stdin.close()
        except OSError:  # Windows can report EINVAL when the child has already exited
            pass
        try:
            proc.wait(timeout=1)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=2)
        self._reader.join(timeout=1)
        proc.stdout.close()

    def _flush(self, request=b""):
        if self._child is None:
            raise RuntimeError("NativeUno is closed")
        payload = request
        if self._pending:
            ms, mv, ticks = self._pending
            payload = b"@STEP %d %d %d %d %d %d\n" % (ms, *mv, *ticks) + payload
        try:
            self._child.stdin.write(payload)
            self._child.stdin.flush()
            if self._pending:
                if self._replies.get(timeout=3) != b"OK\n":
                    raise RuntimeError("DEMO18 bench rejected step")
                self._ticks = ticks
                self._pending = None
            if request:
                line = self._replies.get(timeout=3)
                if not line.endswith(b"\n"):
                    raise RuntimeError("DEMO18 bench exited without a reply")
                return line
        except queue.Empty as exc:
            self.close()
            raise TimeoutError("DEMO18 bench stalled") from exc
        except (OSError, RuntimeError):
            self.close()
            raise

    def step(self, ms: int, mv: tuple[int, int, int], ticks=(0, 0)) -> None:
        """Advance time with CH4/8/6 mV and absolute left/right encoder ticks.

        Coalesce adjacent periods only when inputs and encoder counts are
        constant. Every simulated millisecond still executes loop() in C++.
        """
        if self._child is None:
            raise RuntimeError("NativeUno is closed")
        ms, mv, ticks = index(ms), tuple(map(index, mv)), tuple(map(index, ticks))
        if not 0 <= ms <= 60000 or len(mv) != 3 or not all(-6144 <= v <= 6143 for v in mv):
            raise ValueError("Expected 0..60000 ms and three ADS1115 readings in mV")
        if len(ticks) != 2 or not all(-(2**31) <= v < 2**31 for v in ticks):
            raise ValueError("Expected two signed 32-bit encoder counts")
        if self._pending:
            last_ms, last_mv, last_ticks = self._pending
            if (ms and last_ms and ms + last_ms <= 60000 and mv == last_mv
                    and ticks == last_ticks == self._ticks):
                self._pending = ms + last_ms, mv, ticks
                return
            self._flush()
        if any(abs(v - prev) * ms >= 2**31 for v, prev in zip(ticks, self._ticks)):
            raise ValueError("Encoder interpolation would overflow int32")
        self._pending = ms, mv, ticks

    def exchange(self, request: bytes) -> bytes:
        """One complete firmware command and one LF-normalised response."""
        if (not isinstance(request, bytes) or not request.endswith(b"\n")
                or request.count(b"\n") != 1 or request.startswith(b"@")
                or request in (b"\n", b"\r\n") or b"\x1a" in request or len(request) > 512):
            raise ValueError("Expected a single LF-terminated firmware command")
        return self._flush(request)

    def outputs(self) -> tuple[int, ...]:
        """Read PWM left/right and CH4, CH8, CH6, CH11 PCA ticks."""
        fields = self._flush(b"@OUTPUT\n").split()
        if len(fields) != 7 or fields[0] != b"OUT":
            raise RuntimeError("Invalid DEMO18 output sample")
        return tuple(map(int, fields[1:]))

    def missing(self, *, pca=False, adc=False):
        """Model failed I2C transactions in the existing Wire stub."""
        if self._flush(b"@MISSING %d %d\n" % (bool(pca), bool(adc))) != b"OK\n":
            raise RuntimeError("DEMO18 bench rejected peripheral settings")
        self._missing = bool(pca), bool(adc)
