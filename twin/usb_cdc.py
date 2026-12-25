"""Virtual Uno USB CDC bridge, driven entirely by the caller's clock (seconds).

The DEMO18 host writes one complete command at a time. The controller backend
receives that command after the last UART stop bit and may advance the same
clock while computing its answer. Only USB/UART transport is modelled here.

The Uno USB serial firmware declares 64-byte CDC endpoints (Descriptors.h)
and flushes RX on Timer0 overflow or a nearly full buffer (Arduino-usbserial.c).
The default flush period assumes 16 MHz / 256 and 256 timer counts. USB frame
quantisation, one packet per frame per direction, and buffer sizes are model
assumptions. The packet clock and the flush period can be changed separately.
"""
from collections import deque
from dataclasses import dataclass
from math import ceil, floor, isfinite


_EPS = 1e-10  # rounding tolerance, seconds


@dataclass(frozen=True)
class UsbFault:
    """Optional disturbances for one request, applied in the return direction.

    delay_s precedes the first reply byte. pause_after is a byte count.
    host_delay_s delays the Pi's call to read, *without* delaying the device.
    """

    delay_s: float = 0.
    drop: bool = False
    truncate: int | None = None
    pause_after: int | None = None
    pause_s: float = 0.
    host_delay_s: float = 0.

    def __post_init__(self):
        for t in (self.delay_s, self.pause_s, self.host_delay_s):
            if not isfinite(t) or t < 0:
                raise ValueError("negative or non-finite USB delay")
        for n in (self.truncate, self.pause_after):
            if n is not None and (type(n) is not int or n < 0):
                raise ValueError("invalid byte count")


@dataclass
class UsbStats:
    writes: int = 0
    reads: int = 0
    tx_bytes: int = 0
    rx_bytes: int = 0
    tx_packets: int = 0
    rx_packets: int = 0
    timeouts: int = 0
    partial: int = 0
    resets: int = 0
    disconnects: int = 0
    dropped: int = 0  # bytes lost to injected loss or buffer overflow
    overruns: int = 0
    stale_bytes: int = 0


@dataclass
class UsbTransfer:
    """First/last are USB arrival times of bytes actually returned by readline."""

    request: bytes
    sent_s: float
    delivered_s: float | None = None
    first_s: float | None = None
    last_s: float | None = None
    read_s: float | None = None
    response: bytes = b""
    timed_out: bool = False
    stale_bytes: int = 0


_CLEAN = UsbFault()


class UsbCdc:
    """In-memory pySerial subset. No OS ports, threads, or wall-clock sleeps.

    write() queues a request. readline() pumps the clock until LF or a gap
    longer than timeout. A late reply remains available for subsequent reads.
    Each packet is processed as a unit, with a single timestamp for all bytes.
    """

    def __init__(self, clock, advance, exchange, *, fault=None, timeout=.095,
                 baudrate=115200, packet_size=64, frame_s=.001, flush_s=.004096,
                 buffer_size=4096):
        if any(type(x) is not int or x < 1 for x in (baudrate, packet_size, buffer_size)):
            raise ValueError("invalid USB/UART rate or capacity")
        if (not isfinite(frame_s) or frame_s <= 0 or
                any(not isfinite(x) or x < 0 for x in (timeout, flush_s))):
            raise ValueError("invalid USB interval")
        self._clock, self._advance, self._exchange = clock, advance, exchange
        self._fault = fault
        self.timeout, self.baudrate = timeout, baudrate
        self.packet_size, self.frame_s, self.flush_s = packet_size, frame_s, flush_s
        self._capacity = buffer_size
        self._byte_s = 10 / baudrate  # start + 8 data + stop
        self.is_open = True
        self.stats = UsbStats()
        self.last = UsbTransfer(b"", clock())
        self._epoch = 0
        self._clear()

    def _clear(self):
        self._epoch += 1
        self._tx, self._wire, self._rx = deque(), deque(), deque()
        self._activity = deque()
        self._out_frame = self._in_frame = self._tx_until = self._rx_until = 0.
        self._host_ready = 0.
        self._queued = self._waiting = 0

    def reset(self):
        """Cancel in-flight data on a modelled reset, keeping CDC enumerated."""
        self.stats.resets += 1
        self._clear()

    def disconnect(self):
        if self.is_open:
            self.is_open = False
            self.stats.disconnects += 1
            self._clear()

    def connect(self):
        self.is_open = True

    def close(self):
        self.is_open = False
        self._clear()

    def _check_open(self):
        if not self.is_open:
            raise OSError("virtual USB CDC disconnected")

    def _active(self, start, end):
        now = self._clock()
        while self._activity and self._activity[0][1] <= now + _EPS:
            self._activity.popleft()
        self._activity.append((start, end))

    def activity(self):
        """UART busy state and next boundary for external energy integration."""
        now = self._clock()
        while self._activity and self._activity[0][1] <= now + _EPS:
            self._activity.popleft()
        active, edge = False, float('inf')
        for start, end in self._activity:
            if end > now + _EPS:
                on = start <= now + _EPS
                active |= on
                edge = min(edge, end if on else start)
        return active, edge

    def write(self, data):
        self._check_open()
        request = bytes(data)
        if not request:
            return 0
        if self._queued + len(request) > self._capacity:
            self.stats.overruns += 1
            raise BufferError("USB transmit queue full")
        now = self._clock()
        self.last = UsbTransfer(request, now)
        f = (self._fault(now, request) if self._fault else None) or _CLEAN
        self._host_ready = now + f.host_delay_s
        # OUT packets can overlap the previous packet's UART transmission.
        frame = (floor((now + _EPS) / self.frame_s) + 1) * self.frame_s
        for offset in range(0, len(request), self.packet_size):
            self._out_frame = max(frame, self._out_frame + self.frame_s)
            n = min(self.packet_size, len(request) - offset)
            self._tx_until = max(self._out_frame, self._tx_until) + n * self._byte_s
            self._active(self._tx_until - n * self._byte_s, self._tx_until)
            self.stats.tx_packets += 1
        self._queued += len(request)
        self._tx.append((self._tx_until, self.last, f))
        self.stats.writes += 1
        self.stats.tx_bytes += len(request)
        return len(request)

    def _reply(self, trace, f, data, start):
        size = len(data)
        data = b"" if f.drop else data[:f.truncate]
        self.stats.dropped += size - len(data)
        cursor = max(self._rx_until, start + f.delay_s)
        gap = min(len(data), f.pause_after if f.pause_after is not None else len(data))
        if gap:
            self._active(cursor, cursor + gap * self._byte_s)
        if gap < len(data):
            self._active(cursor + gap * self._byte_s + f.pause_s,
                         cursor + len(data) * self._byte_s + f.pause_s)
        # Group UART characters up to each timer flush before queueing USB IN.
        # A long gap between bytes can split a single line into two reads.
        pos = 0
        while pos < len(data):
            if pos == f.pause_after:
                cursor += f.pause_s
            first = cursor + self._byte_s
            flush = (ceil((first - _EPS) / self.flush_s) * self.flush_s
                     if self.flush_s else first)
            frame = ceil((flush - _EPS) / self.frame_s) * self.frame_s
            cutoff = flush if self.flush_s else frame
            span = cutoff - cursor + _EPS
            count = max(1, floor(span / self._byte_s))
            end = min(len(data), pos + self.packet_size, pos + count)
            # A short pause may still fit inside a single bridge flush.
            if f.pause_after is not None and pos < f.pause_after < end:
                fit = pos + floor((span - f.pause_s) / self._byte_s)
                end = min(end, max(f.pause_after, fit))
                if end > f.pause_after:
                    cursor += f.pause_s
            self._in_frame = max(frame, self._in_frame + self.frame_s)
            self._wire.append((self._in_frame, data[pos:end], trace))
            cursor += (end - pos) * self._byte_s
            pos = end
        if data:
            self._rx_until = cursor

    def _pump(self):
        self._check_open()
        while self._tx and self._tx[0][0] <= self._clock() + _EPS:
            due, trace, disturbance = self._tx.popleft()
            self._queued -= len(trace.request)
            epoch = self._epoch
            trace.delivered_s = due
            start = self._clock()
            data = self._exchange(trace.request)
            self._check_open()
            if epoch == self._epoch:
                self._reply(trace, disturbance, data, due + (self._clock() - start))
        while self._wire and self._wire[0][0] <= self._clock() + _EPS:
            at, packet, trace = self._wire.popleft()
            self.stats.rx_packets += 1
            free = self._capacity - self._waiting
            if len(packet) > free:
                self.stats.overruns += 1
                self.stats.dropped += len(packet) - free
                packet = packet[:free]
            if packet:
                self._rx.append((at, packet, trace))
                self._waiting += len(packet)

    def _step(self, target):
        dt = target - self._clock()
        if dt > _EPS:
            self._advance(dt)
            if self._clock() < target - _EPS:
                raise RuntimeError("virtual clock did not advance to USB event")
        self._pump()

    @property
    def in_waiting(self):
        self._pump()
        return self._waiting

    def reset_input_buffer(self):
        self._pump()
        self._rx.clear()
        self._waiting = 0

    def readline(self):
        self._check_open()
        trace = self.last
        trace.first_s = trace.last_s = trace.read_s = None
        trace.timed_out = False
        trace.stale_bytes = 0
        self.stats.reads += 1
        out = bytearray()
        # Host scheduling delay precedes the first read. The UART and Uno
        # keep running while the Pi is busy. Device service time, by contrast,
        # consumes the available timeout even if exchange() advances the clock.
        ready = max(self._host_ready, self._clock())
        deadline = ready + self.timeout
        self._pump()
        while self._clock() < ready - _EPS:
            self._step(min(ready, self._tx[0][0]) if self._tx else ready)
        while True:
            if self._rx and self._rx[0][0] <= deadline + _EPS:
                at, packet, owner = self._rx.popleft()
                if trace.first_s is None:
                    trace.first_s = at
                trace.last_s = at
                length = packet.find(b"\n") + 1
                n = length or len(packet)
                out.extend(packet[:n])
                self._waiting -= n
                if owner is not trace:
                    trace.stale_bytes += n
                    self.stats.stale_bytes += n
                if n < len(packet):
                    self._rx.appendleft((at, packet[n:], owner))
                if length:
                    break
                deadline = max(self._clock(), at) + self.timeout
            elif self._clock() >= deadline - _EPS:
                trace.timed_out = True
                self.stats.timeouts += 1
                self.stats.partial += bool(out)
                break
            else:
                next_at = deadline
                if self._tx:
                    next_at = min(next_at, self._tx[0][0])
                if self._wire:
                    next_at = min(next_at, self._wire[0][0])
                self._step(next_at)
        trace.read_s = self._clock()
        trace.response = bytes(out)
        self.stats.rx_bytes += len(out)
        return trace.response
