"""DOGlove LRA protocol, adapted from glove-servo-bridge commit 44630f2.

LRA commands have no acknowledgement. A valid MCU sensor packet verifies the
serial protocol, not the physical connection or health of an individual LRA.
Importing this module never opens a port or sends a command.
"""

from __future__ import annotations

import math
import os
import select
import signal
import struct
import time
from contextlib import contextmanager
from dataclasses import dataclass
from threading import Condition, Thread

CHANNELS = tuple(range(5))
FINGERS = ("thumb", "index", "middle", "ring", "little")
BAUD = 921600
WAVE = 56
PULSE_MS = 150
REPLAY_MS = 60_000
FRAME_GAP_SECONDS = 0.020
WRITE_TIMEOUT_SECONDS = 0.080
MCU_HEADER = b"\xaa\x55\x00\x00"
MCU_PACKET_SIZE = 76


@dataclass(frozen=True)
class MCUTelemetry:
    reference_microvolts: int
    sensors: tuple[int, ...]
    timestamp: int


@contextmanager
def open_lra_port(port):
    """Exclusively open a Linux serial port at 921600 baud, 8N1, without writes."""
    import fcntl
    import termios
    import tty

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        settings = termios.tcgetattr(fd)
        settings[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
        settings[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        settings[2] |= termios.CLOCAL | termios.CREAD
        settings[4] = termios.B921600
        settings[5] = termios.B921600
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        yield fd
    finally:
        os.close(fd)


def encode_frame(channel, wave, interval_ms):
    """Encode the branch's seven-byte command, including the byte-sum checksum."""
    for name, value, maximum in (
        ("channel", channel, 4),
        ("wave", wave, 255),
        ("interval_ms", interval_ms, 65535),
    ):
        if type(value) is not int or not 0 <= value <= maximum:
            raise ValueError(f"{name} must be an integer in 0..{maximum}.")
    payload = bytes((channel, wave)) + interval_ms.to_bytes(2, "big")
    return b"\x55\xaa" + payload + bytes((sum(payload) & 0xFF,))


def send_frame(fd, channel, wave, interval_ms):
    remaining = encode_frame(channel, wave, interval_ms)
    deadline = time.monotonic() + WRITE_TIMEOUT_SECONDS
    while remaining:
        timeout = deadline - time.monotonic()
        if timeout <= 0 or not select.select([], [fd], [], timeout)[1]:
            raise TimeoutError("LRA serial write timed out.")
        try:
            written = os.write(fd, remaining)
        except BlockingIOError:
            continue
        if written == 0:
            raise OSError("LRA serial write returned zero bytes.")
        remaining = remaining[written:]


def stop_all(fd):
    """Attempt every channel even if a stop write fails."""
    failures = []
    for channel in CHANNELS:
        try:
            send_frame(fd, channel, 0, 0)
        except OSError as exc:
            failures.append(f"channel {channel}: {exc}")
        time.sleep(FRAME_GAP_SECONDS)
    if failures:
        raise OSError("LRA stop commands failed: " + "; ".join(failures))


def pulse_channels(fd, channels=(0,)):
    """Send 150 ms test pulses with per-channel and final all-channel stops."""
    channels = tuple(channels)
    if not channels or len(set(channels)) != len(channels):
        raise ValueError("Select distinct LRA channels in 0..4.")
    for channel in channels:
        encode_frame(channel, WAVE, REPLAY_MS)
    try:
        stop_all(fd)
        for channel in channels:
            print(f"LRA channel {channel} ({FINGERS[channel]}): {PULSE_MS} ms pulse", flush=True)
            try:
                send_frame(fd, channel, WAVE, REPLAY_MS)
                time.sleep(PULSE_MS / 1000)
            finally:
                send_frame(fd, channel, 0, 0)
                time.sleep(FRAME_GAP_SECONDS)
            time.sleep(1 - PULSE_MS / 1000 - FRAME_GAP_SECONDS)
    finally:
        stop_all(fd)


def pop_mcu_packet(buffer):
    """Extract a checksum-valid 76-byte sensor packet, retaining partial data.

    Packet layout matches reference/DOGlove/src/doglove/utils/glove_mcu.py:
    AA 55 00 00, uint32 reference, 16 int32 sensors, uint32 checksum/timestamp.
    """
    while True:
        start = buffer.find(MCU_HEADER)
        if start < 0:
            del buffer[:-3]
            return None
        del buffer[:start]
        if len(buffer) < MCU_PACKET_SIZE:
            return None
        values = struct.unpack("<I16iI", buffer[4:MCU_PACKET_SIZE])
        checksum = (values[-1] >> 16) & 0xFFFF
        if checksum == sum(values[:-1]) & 0xFFFF:
            del buffer[:MCU_PACKET_SIZE]
            return MCUTelemetry(values[0], tuple(values[1:-1]), values[-1] & 0xFFFF)
        del buffer[0]


def probe_mcu(fd, timeout=1.0):
    """Passively read the MCU stream; never send a probe, pulse or stop frame."""
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("MCU probe timeout must be finite and positive.")
    deadline = time.monotonic() + timeout
    buffer = bytearray()
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([fd], [], [], remaining)[0]:
            return None
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            continue
        if not chunk:
            raise OSError("LRA controller serial stream closed.")
        buffer.extend(chunk)
        packet = pop_mcu_packet(buffer)
        if packet is not None:
            return packet


class LraPulseSession:
    """Schedule bounded pulses independently of the viewer and motor reads.

    fd=None records commands for offline simulation. Applications own the port;
    enter this session inside open_lra_port so all stop writes precede closure.
    """

    def __init__(self, fd, channels=CHANNELS):
        self.fd = fd
        self.channels = tuple(channels)
        if not self.channels or len(set(self.channels)) != len(self.channels):
            raise ValueError("Select distinct LRA channels in 0..4.")
        for channel in self.channels:
            encode_frame(channel, WAVE, REPLAY_MS)
        self.frames = []
        self.condition = Condition()
        self.pending = set()
        self.active = set()
        self.closing = False
        self.stop_requested = False
        self.failure = None
        self.thread = Thread(target=self._run, name="TeleGlove LRA pulses")

    def _write(self, channel, wave, interval):
        if self.fd is None:
            self.frames.append((channel, wave, interval))
        else:
            send_frame(self.fd, channel, wave, interval)

    def _stop_all(self):
        failures = []
        for channel in CHANNELS:
            try:
                self._write(channel, 0, 0)
            except OSError as exc:
                failures.append(str(exc))
            time.sleep(FRAME_GAP_SECONDS)
        if failures:
            raise OSError("LRA stop commands failed: " + "; ".join(failures))

    def __enter__(self):
        self._stop_all()
        self.thread.start()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        with self.condition:
            self.closing = True
            self.pending.clear()
            self.condition.notify()
        self.thread.join()
        if exc_type is None:
            self.check()

    def check(self):
        if self.failure is not None:
            raise OSError(f"LRA serial output failed: {self.failure}") from self.failure

    def trigger(self, channel):
        self.check()
        if channel not in self.channels:
            raise ValueError(f"LRA channel {channel} is not selected.")
        with self.condition:
            if self.closing:
                raise RuntimeError("LRA pulse session is closed.")
            if channel not in self.active:
                self.pending.add(channel)
                self.condition.notify()

    def stop(self):
        self.check()
        with self.condition:
            self.pending.clear()
            self.stop_requested = True
            self.condition.notify()

    def status_text(self):
        self.check()
        with self.condition:
            active = sorted(self.active)
        state = "pulsing " + ", ".join(map(str, active)) if active else "ready"
        return f"LRA {'SIMULATED' if self.fd is None else 'sidebar'}: {state}"

    def _run(self):
        try:
            try:
                self._schedule()
            finally:
                self._stop_all()
        except OSError as exc:
            self.failure = exc
        finally:
            with self.condition:
                self.active.clear()

    def _schedule(self):
        deadlines = {}
        while True:
            with self.condition:
                if self.closing:
                    return
                if self.stop_requested:
                    self.stop_requested = False
                    deadlines.clear()
                    self.active.clear()
                    stop_requested = True
                else:
                    stop_requested = False
                    self.pending.difference_update(deadlines)
                    due = min(deadlines, key=deadlines.get, default=None)
                    wait = None if due is None else deadlines[due] - time.monotonic()
                    if wait is not None and wait <= 0:
                        channel, wave, interval = due, 0, 0
                        del deadlines[channel]
                        self.active.discard(channel)
                    elif self.pending:
                        channel, wave, interval = min(self.pending), WAVE, REPLAY_MS
                        self.pending.remove(channel)
                        self.active.add(channel)
                    else:
                        self.condition.wait(timeout=wait)
                        continue
            if stop_requested:
                self._stop_all()
                continue
            self._write(channel, wave, interval)
            if wave:
                deadlines[channel] = time.monotonic() + PULSE_MS / 1000
            time.sleep(FRAME_GAP_SECONDS)


def install_signal_handlers():
    """Let CLI pulse cleanup run on Ctrl+C, SIGTERM and terminal hangup."""

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupt)
