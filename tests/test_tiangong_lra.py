"""Verify that the LRA firmware receives an explicit stop after a pulse."""

from contextlib import contextmanager
import os
import pty
import select
from time import monotonic

from simulation.tiangong import contact_lra
from simulation.tiangong.lra_test import CHANNELS, REPLAY_MS, WAVE, open_lra_port


ALL_STOP = [(channel, 0, 0) for channel in CHANNELS]
FRAME_SIZE = 7


@contextmanager
def serial_pair():
    master, slave = pty.openpty()
    try:
        with open_lra_port(os.ttyname(slave)) as fd:
            yield master, fd
    finally:
        os.close(slave)
        os.close(master)


def read_frames(master, count):
    remaining = FRAME_SIZE * count
    deadline = monotonic() + 2.0
    received = bytearray()
    while remaining:
        timeout = max(0.0, deadline - monotonic())
        assert select.select([master], [], [], timeout)[0], "Timed out waiting for a DOGlove frame"
        chunk = os.read(master, remaining)
        received.extend(chunk)
        remaining -= len(chunk)

    frames = []
    for offset in range(0, len(received), FRAME_SIZE):
        frame = received[offset:offset + FRAME_SIZE]
        assert frame[:2] == b"\x55\xaa"
        assert frame[6] == sum(frame[2:6]) & 0xFF
        frames.append((frame[2], frame[3], int.from_bytes(frame[4:6], "big")))
    return frames


def test_contact_pulse_sends_explicit_stop():
    with serial_pair() as (master, fd):
        with contact_lra.ContactPulses(fd) as pulses:
            assert read_frames(master, 5) == ALL_STOP
            pulses.trigger({1})
            assert read_frames(master, 2) == [(1, WAVE, REPLAY_MS), (1, 0, 0)]
        assert read_frames(master, 5) == ALL_STOP


def test_closing_while_pulsing_stops_all_channels(monkeypatch):
    monkeypatch.setattr(contact_lra, "PULSE_MS", 10_000)
    with serial_pair() as (master, fd):
        with contact_lra.ContactPulses(fd) as pulses:
            assert read_frames(master, 5) == ALL_STOP
            pulses.trigger({2})
            assert read_frames(master, 1) == [(2, WAVE, REPLAY_MS)]
        assert read_frames(master, 5) == ALL_STOP
