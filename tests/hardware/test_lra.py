"""Exercise LRA wire frames and cleanup on virtual serial ports, never hardware."""

import os
import pty
import select
import struct
import time
from contextlib import contextmanager
from types import SimpleNamespace

import pytest

from teleglove import lra
from tests.hardware import lra_check, test_motor_connection


def mcu_packet(timestamp=123):
    reference = 3_300_000
    sensors = tuple(range(-8, 8))
    checksum = (reference + sum(sensors)) & 0xFFFF
    return lra.MCU_HEADER + struct.pack("<I16iI", reference, *sensors, checksum << 16 | timestamp)


@contextmanager
def serial_pair():
    master, slave = pty.openpty()
    try:
        with lra.open_lra_port(os.ttyname(slave)) as fd:
            yield master, fd
    finally:
        os.close(slave)
        os.close(master)


def read_frames(master, count):
    data = bytearray()
    deadline = time.monotonic() + 1.0
    while len(data) < count * 7:
        timeout = max(0, deadline - time.monotonic())
        assert select.select([master], [], [], timeout)[0], "Missing LRA serial frame"
        data.extend(os.read(master, count * 7 - len(data)))
    frames = []
    for offset in range(0, len(data), 7):
        frame = data[offset : offset + 7]
        assert frame[:2] == b"\x55\xaa"
        assert frame[6] == sum(frame[2:6]) & 0xFF
        frames.append((frame[2], frame[3], int.from_bytes(frame[4:6], "big")))
    return frames


def test_wire_format_matches_glove_servo_bridge():
    assert lra.encode_frame(0, 56, 60_000) == bytes.fromhex("55 aa 00 38 ea 60 82")
    assert lra.encode_frame(2, 0, 0) == bytes.fromhex("55 aa 02 00 00 00 02")


@pytest.mark.parametrize(
    "values", [(-1, 0, 0), (5, 0, 0), (0, 256, 0), (0, 0, 65536), (True, 0, 0)]
)
def test_invalid_commands_are_rejected_before_io(values):
    with pytest.raises(ValueError):
        lra.encode_frame(*values)


def test_partial_writes_still_send_exact_frame(monkeypatch):
    write = os.write
    with serial_pair() as (master, fd):
        monkeypatch.setattr(lra.os, "write", lambda fd, data: write(fd, data[:2]))
        lra.send_frame(fd, 2, lra.WAVE, lra.REPLAY_MS)
        assert read_frames(master, 1) == [(2, 56, 60_000)]


@pytest.mark.parametrize("interrupt", [False, True])
def test_short_pulse_always_sends_explicit_stops(monkeypatch, interrupt):
    waits = []

    def sleep(seconds):
        waits.append(seconds)
        if interrupt and seconds == lra.PULSE_MS / 1000:
            raise KeyboardInterrupt

    monkeypatch.setattr(lra.time, "sleep", sleep)
    with serial_pair() as (master, fd):
        if interrupt:
            with pytest.raises(KeyboardInterrupt):
                lra.pulse_channels(fd, [1])
        else:
            lra.pulse_channels(fd, [1])
        stops = [(i, 0, 0) for i in range(5)]
        assert read_frames(master, 12) == stops + [(1, 56, 60_000), (1, 0, 0)] + stops
        assert 0.15 in waits


def test_stop_all_attempts_every_channel_on_write_error(monkeypatch):
    attempted = []

    def send(fd, channel, wave, interval):
        attempted.append(channel)
        if channel == 1:
            raise OSError("Disconnected")

    monkeypatch.setattr(lra, "send_frame", send)
    monkeypatch.setattr(lra.time, "sleep", lambda seconds: None)
    with pytest.raises(OSError, match="channel 1"):
        lra.stop_all(-1)
    assert attempted == [0, 1, 2, 3, 4]


def test_mcu_stream_parser_handles_noise_partial_packets_and_bad_checksum():
    packet = mcu_packet()
    buffer = bytearray(b"noise" + packet[:3])
    assert lra.pop_mcu_packet(buffer) is None
    buffer.extend(packet[3:30])
    assert lra.pop_mcu_packet(buffer) is None
    buffer.extend(packet[30:])
    result = lra.pop_mcu_packet(buffer)
    assert result.reference_microvolts == 3_300_000
    assert result.sensors == tuple(range(-8, 8))
    assert result.timestamp == 123
    bad = bytearray(packet)
    bad[-1] ^= 0x80
    buffer.extend(bad + mcu_packet(timestamp=456))
    assert lra.pop_mcu_packet(buffer).timestamp == 456


def test_passive_probe_reads_real_serial_bytes_without_writes():
    with serial_pair() as (master, fd):
        os.write(master, mcu_packet())
        assert lra.probe_mcu(fd, timeout=0.1).timestamp == 123
        assert not select.select([master], [], [], 0)[0]
        assert lra.probe_mcu(fd, timeout=0.01) is None


@contextmanager
def fake_port(device):
    yield -1


def test_unidentified_port_cannot_receive_a_pulse(monkeypatch, capsys):
    monkeypatch.setattr(lra_check, "open_lra_port", fake_port)
    monkeypatch.setattr(lra_check, "probe_mcu", lambda *a: None)
    monkeypatch.setattr(lra_check, "pulse_channels", lambda *a: pytest.fail("Unverified MCU"))
    assert lra_check.check_lra("unknown", pulse=True) == 1
    assert "No LRA commands sent" in capsys.readouterr().out


def test_connection_check_does_not_actuate_by_default(monkeypatch, capsys):
    monkeypatch.setattr(lra_check, "open_lra_port", fake_port)
    monkeypatch.setattr(lra_check, "probe_mcu", lambda *a: SimpleNamespace(timestamp=123))
    monkeypatch.setattr(lra_check, "pulse_channels", lambda *a: pytest.fail("Passive check"))
    monkeypatch.setattr(lra_check, "stop_all", lambda *a: pytest.fail("Passive check"))
    assert lra_check.check_lra("MCU") == 0
    assert "NOT ACTUATION-TESTED" in capsys.readouterr().out


def test_system_check_continues_after_motor_failure_and_closes_shared_port(monkeypatch):
    events = []
    bus = SimpleNamespace(
        open=lambda: events.append("motor open"),
        close=lambda: events.append("motor closed"),
    )
    monkeypatch.setattr(test_motor_connection, "DynamixelBus", lambda *a: bus)
    monkeypatch.setattr(
        test_motor_connection,
        "inspect_motor",
        lambda *a: test_motor_connection.failed_report(5, "No motor response"),
    )

    def check_lra(device, **kwargs):
        assert device == "/dev/shared"
        assert events[-1] == "motor closed"
        events.append("LRA checked")
        return 0

    monkeypatch.setattr(test_motor_connection, "check_lra", check_lra)
    assert (
        test_motor_connection.main(
            ["--device", "/dev/shared", "--ids", "5", "--lra-device", "/dev/shared"]
        )
        == 1
    )
    assert events == ["motor open", "motor closed", "LRA checked"]


def test_lra_error_affects_system_check_exit_status(monkeypatch):
    monkeypatch.setattr(test_motor_connection, "check_lra", lambda *a, **k: 1)
    assert test_motor_connection.main(["--simulate", "--ids", "5", "--lra-device", "MCU"]) == 1


def test_simulation_never_opens_lra_hardware(monkeypatch):
    monkeypatch.setattr(
        lra_check, "open_lra_port", lambda *a: pytest.fail("No hardware in simulation")
    )
    assert lra_check.main(["--device", "MCU", "--pulse", "--simulate"]) == 0


def test_background_pulse_stops_without_gui_updates():
    with serial_pair() as (master, fd):
        with lra.LraPulseSession(fd, [0, 1, 2]) as session:
            assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]
            session.trigger(1)
            assert read_frames(master, 1) == [(1, 56, 60_000)]
            # A stalled/paused viewer cannot delay the independently timed stop.
            time.sleep(0.3)
            assert select.select([master], [], [], 0)[0]
            assert read_frames(master, 1) == [(1, 0, 0)]
        assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]


def test_background_session_close_cancels_active_pulse(monkeypatch):
    monkeypatch.setattr(lra, "PULSE_MS", 10_000)
    with serial_pair() as (master, fd):
        with lra.LraPulseSession(fd, [2]) as session:
            assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]
            session.trigger(2)
            assert read_frames(master, 1) == [(2, 56, 60_000)]
        assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]
        assert not session.thread.is_alive()


def test_background_stop_all_cancels_active_pulse(monkeypatch):
    monkeypatch.setattr(lra, "PULSE_MS", 10_000)
    with serial_pair() as (master, fd):
        with lra.LraPulseSession(fd, [2]) as session:
            assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]
            session.trigger(2)
            assert read_frames(master, 1) == [(2, 56, 60_000)]
            session.stop()
            assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]
        assert read_frames(master, 5) == [(i, 0, 0) for i in range(5)]


def test_background_serial_failure_surfaces_and_attempts_all_stops(monkeypatch):
    attempts = []

    def send(fd, channel, wave, interval):
        attempts.append((channel, wave, interval))
        if wave:
            raise OSError("Serial disconnected")

    monkeypatch.setattr(lra, "send_frame", send)
    with pytest.raises(OSError, match="Serial disconnected"):
        with lra.LraPulseSession(-1, [0]) as session:
            session.trigger(0)
            deadline = time.monotonic() + 1
            while session.failure is None:
                assert time.monotonic() < deadline
                time.sleep(0.005)
            session.check()
    assert attempts[-5:] == [(i, 0, 0) for i in range(5)]
