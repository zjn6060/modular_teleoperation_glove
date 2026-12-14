#!/usr/bin/env python3
"""通过 DOGlove 主板串口依次点振五个 LRA 通道。"""

import argparse
from contextlib import contextmanager
import fcntl
import os
import select
import signal
import termios
import time
import tty


CHANNELS = range(5)
WAVE = 56
PULSE_MS = 150
# The firmware repeats at this interval until it receives a stop frame.
# A long interval leaves time to cut power if a disconnected port cannot send the stop.
REPLAY_MS = 60_000
FRAME_GAP_SECONDS = 0.020
WRITE_TIMEOUT_SECONDS = 0.080


@contextmanager
def open_lra_port(port):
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


def send_frame(fd, channel, wave, interval_ms):
    payload = bytes((channel, wave)) + interval_ms.to_bytes(2, "big")
    frame = b"\x55\xaa" + payload + bytes((sum(payload) & 0xFF,))
    deadline = time.monotonic() + WRITE_TIMEOUT_SECONDS
    while frame:
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([], [fd], [], remaining)[1]:
            raise TimeoutError("DOGlove 串口写入超时")
        try:
            written = os.write(fd, frame)
        except BlockingIOError:
            continue
        frame = frame[written:]


def stop_all(fd):
    failure = None
    for channel in CHANNELS:
        try:
            send_frame(fd, channel, 0, 0)
        except OSError as error:
            if failure is None:
                failure = error
        # Leave space for the firmware's UART receive-to-idle event.
        time.sleep(FRAME_GAP_SECONDS)
    if failure is not None:
        raise failure


def test_channels(fd):
    try:
        stop_all(fd)
        for channel in CHANNELS:
            print(f"通道 {channel}：点振 {PULSE_MS} ms", flush=True)
            try:
                send_frame(fd, channel, WAVE, REPLAY_MS)
                time.sleep(PULSE_MS / 1000)
            finally:
                send_frame(fd, channel, 0, 0)
                time.sleep(FRAME_GAP_SECONDS)
            time.sleep(1 - PULSE_MS / 1000 - FRAME_GAP_SECONDS)
    finally:
        stop_all(fd)


def interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", metavar="串口", help="主板串口，例如 /dev/ttyUSB0")
    parser.add_argument("--stop", action="store_true", help="仅发送停止指令到五个通道")
    args = parser.parse_args()

    try:
        with open_lra_port(args.port) as fd:
            if args.stop:
                stop_all(fd)
            else:
                test_channels(fd)
    except (OSError, termios.error) as error:
        parser.exit(1, f"串口测试失败：{error}\n")
    except KeyboardInterrupt:
        parser.exit(130, "\n测试已中断。\n")

    print("已向五个通道发送停止指令。")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    main()
