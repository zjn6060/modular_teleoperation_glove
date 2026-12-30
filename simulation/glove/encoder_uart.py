"""Read the stock DOGlove PCB's STM32 encoder stream without transmitting."""

import struct
import time


BAUD_RATE = 921_600
ADC_CHANNELS = 16
HEADER = b"\xaa\x55\x00\x00"
FRAME = struct.Struct("<4sI16iI")


class EncoderFrameReader:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, chunk):
        """Return angle tuples in ENC0–ENC15 order from all complete valid frames."""
        self.buffer.extend(chunk)
        frames = []
        while len(self.buffer) >= FRAME.size:
            start = self.buffer.find(HEADER)
            if start == -1:
                # Keep any prefix of a header split across two reads.
                del self.buffer[:-(len(HEADER) - 1)]
                break
            del self.buffer[:start]
            if len(self.buffer) < FRAME.size:
                break
            _, reference_uv, *counts, trailer = FRAME.unpack_from(self.buffer)
            expected_checksum = (reference_uv + sum(counts)) & 0xFFFF
            if reference_uv == 0 or trailer >> 16 != expected_checksum:
                del self.buffer[:1]
                continue
            del self.buffer[:FRAME.size]
            degrees_per_count = 5.0 * 360.0 * 1_000_000 / (0x7FFFFF * reference_uv)
            frames.append(tuple(count * degrees_per_count for count in counts))
        return frames


def probe(encoder_port, channel, duration=5.0):
    """Report received bytes, valid frames and encoder travel during the sample."""
    parser = EncoderFrameReader()
    received = 0
    angles = []
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        chunk = encoder_port.read(min(max(encoder_port.in_waiting, 1), 8192))
        received += len(chunk)
        angles.extend(frame[channel] for frame in parser.feed(chunk))
    return received, angles
