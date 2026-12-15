#!/usr/bin/env python3
"""Check a DOGlove MCU connection; optionally send a short LRA pulse or stops."""

import argparse
import math
import sys
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from teleglove.lra import (
    BAUD,
    CHANNELS,
    FINGERS,
    install_signal_handlers,
    open_lra_port,
    probe_mcu,
    pulse_channels,
    stop_all,
)


def check_lra(device, *, channels=(0,), pulse=False, stop=False, timeout=1.0, simulate=False):
    print(f"\nLRA controller: {device} @ {BAUD} baud")
    if simulate:
        print("SIMULATED: no serial device opened and no vibration commands sent.")
        print("Selected channels: " + ", ".join(map(str, channels)))
        return 0
    try:
        with open_lra_port(device) as fd:
            if stop:
                stop_all(fd)
                print("STOP SENT to channels 0–4; firmware does not acknowledge commands.")
                return 0
            packet = probe_mcu(fd, timeout)
            if packet is None:
                print(
                    "UNVERIFIED: port opened, but no checksum-valid DOGlove MCU telemetry received."
                )
                print("No LRA commands sent. Check the MCU port, firmware and 921600 baud wiring.")
                return 1
            print(f"MCU CONNECTED: valid sensor packet, timestamp {packet.timestamp}.")
            if pulse:
                pulse_channels(fd, channels)
                print(
                    "PULSE/STOP SENT. Confirm vibration by touch; there is no per-LRA acknowledgement."
                )
            else:
                print("PASSIVE CHECK: no commands sent; use --pulse to test vibration.")
            for channel in channels:
                print(
                    f"  channel {channel} ({FINGERS[channel]}): "
                    + (
                        "PULSE SENT, physical response unverified"
                        if pulse
                        else "NOT ACTUATION-TESTED"
                    )
                )
        return 0
    except KeyboardInterrupt:
        print("LRA test interrupted; pulse cleanup attempted all-channel stops.", file=sys.stderr)
        return 130
    except (OSError, ValueError) as exc:
        print(f"LRA FAILED: {exc}", file=sys.stderr)
        if pulse or stop:
            print(
                "If vibration continues after a failed stop, disconnect controller power.",
                file=sys.stderr,
            )
        return 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="MCU serial port, at 921600 baud")
    parser.add_argument("--channels", type=int, nargs="+", choices=CHANNELS, default=[0])
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument(
        "--pulse", action="store_true", help="Send one 150 ms pulse per selected channel"
    )
    actions.add_argument(
        "--stop", action="store_true", help="Send stops to all five channels immediately"
    )
    parser.add_argument("--timeout", type=float, default=1.0)
    parser.add_argument("--simulate", action="store_true")
    args = parser.parse_args(argv)
    if len(set(args.channels)) != len(args.channels):
        parser.error("LRA channels must be distinct.")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive.")
    return check_lra(
        args.device,
        channels=args.channels,
        pulse=args.pulse,
        stop=args.stop,
        timeout=args.timeout,
        simulate=args.simulate,
    )


if __name__ == "__main__":
    install_signal_handlers()
    raise SystemExit(main())
