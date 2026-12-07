#!/usr/bin/env python3
"""Calibrate the glove servos' zero position and range of motion.

1. Torque is disabled so the fingers can be moved by hand.
2. Put every finger's EF rod parallel to the palm plane and press Enter;
   these ticks become each servo's zero at the EF-horizontal reference.
3. Move every finger through its full range and press Enter; the extremes
   become the position limits used to clamp sim-to-real commands.

Motor IDs, joint mappings and directions are kept from an existing config.
The sim joint offset is read from the EF-horizontal reference pose, so the
newly captured physical zero and the preview use the same reference.
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

from dataclasses import replace

from simulation.teleglove.model import REFERENCE_POSE, reference_angles
from teleglove import CONFIG_PATH, DEFAULT_SERVOS, GloveConfig, open_driver, save_config
from teleglove.glove_zero_calibration import ZeroCalibration
from xl330 import MotorConfig


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--device", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--output", type=Path, default=CONFIG_PATH)
    parser.add_argument("--simulate", action="store_true")
    return parser.parse_args(argv)


def sample_until_enter(driver, prompt, on_sample):
    """Read positions continuously, showing them, until the user presses Enter."""
    print(prompt)
    done = threading.Event()
    answer = []

    def read_line():
        answer.append(sys.stdin.readline())
        done.set()

    threading.Thread(target=read_line, daemon=True).start()
    positions = driver.read_positions()
    while not done.is_set():
        positions = driver.read_positions()
        line = on_sample(positions)
        print(f"\r{line}   ", end="", flush=True)
        time.sleep(0.05)
    print()
    if answer and answer[0] == "":
        raise EOFError("Calibration requires an interactive terminal; input closed.")
    return positions


def main(argv=None):
    args = parse_args(argv)
    if args.output.exists():
        config = GloveConfig.load(args.output)
    else:
        config = GloveConfig.from_mapping(
            {
                "servos": [
                    {"finger": finger, "motor_id": motor_id, "joint": joint}
                    for finger, motor_id, joint in DEFAULT_SERVOS
                ]
            }
        )
    config = replace(config, device=args.device, baudrate=args.baud)
    recorder = ZeroCalibration(config, REFERENCE_POSE, reference_angles())
    motors = [MotorConfig(motor_id=s.motor.motor_id, name=s.finger) for s in config.servos]
    names = {s.motor.motor_id: s.finger for s in config.servos}
    with open_driver(motors, args.device, args.baud, args.simulate) as driver:
        failures = driver.disable_torque()
        if failures:
            raise SystemExit("Could not disable torque: " + "; ".join(failures))
        print("Torque disabled; move the glove by hand.")
        zeros = sample_until_enter(
            driver,
            "Step 1: align the EF rods with the palm plane, then press Enter.",
            lambda positions: "  ".join(f"{names[i]}={p}" for i, p in positions.items()),
        )
        recorder.capture_zero(zeros)

        def track(positions):
            recorder.observe(positions)
            return "  ".join(
                f"{names[i]}=[{recorder.low[i]:+d},{recorder.high[i]:+d}]" for i in positions
            )

        sample_until_enter(
            driver, "Step 2: move each finger through its full range, then press Enter.", track
        )
    result = recorder.result()
    save_config(result, args.output)
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
