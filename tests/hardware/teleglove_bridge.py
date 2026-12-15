#!/usr/bin/env python3
"""Run the TeleGlove real2sim or sim2real experiment.

real2sim defaults to thumb/index/middle IDs 5/3/4 with verified torque off.
Use --config for the legacy calibrated bridge. sim2real homes that calibrated
glove then follows the sliders.
"""

import argparse
import logging
import math
import sys
from contextlib import ExitStack
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))
from simulation.teleglove.adapter import (
    HOME_SPEED,
    HOME_TIMEOUT,
    HOME_TOLERANCE_TICKS,
    MAX_SPEED,
    SIM2REAL_CURRENT_MA,
    make_bridge,
)
from simulation.teleglove.feedback_view import RelativeMotorFeedback
from simulation.teleglove.model import FINGER_ORDER
from teleglove import CONFIG_PATH, load_config, motor_configs, open_driver
from teleglove.lra import LraPulseSession, install_signal_handlers, open_lra_port
from tests.simulation.view_teleglove import run
from xl330 import DriverError, MotorConfig, Register, SafetyError
from xl330.sessions import check_position_modes, temporary_current_limit, uniform_current_limit


def report_settings(driver):
    """Read existing settings; never increase the available current implicitly."""
    print(
        "ID | MODE | GoalCurrent(mA) | CurrentLimit(mA) | Kp(raw) | Ki(raw) | Kd(raw) | Torque(0/1) | DriveMode | ProfileVel(raw) | ProfileAccel(raw)"
    )
    for motor_id in driver.motor_ids:
        values = [
            driver.read_register(motor_id, reg)
            for reg in (
                Register.OPERATING_MODE,
                Register.GOAL_CURRENT,
                Register.CURRENT_LIMIT,
                Register.POSITION_P_GAIN,
                Register.POSITION_I_GAIN,
                Register.POSITION_D_GAIN,
                Register.TORQUE_ENABLE,
                Register.DRIVE_MODE,
                Register.PROFILE_VELOCITY,
                Register.PROFILE_ACCELERATION,
            )
        ]
        if values[1] >= 32768:
            values[1] -= 65536
        print(f"{motor_id} | " + " | ".join(map(str, values)))


def run_feedback_preview(args, motor_ids, directions):
    """Read the selected physical fingers into the uncalibrated preview."""
    motors = [
        MotorConfig(motor_id=i, name=finger, direction=direction)
        for finger, i, direction in zip(FINGER_ORDER, motor_ids, directions)
    ]
    driver = open_driver(
        motors, args.device or "/dev/ttyUSB0", args.baud or 1_000_000, args.simulate
    )
    try:
        with driver:
            if args.settings_only:
                report_settings(driver)
                return 0
            try:
                failures = driver.disable_torque()
                if failures:
                    raise SafetyError("Could not disable torque: " + "; ".join(failures))
                enabled = [
                    i for i in motor_ids if driver.read_register(i, Register.TORQUE_ENABLE) != 0
                ]
                if enabled:
                    raise SafetyError(f"Torque remains enabled on motor IDs {enabled}.")
                print(
                    "Torque OFF verified. Mapping: "
                    + ", ".join(f"{m.name}={m.motor_id}" for m in motors)
                )
                print("Relative preview: startup finger positions become the model reference.")
                print("No old calibration is loaded. Backspace re-zeros the current pose.")
                hook = RelativeMotorFeedback(
                    driver, motors, rate=args.rate, diagnostics=args.diagnostics
                )
                with ExitStack() as resources:
                    viewer_options = {
                        "fingers": len(motors),
                        "preview": True,
                        "status_text": hook.status_text,
                    }
                    if args.lra_device:
                        fd = None
                        if not args.simulate:
                            fd = resources.enter_context(open_lra_port(args.lra_device))
                        channels = args.lra_channels or list(range(len(motors)))
                        pulses = resources.enter_context(LraPulseSession(fd, channels))
                        viewer_options.update(lra=pulses, lra_channels=channels)
                        print(f"LRA sidebar enabled: {args.lra_device}; channels {channels}.")
                    run(hook.bind, **viewer_options)
            finally:
                failures = driver.disable_torque()
                if failures:
                    raise SafetyError("Could not release torque on exit: " + "; ".join(failures))
    except KeyboardInterrupt:
        return 130
    except (DriverError, OSError) as exc:
        print(f"Glove feedback failed: {exc}", file=sys.stderr)
        return 1
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("mode", choices=("real2sim", "sim2real"))
    parser.add_argument(
        "--config",
        type=Path,
        help="Use the legacy calibrated bridge with this config; sim2real defaults to servos.json",
    )
    parser.add_argument(
        "--fingers",
        type=int,
        choices=range(1, 6),
        help="real2sim preview count (default: 3)",
    )
    parser.add_argument(
        "--ids",
        type=int,
        nargs="+",
        help="Motor IDs in thumb-first order (default for 3 fingers: 5 3 4)",
    )
    parser.add_argument(
        "--directions",
        type=int,
        choices=(-1, 1),
        nargs="+",
        help="Encoder signs in finger order (default: all +1)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="real2sim preview read rate in Hz (default: 20)",
    )
    parser.add_argument("--device", help="default: value in the config")
    parser.add_argument("--baud", type=int, help="default: value in the config")
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument(
        "--lra-device", help="Enable LRA sidebar output on this MCU port (for example /dev/ttyUSB1)"
    )
    parser.add_argument(
        "--lra-channels",
        type=int,
        nargs="+",
        choices=range(5),
        help="LRA channels in selected finger order (default: 0 1 2 for three fingers)",
    )
    parser.add_argument(
        "--settings-only",
        action="store_true",
        help="read current/gain settings and exit; no register writes, torque enable, or viewer",
    )
    parser.add_argument(
        "--max-speed", type=float, default=MAX_SPEED, help="symmetric target slew limit in rad/s"
    )
    parser.add_argument(
        "--home-speed", type=float, default=HOME_SPEED, help="startup homing target slew in rad/s"
    )
    parser.add_argument(
        "--home-timeout", type=float, default=HOME_TIMEOUT, help="homing timeout in seconds"
    )
    parser.add_argument(
        "--home-tolerance-ticks",
        type=int,
        default=HOME_TOLERANCE_TICKS,
        help="physical homing arrival tolerance in encoder ticks (default: 13, about 1.14 degrees)",
    )
    parser.add_argument(
        "--diagnostics",
        action="store_true",
        help="print position/current/voltage feedback once per second",
    )
    parser.add_argument(
        "--current-ma",
        type=int,
        help=f"uniform mode-5 Goal Current for all motors (default: {SIM2REAL_CURRENT_MA} mA); restores on exit",
    )
    parser.add_argument(
        "--test-id", type=int, help="single motor ID for an explicit temporary current test"
    )
    parser.add_argument(
        "--test-current-ma",
        type=int,
        help="temporary mode-5 Goal Current in mA; restores original goal/limit on exit",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    if args.lra_channels is not None and not args.lra_device:
        parser.error("--lra-channels requires --lra-device.")
    if args.lra_device:
        if args.mode != "real2sim" or args.config is not None or args.settings_only:
            parser.error(
                "--lra-device requires the real2sim preview without --config/--settings-only."
            )
        if Path(args.lra_device).resolve() == Path(args.device or "/dev/ttyUSB0").resolve():
            parser.error("Motor feedback and LRA output require different serial ports.")
    if args.baud is not None and args.baud <= 0:
        parser.error("--baud must be positive.")
    if not math.isfinite(args.rate) or not 0 < args.rate <= 100:
        parser.error("--rate must be finite and in (0, 100].")
    if (args.mode != "real2sim" or args.config is not None) and any(
        value is not None for value in (args.fingers, args.ids, args.directions)
    ):
        parser.error("--fingers, --ids and --directions require real2sim without --config.")
    if args.current_ma is not None:
        if args.mode != "sim2real" or args.settings_only or args.test_current_ma is not None:
            parser.error(
                "--current-ma requires sim2real and cannot be combined with --settings-only or a single-ID test."
            )
        if not 1 <= args.current_ma <= 1750:
            parser.error("--current-ma must be in 1..1750.")
    if (args.test_id is None) != (args.test_current_ma is None):
        parser.error("--test-id and --test-current-ma must be supplied together.")
    if args.test_current_ma is not None:
        if args.mode != "sim2real" or args.settings_only:
            parser.error(
                "A current test requires sim2real and cannot be combined with --settings-only."
            )
        if not 1 <= args.test_current_ma <= 1750:
            parser.error("--test-current-ma must be in 1..1750.")

    if args.mode == "real2sim" and args.config is None:
        count = args.fingers if args.fingers is not None else 3
        if args.ids is None and count > 3:
            parser.error("Supply --ids in thumb/index/middle/ring/little order for 4 or 5 fingers.")
        motor_ids = args.ids if args.ids is not None else [5, 3, 4][:count]
        directions = args.directions if args.directions is not None else [1] * count
        if len(motor_ids) != count or len(directions) != count:
            parser.error("--ids and --directions must each contain one value per selected finger.")
        if len(set(motor_ids)) != count or any(not 0 <= i <= 252 for i in motor_ids):
            parser.error("Motor IDs must be distinct values in 0..252.")
        if args.lra_channels is not None and (
            len(args.lra_channels) != count or len(set(args.lra_channels)) != count
        ):
            parser.error("--lra-channels must contain one distinct channel per selected finger.")
        return run_feedback_preview(args, motor_ids, directions)

    config = load_config(args.config or CONFIG_PATH)
    motors = motor_configs(config)
    driver = open_driver(
        motors, args.device or config["device"], args.baud or config["baudrate"], args.simulate
    )
    hook = make_bridge(
        driver,
        config,
        motors,
        args.mode,
        max_speed=args.max_speed,
        home_speed=args.home_speed,
        home_timeout=args.home_timeout,
        home_tolerance_ticks=args.home_tolerance_ticks,
        diagnostics=args.diagnostics,
    )
    with driver:
        if args.settings_only:
            print("Read-only settings report; no register writes or torque changes.")
            report_settings(driver)
            return
        if args.mode == "sim2real":
            check_position_modes(driver)
        else:
            failures = driver.disable_torque()
            if failures:
                raise SystemExit("Could not disable torque: " + "; ".join(failures))
            print("real2sim: torque OFF. Move the real fingers; abduction stays on the sidebar.")
        if args.mode == "sim2real" and args.test_current_ma is None:
            current_context = uniform_current_limit(
                driver, args.current_ma if args.current_ma is not None else SIM2REAL_CURRENT_MA
            )
        else:
            current_context = temporary_current_limit(driver, args.test_id, args.test_current_ma)
        with current_context:
            if args.mode == "sim2real":
                report_settings(driver)
            run(hook)


if __name__ == "__main__":
    install_signal_handlers()
    raise SystemExit(main())
