#!/usr/bin/env python3
"""Run the TeleGlove real2sim or sim2real experiment.

real2sim leaves torque off; sim2real homes the glove then follows the sliders.
"""
from pathlib import Path
import argparse
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from servo import CONFIG_PATH, load_config, motor_configs, open_driver
from simulation.teleglove.servo_bridge import (
    MAX_SPEED, SIM2REAL_CURRENT_MA, HOME_SPEED, HOME_TIMEOUT, HOME_TOLERANCE_TICKS,
    check_position_modes, report_settings, temporary_current_test,
    uniform_current_limit, make_bridge,
)
if __package__:
    from .view_teleglove_four_finger import run
else:
    from view_teleglove_four_finger import run


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('mode', choices=('real2sim', 'sim2real'))
    parser.add_argument('--config', type=Path, default=CONFIG_PATH)
    parser.add_argument('--device', help='default: value in the config')
    parser.add_argument('--baud', type=int, help='default: value in the config')
    parser.add_argument('--simulate', action='store_true')
    parser.add_argument('--settings-only', action='store_true',
                        help='read current/gain settings and exit; no register writes, torque enable, or viewer')
    parser.add_argument('--max-speed', type=float, default=MAX_SPEED, help='symmetric target slew limit in rad/s')
    parser.add_argument('--home-speed', type=float, default=HOME_SPEED, help='startup homing target slew in rad/s')
    parser.add_argument('--home-timeout', type=float, default=HOME_TIMEOUT, help='homing timeout in seconds')
    parser.add_argument('--home-tolerance-ticks', type=int, default=HOME_TOLERANCE_TICKS,
                        help='physical homing arrival tolerance in encoder ticks (default: 13, about 1.14 degrees)')
    parser.add_argument('--diagnostics', action='store_true', help='print position/current/voltage feedback once per second')
    parser.add_argument('--current-ma', type=int,
                        help=f'uniform mode-5 Goal Current for all motors (default: {SIM2REAL_CURRENT_MA} mA); restores on exit')
    parser.add_argument('--test-id', type=int, help='single motor ID for an explicit temporary current test')
    parser.add_argument('--test-current-ma', type=int,
                        help='temporary mode-5 Goal Current in mA; restores original goal/limit on exit')
    args = parser.parse_args(argv)
    if args.current_ma is not None:
        if args.mode != 'sim2real' or args.settings_only or args.test_current_ma is not None:
            parser.error('--current-ma requires sim2real and cannot be combined with --settings-only or a single-ID test.')
        if not 1 <= args.current_ma <= 1750:
            parser.error('--current-ma must be in 1..1750.')
    if (args.test_id is None) != (args.test_current_ma is None):
        parser.error('--test-id and --test-current-ma must be supplied together.')
    if args.test_current_ma is not None:
        if args.mode != 'sim2real' or args.settings_only:
            parser.error('A current test requires sim2real and cannot be combined with --settings-only.')
        if not 1 <= args.test_current_ma <= 1750:
            parser.error('--test-current-ma must be in 1..1750.')

    config = load_config(args.config)
    motors = motor_configs(config)
    driver = open_driver(motors, args.device or config['device'],
                         args.baud or config['baudrate'], args.simulate)
    hook = make_bridge(driver, config, motors, args.mode, max_speed=args.max_speed,
                       home_speed=args.home_speed, home_timeout=args.home_timeout,
                       home_tolerance_ticks=args.home_tolerance_ticks,
                       diagnostics=args.diagnostics)
    with driver:
        if args.settings_only:
            print('Read-only settings report; no register writes or torque changes.')
            report_settings(driver)
            return
        if args.mode == 'sim2real':
            check_position_modes(driver)
        else:
            failures = driver.disable_torque()
            if failures:
                raise SystemExit('Could not disable torque: ' + '; '.join(failures))
            print('real2sim: torque OFF. Move the real fingers; abduction stays on the sidebar.')
        if args.mode == 'sim2real' and args.test_current_ma is None:
            current_context = uniform_current_limit(
                driver, args.current_ma if args.current_ma is not None else SIM2REAL_CURRENT_MA)
        else:
            current_context = temporary_current_test(driver, args.test_id, args.test_current_ma)
        with current_context:
            if args.mode == 'sim2real':
                report_settings(driver)
            run(hook)


if __name__ == '__main__':
    main()
