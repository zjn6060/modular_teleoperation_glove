#!/usr/bin/env python3
"""Single-index TeleGlove virtual-wall experiment; hardware is opt-in."""
from pathlib import Path
import argparse
import faulthandler
import math
import os
import sys
import time
import traceback

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from driver import Register
from driver.errors import SafetyError
from servo import CONFIG_PATH, load_config, motor_configs, open_driver
from simulation.teleglove.haptic_feedback import (
    DEFAULT_CURRENT_MA, DEFAULT_STIFFNESS, KinematicWall, VirtualWall,
    build_scene, current_session, ramp_current, signed_current, check_state,
)


def run(args, servo, motor, model, data, aid, gear, lo, hi, driver=None, proxy=None):
    import mujoco.viewer
    proxy = proxy or KinematicWall(model, data, aid, gear, lo, hi)
    wall = VirtualWall(args.stiffness, args.max_current_ma)
    flags = {'enabled': False, 'quit': False}
    def key_callback(key):
        if key == 32:
            flags['enabled'] = not flags['enabled']
        elif key in (81, 256):
            flags['quit'] = True
    tip, box = model.geom('haptic_tip').id, model.geom('haptic_box').id
    base_ctrl = data.ctrl.copy()
    last = None
    last_print = 0.0
    armed = False
    outside_travel = False
    previous_magnitude = 0.0
    print(f'Fixed contact boundary: {proxy.boundary:.4f} rad; full current at input '
          f'{proxy.boundary + args.max_current_ma / args.stiffness:.4f} rad (travel end {hi:.4f}).', flush=True)
    print('Space: feedback ON/OFF (starts OFF). Q/Esc: exit. Green sphere: contact proxy.', flush=True)
    mode_label = 'HARDWARE' if driver else 'PREVIEW / NO HARDWARE'
    print(f'Feedback current cap: {args.max_current_ma} mA; stiffness: {args.stiffness:g} mA/rad.', flush=True)
    print('HARDWARE: move ONLY index finger by hand; sliders do not command motors.' if driver else
          'PREVIEW ONLY: no real2sim/sim2real connection. Drag ONLY index_motor.\n'
          'For real finger input + contact feedback, restart with --hardware.', flush=True)
    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback,
                                     show_left_ui=True, show_right_ui=True) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = 1.05 * model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running() and not flags['quit']:
            started = time.monotonic()
            if last is not None and started - last > 0.15 and armed:
                raise SafetyError('Feedback loop stalled >150 ms; releasing. Restart demo.')
            dt = .008 if last is None else started - last
            last = started
            viewer.sync()
            if not viewer.is_running() or flags['quit']:
                break
            if driver:
                state = driver.read_telemetry()[motor.motor_id]
                # Hardware faults remain fatal. Outside calibrated travel we
                # keep torque enabled but command zero current until re-entry.
                check_state(state, motor, require_travel=False)
                within_travel = motor.min_position <= state.position_raw <= motor.max_position
                if armed and not within_travel:
                    driver.command_currents({motor.motor_id: 0})
                    wall.boundary = None
                    previous_magnitude = 0.0
                    if not outside_travel:
                        print(f'OUTSIDE TRAVEL: ID {motor.motor_id} raw={state.position_raw}; '
                              'torque remains ON, feedback current=0. Feedback resumes gradually '
                              'on return to calibrated contact region.', flush=True)
                outside_travel = not within_travel
                if armed and (not state.torque_enabled or driver.read_register(motor.motor_id, Register.BUS_WATCHDOG) == 255):
                    raise SafetyError('Torque lost or watchdog expired; releasing.')
                requested = gear * (state.position_rad + servo['offset'])
                if flags['enabled'] and not armed:
                    # Calibrated extension beyond the horizontal display stop
                    # is also a free-space start; feedback stays zero there.
                    if not within_travel or requested > lo + 0.05:
                        flags['enabled'] = False
                        print(f'Cannot arm at raw={state.position_raw}: stay inside '
                              f'[{motor.min_position}, {motor.max_position}] and return '
                              'near EF-horizontal or its extension side, then press Space.')
                        continue
                    driver.enable_torque()
                    driver.write_register(motor.motor_id, Register.BUS_WATCHDOG, 10)
                    armed = True
                elif not flags['enabled'] and armed:
                    driver.command_currents({motor.motor_id: 0})
                    failures = driver.disable_torque()
                    if failures:
                        raise SafetyError(f'Cannot release torque: {failures}')
                    armed = False
            else:
                requested = float(data.ctrl[aid])
            # The preview has a horizontal extension stop; physical calibrated
            # travel extends past it. Retreat there is free, not a hardware fault.
            feedback_enabled = (flags['enabled'] and lo <= requested <= hi
                                and (driver is None or within_travel))
            requested = float(np.clip(requested, lo, hi))
            with viewer.lock():
                data.ctrl[:] = base_ctrl
                data.ctrl[aid] = requested
                actual = proxy.render(data, requested)
                contact = requested >= proxy.boundary
                magnitude = wall.update(requested, proxy.boundary, feedback_enabled)
                magnitude = ramp_current(magnitude, previous_magnitude, dt)
                previous_magnitude = magnitude
                command = signed_current(magnitude, gear, motor.direction)
                model.geom_rgba[box] = [1, 0.15 if wall.boundary is not None else 0.55, 0.1, 0.7]
            if driver and armed:
                if time.monotonic() - started > 0.15:
                    raise SafetyError('Slow feedback cycle; releasing.')
                driver.command_currents({motor.motor_id: command})
            if started - last_print >= 0.5:
                measured = (f' measured={state.current_ma:+.0f}mA raw={state.position_raw} '
                            f'travel={"OK" if within_travel else ("OUTSIDE / CURRENT ZERO" if armed else "OUTSIDE / ARMING BLOCKED")}'
                            if driver else '')
                status = f'{"ON" if flags["enabled"] else "OFF"} contact={contact} wall={wall.boundary is not None}'
                print(f'{mode_label} {status} input={requested:.3f} sim={actual:.3f} '
                      f'boundary={proxy.boundary:.3f} penetration={max(0, requested-proxy.boundary):.3f}rad '
                      f'current={command:+d}mA{measured}', flush=True)
                viewer.set_texts((None, None, mode_label + '\nSpace: feedback ON/OFF; Q: exit',
                                  status + f'\nGoal current: {command:+d} mA'))
                last_print = started
            time.sleep(max(0, 0.008 - (time.monotonic() - started)))
        print('Viewer loop exiting; closing window.', flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware', action='store_true', help='Connect ONLY the configured index motor; temporarily use mode 0.')
    parser.add_argument('--config', type=Path, default=CONFIG_PATH)
    parser.add_argument('--device')
    parser.add_argument('--max-current-ma', type=int, default=DEFAULT_CURRENT_MA)
    parser.add_argument('--stiffness', type=float, default=DEFAULT_STIFFNESS, help='Virtual wall stiffness in mA/rad.')
    parser.add_argument('--wall-fraction', type=float, default=0.65)
    args = parser.parse_args(argv)
    if not 1 <= args.max_current_ma <= 70:
        parser.error('--max-current-ma must be 1..70.')
    if not math.isfinite(args.stiffness) or not 0 < args.stiffness <= 500:
        parser.error('--stiffness must be finite and in (0, 500].')
    if not 0.3 <= args.wall_fraction <= 0.9:
        parser.error('--wall-fraction must be in [0.3, 0.9].')
    config = load_config(args.config)
    if config.get('reference_pose') != 'ef_horizontal':
        parser.error('EF-horizontal calibration is required.')
    servo = next(s for s in config['servos'] if s['finger'] == 'index')
    motor = motor_configs({'servos': [servo]})[0]
    model, data, aid, gear, lo, hi = build_scene(servo, motor, args.wall_fraction)
    proxy = KinematicWall(model, data, aid, gear, lo, hi)
    if args.hardware:
        with open_driver([motor], args.device or config['device'], config['baudrate'], False) as driver:
            with current_session(driver, motor, args.max_current_ma):
                run(args, servo, motor, model, data, aid, gear, lo, hi, driver, proxy)
    else:
        run(args, servo, motor, model, data, aid, gear, lo, hi, proxy=proxy)


def cli():
    """Launch the demo with native crash diagnostics enabled."""
    # SIGSEGV cannot be caught as a Python exception. Keep thread stacks on disk
    # so a native viewer/GL crash can be distinguished from control-loop errors.
    crash_path = Path('/tmp') / f'teleglove-haptic-crash-{os.getpid()}.log'
    crash_log = crash_path.open('w')
    crash_log.write(f'MuJoCo {mujoco.__version__}; Python {sys.version}\n')
    crash_log.flush()
    faulthandler.enable(file=crash_log, all_threads=True)
    print(f'Native crash diagnostics: {crash_path}', flush=True)
    try:
        main()
    except BaseException:
        traceback.print_exc(file=crash_log)
        crash_log.flush()
        raise


if __name__ == '__main__':
    cli()
