#!/usr/bin/env python3
"""Single-index-finger virtual wall. Default is a hardware-free preview."""
from contextlib import contextmanager
import math
import sys
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from driver import OperatingMode, Register
from driver.errors import SafetyError
from simulation.teleglove.reference_pose import reset_reference_pose

from utils.paths import ASSET_DIR

HERE = ASSET_DIR / "teleglove" / "four_finger"
DEFAULT_CURRENT_MA = 70
DEFAULT_STIFFNESS = 500.0
# Persistent tuning and current settings reset/owned by this demo. Goal Position
# (116) is a stale motion command, not a tuning parameter: never replay it on exit.
# The position bridge initializes its own hold target before enabling torque.
RESTORE = ((36, 2), (38, 2), (76, 2), (78, 2), (80, 2), (82, 2),
           (84, 2), (88, 2), (90, 2), (100, 2), (102, 2), (104, 4),
           (108, 4), (112, 4))


def build_scene(servo, motor, wall_fraction=0.65):
    """Build an isolated scene; only the green proxy and orange box collide."""
    root = ET.parse(HERE / 'robot.xml').getroot()
    root.find('compiler').set('meshdir', str(HERE / 'assets'))
    for geom in root.iter('geom'):
        geom.set('contype', '0')
        geom.set('conaffinity', '0')
    root.find('option/flag').set('contact', 'enable')
    scene = ET.parse(HERE / 'scene.xml').getroot()
    root.append(scene.find('keyframe'))
    root.append(scene.find('visual'))
    body = root.find(".//body[@name='short_fgh']")
    ET.SubElement(body, 'geom', name='haptic_tip', type='sphere', size='0.004',
                  pos='0.018271096 0.016378935 -0.00125', mass='0',
                  contype='1', conaffinity='2', rgba='0.1 0.9 0.3 1', group='0')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    data = mujoco.MjData(model)
    reset_reference_pose(model, data)
    aid = model.actuator(servo['joint']).id
    gear = float(model.actuator_gear[aid, 0])
    if gear not in (-1, 1):
        raise SafetyError('Expected a unit signed actuator gear.')
    physical = sorted(gear * (motor.position_to_radians(p) + servo['offset'])
                      for p in (motor.min_position, motor.max_position))
    lo = max(float(model.actuator_ctrlrange[aid, 0]), physical[0])
    hi = min(float(model.actuator_ctrlrange[aid, 1]), physical[1])
    if hi - lo < 0.1:
        raise SafetyError('Insufficient calibrated flexion range.')
    data.ctrl[aid] = lo + wall_fraction * (hi - lo)
    for _ in range(2500):
        mujoco.mj_step(model, data)
    center = data.geom('haptic_tip').xpos.copy()
    ET.SubElement(root.find('worldbody'), 'geom', name='haptic_box', type='box',
                  pos=' '.join(map(str, center)), size='0.006 0.006 0.006',
                  contype='2', conaffinity='1', rgba='1 0.55 0.1 0.7', group='0')
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    model.actuator_ctrlrange[aid] = [lo, hi]
    data = mujoco.MjData(model)
    reset_reference_pose(model, data)
    if data.ncon:
        raise SafetyError('Box overlaps horizontal reference; increase --wall-fraction.')
    return model, data, aid, gear, lo, hi


class KinematicWall:
    """One-DOF geometric contact proxy for a fixed box, not force simulation.

    Solve the four passive index joints from the closed-link constraints. Locate
    the FIRST sphere/box surface intersection along flexion before hardware opens.
    Real input and preview ctrl remain unrestricted by this virtual wall; only the
    rendered pose is clamped. This avoids solver softness and discrete tunnelling.
    """
    def __init__(self, model, data, aid, gear, lo, hi):
        self.model, self.aid, self.gear = model, aid, gear
        self.lo, self.hi = lo, hi
        self.qadr = model.jnt_qposadr[model.actuator_trnid[aid, 0]]
        self.passive = [model.jnt_qposadr[model.joint(name).id]
                        for name in ('j3', 'j5', 'j6', 'j7')]
        self.work = mujoco.MjData(model)
        reset_reference_pose(model, self.work)
        self.reference = self.work.qpos.copy()
        self.tip, self.box = model.geom('haptic_tip').id, model.geom('haptic_box').id
        self.samples = [lo]
        self.poses = [self.pose(lo, self.reference)]
        if self.gap(self.poses[0]) <= 0:
            raise SafetyError('Virtual wall overlaps horizontal reference.')
        # A dense monotonic sweep brackets the first contact, not a far-side exit.
        for target in np.linspace(lo, hi, 161)[1:]:
            pose = self.pose(target, self.poses[-1])
            if self.gap(pose) <= 0:
                low, high = self.samples[-1], target
                safe_pose = self.poses[-1]
                for _ in range(18):
                    middle = (low + high) / 2
                    candidate = self.pose(middle, safe_pose)
                    if self.gap(candidate) > 1e-7:
                        low, safe_pose = middle, candidate
                    else:
                        high = middle
                self.boundary = low
                self.samples.append(low)
                self.poses.append(safe_pose)
                break
            self.samples.append(target)
            self.poses.append(pose)
        else:
            raise SafetyError('No geometric contact within calibrated travel; move the virtual box.')
        self.samples = np.asarray(self.samples)
        self.poses = np.asarray(self.poses)
        reset_reference_pose(model, data)

    def pose(self, target, seed):
        d, m = self.work, self.model
        d.qpos[:] = self.reference
        d.qpos[self.passive] = seed[self.passive]
        d.qpos[self.qadr] = target / self.gear
        d.qvel[:] = 0
        # All connect equality residuals come first in this model; contact and
        # limit residuals are deliberately excluded from the kinematic solve.
        count = m.neq * 3
        for _ in range(20):
            mujoco.mj_forward(m, d)
            error = d.efc_pos[:count].copy()
            if np.max(np.abs(error)) < 1e-9:
                return d.qpos.copy()
            jac = np.empty((count, len(self.passive)))
            for column, index in enumerate(self.passive):
                original = d.qpos[index]
                d.qpos[index] += 1e-6
                mujoco.mj_forward(m, d)
                jac[:, column] = (d.efc_pos[:count] - error) / 1e-6
                d.qpos[index] = original
            step = np.linalg.lstsq(jac, -error, rcond=None)[0]
            d.qpos[self.passive] += np.clip(step, -0.15, 0.15)
        raise SafetyError('Closed linkage kinematic solve failed; feedback unavailable.')

    def gap(self, pose):
        d, m = self.work, self.model
        d.qpos[:] = pose
        mujoco.mj_forward(m, d)
        local = d.geom_xmat[self.box].reshape(3, 3).T @ (d.geom_xpos[self.tip] - d.geom_xpos[self.box])
        delta = np.abs(local) - m.geom_size[self.box]
        return float(np.linalg.norm(np.maximum(delta, 0)) + min(np.max(delta), 0)
                     - m.geom_size[self.tip, 0])

    def render(self, data, requested):
        target = float(np.clip(requested, self.lo, self.boundary))
        if target >= self.boundary:
            pose = self.poses[-1]
        else:
            i = min(np.searchsorted(self.samples, target, side='right') - 1, len(self.samples) - 2)
            fraction = (target - self.samples[i]) / (self.samples[i + 1] - self.samples[i])
            seed = self.poses[i] + fraction * (self.poses[i + 1] - self.poses[i])
            pose = self.pose(target, seed)
        if self.gap(pose) < -1e-7:
            raise SafetyError('Virtual wall geometric penetration; releasing.')
        data.qpos[:] = pose
        data.qvel[:] = 0
        data.qacc_warmstart[:] = 0
        data.qfrc_applied[:] = 0
        data.xfrc_applied[:] = 0
        data.time += .008
        mujoco.mj_forward(self.model, data)
        return target


def ramp_current(target, previous, dt):
    """200 mA/s increase, immediate decrease/release; cap gaps at 50 ms."""
    return min(target, previous + 200.0 * min(max(dt, 0), .05))


class VirtualWall:
    def __init__(self, stiffness=DEFAULT_STIFFNESS, max_current=DEFAULT_CURRENT_MA):
        self.stiffness = stiffness
        self.max_current = max_current
        self.boundary = None

    def update(self, requested, boundary, enabled):
        self.boundary = boundary if enabled and requested > boundary else None
        return (min(self.max_current, self.stiffness * (requested - boundary))
                if self.boundary is not None else 0.0)


def signed_current(magnitude, gear, direction):
    # Flexion grows with ctrl = gear * (direction * raw_angle + offset).
    return int(round(-gear * direction * magnitude))


def check_state(state, motor, *, require_travel=True):
    problems = []
    if state.hardware_error:
        problems.append(f'hardware error=0x{state.hardware_error:02X}')
    if require_travel and not motor.min_position <= state.position_raw <= motor.max_position:
        problems.append(f'position={state.position_raw} outside calibrated '
                        f'[{motor.min_position}, {motor.max_position}] '
                        f'(EF-horizontal reference={motor.zero_position})')
    if problems:
        raise SafetyError(f'ID {motor.motor_id}: ' + '; '.join(problems) +
                          '. Feedback cannot continue; do not bypass calibration limits.')
    if not math.isfinite(state.position_rad):
        raise SafetyError('Invalid motor position.')


@contextmanager
def current_session(driver, motor, cap):
    """Only the selected motor is opened. Restore settings, never restore torque ON."""
    mid = motor.motor_id
    read = lambda a, s: driver.bus.read(mid, a, s)
    def write(a, s, value):
        driver.bus.write(mid, a, s, value)
        actual = read(a, s)
        if actual != value:
            raise SafetyError(f'ID {mid}: register {a} readback mismatch '
                              f'(expected={value}, actual={actual}).')
    mode = read(11, 1)
    if mode not in (0, 3, 5) or read(10, 1) != 0:
        raise SafetyError('Demo requires mode 0/3/5 and Drive Mode 0; no settings changed.')
    watchdog = read(98, 1)
    if watchdog == 255:
        raise SafetyError('Clear the existing Bus Watchdog fault before starting.')
    saved = {(a, s): read(a, s) for a, s in RESTORE}
    state = driver.read_telemetry()[mid]
    print(f'Preflight ID {mid}: mode={mode}, torque={int(state.torque_enabled)}, '
          f'position={state.position_raw}, limits=[{motor.min_position}, {motor.max_position}], '
          f'EF-horizontal={motor.zero_position}, hardware_error=0x{state.hardware_error:02X}, '
          f'voltage={state.input_voltage_v:.1f}V, temperature={state.temperature_c:.0f}C. '
          'No register writes yet.', flush=True)
    check_state(state, motor, require_travel=False)
    if not motor.min_position <= state.position_raw <= motor.max_position:
        print('Starting outside calibrated travel: feedback stays OFF; return manually before arming.', flush=True)
    try:
        failures = driver.disable_torque()
        if failures or read(64, 1):
            raise SafetyError(f'Cannot disable torque: {failures}')
        write(98, 1, 0)
        driver.set_operating_mode(OperatingMode.CURRENT)
        write(38, 2, cap)
        write(102, 2, 0)
        yield
    finally:
        original_error = sys.exc_info()[1]
        restore_errors = []
        torque_off = False
        try:
            # No mode/EEPROM writes unless torque-off is confirmed.
            failures = driver.disable_torque()
            if failures or read(64, 1):
                raise SafetyError(f'Torque-off failed; manual power removal required: {failures}')
            torque_off = True
            write(98, 1, 0)
            write(102, 2, 0)
            write(11, 1, mode)
            # A failed individual restore must not skip later settings/watchdog.
            for (address, size), value in saved.items():
                try:
                    write(address, size, value)
                except Exception as exc:
                    restore_errors.append(str(exc))
            write(98, 1, watchdog)
        except Exception as exc:
            restore_errors.append(str(exc))
        if restore_errors:
            message = ('Restore incomplete; ' + ('torque OFF confirmed. ' if torque_off else
                       'torque OFF NOT confirmed. ') + ' | '.join(restore_errors))
            print(message, file=sys.stderr, flush=True)
            if original_error is not None:
                original_error.add_note(message)
            else:
                raise SafetyError(message)
        else:
            print('Original mode/current/gains/profiles restored; torque OFF. '
                  'Previous Goal Position was not replayed; initialize a fresh position target before torque ON.', flush=True)
