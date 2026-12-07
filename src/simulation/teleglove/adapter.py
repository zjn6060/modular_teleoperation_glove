"""MuJoCo-to-glove coordinate adapter over the simulation-independent controller."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from simulation.model import ModelSpec
from teleglove import GloveConfig
from teleglove.controllers import ControlPhase, PositionController, PositionControlOptions
from xl330 import MotorConfig, SafetyError, XL330Driver
from xl330.registers import TICKS_PER_REVOLUTION

logger = logging.getLogger(__name__)
_DEFAULTS = PositionControlOptions()
MAX_SPEED = _DEFAULTS.max_speed
HOME_SPEED = _DEFAULTS.home_speed
HOME_TIMEOUT = _DEFAULTS.home_timeout
HOME_TOLERANCE_TICKS = _DEFAULTS.home_tolerance_ticks
MAX_DT = _DEFAULTS.max_dt
SIM2REAL_CURRENT_MA = 70
POSITION_TOLERANCE = 2 * 2 * math.pi / TICKS_PER_REVOLUTION


@dataclass(frozen=True, slots=True)
class ActuatorBinding:
    motor: MotorConfig
    actuator: int
    offset: float
    gear: float
    lower: float
    upper: float
    reference_control: float


class GloveSimulationBridge:
    """Bind calibrated motor coordinates to one MuJoCo model explicitly.

    No hardware sessions or viewer lifecycles are owned here. Callers open the
    driver and configure its current/mode session before binding this adapter.
    Binding sim2real starts the hardware controller; the owner's driver context
    releases torque on exit or exceptions.
    """

    def __init__(
        self,
        driver: XL330Driver,
        config: Mapping[str, Any] | GloveConfig,
        motors: Sequence[MotorConfig],
        mode: str,
        *,
        options: PositionControlOptions | None = None,
        diagnostics: bool = False,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        if mode not in ("real2sim", "sim2real"):
            raise ValueError(f"Unknown bridge mode: {mode}")
        self.driver, self.mode = driver, mode
        self.config = config.to_dict() if isinstance(config, GloveConfig) else config
        self.motors = tuple(motors)
        self.options = options or PositionControlOptions()
        self.diagnostics, self.clock = diagnostics, clock
        self.bindings: tuple[ActuatorBinding, ...] = ()
        self.controller: PositionController | None = None
        self.model = self.data = None
        self._next_report = 0.0
        if len(self.config["servos"]) != len(self.motors):
            raise ValueError("Each configured servo must have one motor configuration.")
        ids = [s["motor_id"] for s in self.config["servos"]]
        if ids != [m.motor_id for m in self.motors] or set(ids) != set(driver.motor_ids):
            raise ValueError("Servo mappings and motor configurations must agree.")
        joints = [s["joint"] for s in self.config["servos"]]
        if len(joints) != len(set(joints)):
            raise ValueError("Simulation joint bindings must be unique.")

    def __call__(self, model: mujoco.MjModel, data: mujoco.MjData) -> Callable[[], None]:
        return self.bind(model, data)

    def bind(self, model: mujoco.MjModel, data: mujoco.MjData) -> Callable[[], None]:
        if self.model is not None:
            raise RuntimeError(
                "A bridge instance can bind only one model; construct another adapter."
            )
        if self.mode == "sim2real":
            reference_pose = self.config.get("reference_pose")
            if not isinstance(reference_pose, str) or not reference_pose:
                raise SafetyError("A calibrated reference pose is required before sim2real.")
            try:
                ModelSpec(Path("<bound model>"), reference_pose).reset(model, data)
            except ValueError as error:
                raise SafetyError(
                    f"Calibration reference is missing from the model: {error}"
                ) from error
        bindings = []
        home, limits = {}, {}
        for servo, motor in zip(self.config["servos"], self.motors, strict=True):
            actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, servo["joint"])
            if actuator < 0:
                raise ValueError(f"Actuator {servo['joint']} is not in the model.")
            gear = float(model.actuator_gear[actuator, 0])
            if gear not in (-1.0, 1.0):
                raise ValueError(f"Actuator {servo['joint']} must have joint gear +1 or -1.")
            offset = float(servo.get("offset", 0.0))
            if not math.isfinite(offset):
                raise ValueError("Simulation joint offsets must be finite.")
            controls = sorted(
                gear * (motor.position_to_radians(p) + offset)
                for p in (motor.min_position, motor.max_position)
            )
            lower = max(float(model.actuator_ctrlrange[actuator, 0]), controls[0])
            upper = min(float(model.actuator_ctrlrange[actuator, 1]), controls[1])
            if lower >= upper:
                raise SafetyError(
                    f"ID {motor.motor_id}: calibration and model have no usable motion range."
                )
            reference = float(data.ctrl[actuator])
            angle = reference / gear - offset
            if self.mode == "sim2real" and (
                abs(angle) > POSITION_TOLERANCE or not lower - 1e-9 <= reference <= upper + 1e-9
            ):
                raise SafetyError(
                    f"ID {motor.motor_id}: reference does not match calibration; recalibrate."
                )
            bindings.append(ActuatorBinding(motor, actuator, offset, gear, lower, upper, reference))
            home[motor.motor_id] = angle
            limits[motor.motor_id] = tuple(sorted(c / gear - offset for c in (lower, upper)))
        # All bindings are validated before applying ranges or enabling hardware.
        for b in bindings:
            model.actuator_ctrlrange[b.actuator] = b.lower, b.upper
        self.model, self.data, self.bindings = model, data, tuple(bindings)
        if self.mode == "sim2real":
            self.controller = PositionController(
                self.driver, home, limits, options=self.options, clock=self.clock
            )
            self.controller.start()
        self._next_report = self.clock()
        return self.update

    def update(self) -> None:
        if self.data is None:
            raise RuntimeError("Bind a MuJoCo model before updating the bridge.")
        if self.mode == "real2sim":
            actual = self.driver.read_angles()
            for b in self.bindings:
                self.data.ctrl[b.actuator] = np.clip(
                    b.gear * (actual[b.motor.motor_id] + b.offset), b.lower, b.upper
                )
            return
        assert self.controller is not None
        was_homing = self.controller.phase == ControlPhase.HOMING
        if was_homing:
            for b in self.bindings:
                self.data.ctrl[b.actuator] = b.reference_control
        targets = {}
        for b in self.bindings:
            control = float(np.clip(self.data.ctrl[b.actuator], b.lower, b.upper))
            self.data.ctrl[b.actuator] = control
            targets[b.motor.motor_id] = control / b.gear - b.offset
        status = self.controller.update(targets)
        if was_homing and status.phase == ControlPhase.READY:
            logger.info("Reference reached. Sliders ready.")
        now = self.clock()
        if self.diagnostics and now >= self._next_report:
            for motor_id, state in self.driver.read_telemetry().items():
                if state.hardware_error:
                    raise SafetyError(f"ID {motor_id}: hardware error {state.hardware_error:#04x}.")
                logger.info(
                    "%s ID %s: target=%+.3f rad, actual=%+.3f rad, current=%+.0f mA, voltage=%.1f V, torque=%s",
                    status.phase.value,
                    motor_id,
                    status.targets[motor_id],
                    state.position_rad,
                    state.current_ma,
                    state.input_voltage_v,
                    "ON" if state.torque_enabled else "OFF",
                )
            self._next_report = now + 1.0


def make_bridge(
    driver: XL330Driver,
    config: Mapping[str, Any] | GloveConfig,
    motors: Sequence[MotorConfig],
    mode: str,
    *,
    max_speed: float = MAX_SPEED,
    home_speed: float = HOME_SPEED,
    home_timeout: float = HOME_TIMEOUT,
    home_tolerance_ticks: int = HOME_TOLERANCE_TICKS,
    diagnostics: bool = False,
    clock: Callable[[], float] | None = None,
) -> GloveSimulationBridge:
    """Construct an adapter callback for the interactive viewer's hook interface."""
    options = PositionControlOptions(max_speed, home_speed, home_timeout, home_tolerance_ticks)
    return GloveSimulationBridge(
        driver,
        config,
        motors,
        mode,
        options=options,
        diagnostics=diagnostics,
        clock=clock or time.monotonic,
    )
