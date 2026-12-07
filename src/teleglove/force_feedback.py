"""Reusable current-feedback controller for a calibrated glove joint."""

from __future__ import annotations

import math
from dataclasses import dataclass

from xl330 import MotorConfig, MotorTelemetry, OperatingMode, Register, SafetyError, XL330Driver

from .feedback import FeedbackLaw, VirtualWall, check_state, ramp_current, signed_current


@dataclass(frozen=True, slots=True)
class FeedbackOptions:
    max_current_ma: int = 70
    slew_ma_per_second: float = 200.0
    max_dt: float = 0.05
    max_cycle_time: float = 0.15
    arm_margin: float = 0.05
    watchdog_ticks: int = 10

    def __post_init__(self) -> None:
        if type(self.max_current_ma) is not int or not 1 <= self.max_current_ma <= 1750:
            raise ValueError("Feedback current cap must be integer milliamps in 1..1750.")
        for name in ("slew_ma_per_second", "max_dt", "max_cycle_time", "arm_margin"):
            if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive.")
        if type(self.watchdog_ticks) is not int or not 1 <= self.watchdog_ticks <= 127:
            raise ValueError("Watchdog must be 1..127 increments of 20 ms.")


@dataclass(frozen=True, slots=True)
class FeedbackOutput:
    requested: float
    current_ma: int
    enabled: bool
    armed: bool
    within_travel: bool
    arming_blocked: bool = False
    motor_id: int | None = None


class ForceFeedbackController:
    """Apply a replaceable feedback law without depending on simulation or UI.

    Requested angles use the application's increasing-contact convention. The
    direction sign maps them to motor current. The owner opens the driver in a
    current_control_session first. A bounded current is a motor command, not a
    calibrated force estimate. Use prepare/send when an integration must validate
    its rendered geometry before sending; update combines those operations.
    """

    def __init__(
        self,
        driver: XL330Driver,
        motor: MotorConfig,
        *,
        boundary: float,
        lower: float,
        upper: float,
        gear: float = 1,
        law: FeedbackLaw | None = None,
        options: FeedbackOptions | None = None,
    ) -> None:
        self.driver, self.motor = driver, motor
        self.options = options or FeedbackOptions()
        self.law = law or VirtualWall(max_current=self.options.max_current_ma)
        if (
            not all(math.isfinite(v) for v in (boundary, lower, upper))
            or not lower <= boundary <= upper
            or lower >= upper
        ):
            raise ValueError("Feedback boundary must lie inside a finite motion interval.")
        if gear not in (-1, 1) or motor.motor_id not in driver.motor_ids:
            raise ValueError("Configure a signed unit direction and a motor present on the driver.")
        self.boundary, self.lower, self.upper, self.gear = boundary, lower, upper, gear
        self.armed = False
        self._previous_magnitude = 0.0

    def prepare(
        self, state: MotorTelemetry, requested: float, enabled: bool, dt: float
    ) -> FeedbackOutput:
        """Validate state, manage torque transitions, and calculate bounded current."""
        try:
            return self._prepare(state, requested, enabled, dt)
        except BaseException as error:
            self._release_after_error(error)
            raise

    def _prepare(
        self, state: MotorTelemetry, requested: float, enabled: bool, dt: float
    ) -> FeedbackOutput:
        if (
            state.motor_id != self.motor.motor_id
            or not math.isfinite(requested)
            or not math.isfinite(dt)
            or dt < 0
        ):
            raise ValueError(
                "Feedback requires the configured motor, finite input, and nonnegative elapsed time."
            )
        if self.armed and dt > self.options.max_cycle_time:
            raise SafetyError("Feedback cycle stalled; releasing torque.")
        check_state(state, self.motor, require_travel=False)
        within = self.motor.min_position <= state.position_raw <= self.motor.max_position
        if self.armed and (
            not state.torque_enabled
            or self.driver.read_register(self.motor.motor_id, Register.BUS_WATCHDOG) == 255
        ):
            raise SafetyError("Torque lost or watchdog expired; releasing.")
        if enabled and not self.armed:
            if not within or requested > self.lower + self.options.arm_margin:
                self._previous_magnitude = 0.0
                return FeedbackOutput(
                    requested,
                    0,
                    False,
                    False,
                    within,
                    arming_blocked=True,
                    motor_id=self.motor.motor_id,
                )
            if (
                self.driver.read_register(self.motor.motor_id, Register.OPERATING_MODE)
                != OperatingMode.CURRENT
            ):
                raise SafetyError("Force feedback requires a current-control session in mode 0.")
            if self.options.max_current_ma > self.driver.read_register(
                self.motor.motor_id, Register.CURRENT_LIMIT
            ):
                raise SafetyError("Feedback cap exceeds the active motor current limit.")
            self.driver.enable_torque((self.motor.motor_id,))
            self.armed = True
            self.driver.write_register(
                self.motor.motor_id, Register.BUS_WATCHDOG, self.options.watchdog_ticks
            )
        elif not enabled and self.armed:
            self.stop()
        feedback_enabled = enabled and within and self.lower <= requested <= self.upper
        display_target = max(self.lower, min(self.upper, requested))
        magnitude = self.law.update(display_target, self.boundary, feedback_enabled)
        if not math.isfinite(magnitude) or magnitude < 0:
            raise ValueError("Feedback laws must return finite nonnegative milliamps.")
        magnitude = min(magnitude, self.options.max_current_ma) if feedback_enabled else 0.0
        magnitude = ramp_current(
            magnitude,
            self._previous_magnitude,
            dt,
            rate=self.options.slew_ma_per_second,
            max_dt=self.options.max_dt,
        )
        self._previous_magnitude = magnitude
        command = signed_current(magnitude, self.gear, self.motor.direction)
        return FeedbackOutput(
            display_target, command, enabled, self.armed, within, motor_id=self.motor.motor_id
        )

    def send(self, output: FeedbackOutput) -> None:
        """Write a prepared current only while this controller owns enabled torque."""
        try:
            if output.motor_id != self.motor.motor_id or type(output.current_ma) is not int:
                raise SafetyError("Feedback output belongs to another motor or has invalid units.")
            if abs(output.current_ma) > self.options.max_current_ma:
                raise SafetyError("Prepared current exceeds the configured feedback cap.")
            if self.armed:
                self.driver.command_currents({self.motor.motor_id: output.current_ma})
        except BaseException as error:
            self._release_after_error(error)
            raise

    def update(
        self, state: MotorTelemetry, requested: float, enabled: bool, dt: float
    ) -> FeedbackOutput:
        output = self.prepare(state, requested, enabled, dt)
        self.send(output)
        return output

    def stop(self) -> None:
        zero_error = None
        if self.armed:
            try:
                self.driver.command_currents({self.motor.motor_id: 0})
            except Exception as error:
                zero_error = error
            failures = self.driver.disable_torque((self.motor.motor_id,))
            if failures:
                raise SafetyError("Cannot release feedback torque: " + "; ".join(failures))
        self.armed = False
        self._previous_magnitude = 0.0
        if zero_error is not None:
            raise zero_error

    def _release_after_error(self, error: BaseException) -> None:
        try:
            self.stop()
        except Exception as cleanup_error:
            error.add_note(f"Feedback torque release failed: {cleanup_error}")
