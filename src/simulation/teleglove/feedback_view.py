"""Read-only encoder-motion adapter for thumb-first MuJoCo previews."""

from __future__ import annotations

import logging
import math
import time

import mujoco
import numpy as np

from xl330 import SafetyError
from xl330.registers import TICKS_PER_REVOLUTION

from .model import FINGER_CONTROLS, FINGER_ORDER

logger = logging.getLogger(__name__)


class RelativeMotorFeedback:
    """Show encoder displacement from startup without reusing old calibration.

    The application opens the driver and disables/verifies torque first. This
    adapter only reads hardware; it never commands a motor or changes settings.
    """

    def __init__(self, driver, motors, *, rate=20.0, diagnostics=False, clock=time.monotonic):
        self.driver = driver
        self.motors = tuple(motors)
        if not 1 <= len(self.motors) <= 5:
            raise ValueError("Feedback preview requires 1–5 motors in thumb-first order.")
        if tuple(m.motor_id for m in self.motors) != driver.motor_ids:
            raise ValueError("Feedback motor order must match the driver's motor order.")
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError("Feedback rate must be finite and positive.")
        self.period, self.clock = 1.0 / rate, clock
        self.diagnostics = diagnostics
        self.bindings = []
        self.samples = {}
        self.clipped = set()

    def bind(self, model, data):
        if self.bindings:
            raise RuntimeError("Construct a new feedback adapter to bind another model.")
        self.model, self.data = model, data
        for finger, motor in zip(FINGER_ORDER, self.motors):
            name = "thumb_A" if finger == "thumb" else FINGER_CONTROLS[finger][1]
            actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if actuator < 0:
                raise ValueError(f"Model is missing actuator {name}.")
            gear = float(model.actuator_gear[actuator, 0])
            if gear not in (-1.0, 1.0):
                raise ValueError(f"Actuator {name} must have joint gear +1 or -1.")
            self.bindings.append((finger, motor, actuator, gear, float(data.ctrl[actuator])))
        self.reset()
        return self

    def _read(self):
        samples = self.driver.read_telemetry()
        for motor in self.motors:
            sample = samples[motor.motor_id]
            if sample.torque_enabled:
                raise SafetyError(f"ID {motor.motor_id}: torque became enabled; stopping feedback.")
            if sample.hardware_error:
                raise SafetyError(
                    f"ID {motor.motor_id}: hardware error {sample.hardware_error:#04x}."
                )
        return samples

    def reset(self):
        """Use the current physical pose as the preview's reference again."""
        self.samples = self._read()
        self.previous = {i: s.position_raw for i, s in self.samples.items()}
        self.displacement = dict.fromkeys(self.previous, 0)
        self.clipped.clear()
        self.next_read = self.clock() + self.period
        self.next_report = self.clock()

    def __call__(self):
        now = self.clock()
        if now >= self.next_read:
            self.samples = self._read()
            for motor in self.motors:
                i = motor.motor_id
                raw = self.samples[i].position_raw
                self.displacement[i] += (raw - self.previous[i] + 2048) % 4096 - 2048
                self.previous[i] = raw
            self.next_read = now + self.period
        self.clipped.clear()
        for _finger, motor, actuator, gear, reference in self.bindings:
            delta = motor.direction * self.displacement[motor.motor_id]
            requested = reference + gear * delta * 2 * math.pi / TICKS_PER_REVOLUTION
            control = float(np.clip(requested, *self.model.actuator_ctrlrange[actuator]))
            self.data.ctrl[actuator] = control
            if not math.isclose(requested, control, abs_tol=1e-9):
                self.clipped.add(motor.motor_id)
        if self.diagnostics and now >= self.next_report:
            logger.info("%s", self.status_text())
            self.next_report = now + 1.0

    def status_text(self):
        lines = [
            "REAL2SIM | torque OFF | relative motion",
            "Startup pose = model pose. Backspace: re-zero.",
        ]
        for finger, motor, *_ in self.bindings:
            sample = self.samples[motor.motor_id]
            angle = motor.direction * self.displacement[motor.motor_id] * 360 / 4096
            limit = " | model limit" if motor.motor_id in self.clipped else ""
            lines.append(
                f"{finger.title()} ID {motor.motor_id}: {angle:+.1f} deg | "
                f"encoder {sample.position_raw} | {sample.current_ma:+.0f} mA | "
                f"{sample.input_voltage_v:.1f} V{limit}"
            )
        return "\n".join(lines)
