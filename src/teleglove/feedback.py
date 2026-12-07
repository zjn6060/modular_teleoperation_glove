"""Simulation-independent force-feedback laws, current slew, and state validation.

Feedback laws output motor-current magnitudes in milliamps; they do not represent
calibrated fingertip force. Alternative laws can implement the FeedbackLaw protocol.
"""

from __future__ import annotations

import math
from typing import Protocol

from xl330 import MotorConfig, MotorTelemetry, SafetyError

DEFAULT_CURRENT_MA = 70
DEFAULT_STIFFNESS = 500.0


class FeedbackLaw(Protocol):
    def update(self, requested: float, boundary: float, enabled: bool) -> float: ...


def ramp_current(
    target: float, previous: float, dt: float, *, rate: float = 200.0, max_dt: float = 0.05
) -> float:
    """200 mA/s increase, immediate decrease/release; cap gaps at 50 ms."""
    if (
        not all(math.isfinite(v) for v in (target, previous, dt, rate, max_dt))
        or rate <= 0
        or max_dt <= 0
    ):
        raise ValueError("Current slew parameters must be finite with positive rate and time cap.")
    return min(target, previous + rate * min(max(dt, 0), max_dt))


class VirtualWall:
    def __init__(
        self, stiffness: float = DEFAULT_STIFFNESS, max_current: float = DEFAULT_CURRENT_MA
    ) -> None:
        if (
            not math.isfinite(stiffness)
            or stiffness <= 0
            or not math.isfinite(max_current)
            or max_current <= 0
        ):
            raise ValueError("Wall stiffness and current cap must be finite and positive.")
        self.stiffness = stiffness
        self.max_current = max_current
        self.boundary = None

    def update(self, requested: float, boundary: float, enabled: bool) -> float:
        if not math.isfinite(requested) or not math.isfinite(boundary):
            raise ValueError("Feedback inputs must be finite angles.")
        self.boundary = boundary if enabled and requested > boundary else None
        return (
            min(self.max_current, self.stiffness * (requested - boundary))
            if self.boundary is not None
            else 0.0
        )


def signed_current(magnitude: float, gear: float, direction: int) -> int:
    if (
        not math.isfinite(magnitude)
        or magnitude < 0
        or gear not in (-1, 1)
        or direction not in (-1, 1)
    ):
        raise ValueError("Current magnitude must be finite/nonnegative and signs must be +/-1.")
    # Flexion grows with ctrl = gear * (direction * raw_angle + offset).
    return int(round(-gear * direction * magnitude))


def check_state(state: MotorTelemetry, motor: MotorConfig, *, require_travel: bool = True) -> None:
    problems = []
    if state.hardware_error:
        problems.append(f"hardware error=0x{state.hardware_error:02X}")
    if require_travel and not motor.min_position <= state.position_raw <= motor.max_position:
        problems.append(
            f"position={state.position_raw} outside calibrated "
            f"[{motor.min_position}, {motor.max_position}] "
            f"(EF-horizontal reference={motor.zero_position})"
        )
    if problems:
        raise SafetyError(
            f"ID {motor.motor_id}: "
            + "; ".join(problems)
            + ". Feedback cannot continue; do not bypass calibration limits."
        )
    if not math.isfinite(state.position_rad):
        raise SafetyError("Invalid motor position.")
