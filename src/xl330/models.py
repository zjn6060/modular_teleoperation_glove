"""Validated motor configuration and immutable state snapshots."""

from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Integral

from .errors import ConfigurationError, SafetyError
from .registers import MAX_POSITION, MIN_POSITION, TICKS_PER_REVOLUTION


@dataclass(frozen=True, slots=True)
class MotorConfig:
    """Mechanical and logical configuration for one motor."""

    motor_id: int
    name: str = ""
    zero_position: int = 2048
    direction: int = 1
    min_position: int = MIN_POSITION
    max_position: int = MAX_POSITION

    def __post_init__(self) -> None:
        for name in ("motor_id", "zero_position", "direction", "min_position", "max_position"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral):
                raise ConfigurationError(f"{name} must be an integer.")
        if not isinstance(self.name, str):
            raise ConfigurationError("Motor name must be a string.")
        if not 0 <= self.motor_id <= 252:
            raise ConfigurationError("Motor ID must be in the range 0..252.")
        if self.direction not in (-1, 1):
            raise ConfigurationError("Motor direction must be -1 or 1.")
        if not MIN_POSITION <= self.min_position <= self.max_position <= MAX_POSITION:
            raise ConfigurationError("Position limits must satisfy 0 <= min <= max <= 4095.")
        if not self.min_position <= self.zero_position <= self.max_position:
            raise ConfigurationError("Zero position must be inside the configured limits.")

    @property
    def label(self) -> str:
        return self.name or str(self.motor_id)

    def position_to_radians(self, position: int) -> float:
        delta = (int(position) - self.zero_position + 2048) % 4096 - 2048
        return self.direction * delta * 2.0 * math.pi / TICKS_PER_REVOLUTION

    def radians_to_position(self, angle: float, *, clamp: bool = False) -> int:
        if not math.isfinite(angle):
            raise ConfigurationError("Target angle must be finite.")
        position = self.zero_position + round(
            self.direction * angle * TICKS_PER_REVOLUTION / (2.0 * math.pi)
        )
        if self.min_position <= position <= self.max_position:
            return position
        if clamp:
            return max(self.min_position, min(self.max_position, position))
        raise SafetyError(
            f"Motor {self.label}: target {position} ticks is outside "
            f"[{self.min_position}, {self.max_position}]."
        )


@dataclass(frozen=True, slots=True)
class MotorState:
    motor_id: int
    position: int
    angle: float
    hardware_error: int


@dataclass(frozen=True, slots=True)
class MotorTelemetry:
    motor_id: int
    position_raw: int
    position_rad: float
    velocity_raw: int
    velocity_rpm: float
    current_raw: int
    current_ma: float
    estimated_torque_nm: float | None
    pwm_raw: int
    pwm_percent: float
    input_voltage_v: float
    temperature_c: float
    moving: bool
    torque_enabled: bool
    hardware_error: int
