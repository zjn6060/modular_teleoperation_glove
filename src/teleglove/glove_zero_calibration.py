"""Zero-position and travel calibration independent of user input and simulation."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace

from xl330 import ConfigurationError

from .config import GloveConfig


class ZeroCalibration:
    """Accumulate measured encoder travel around an explicitly captured zero.

    The application chooses the reference pose and offsets. This class never
    opens a bus, changes torque, prompts a user, or writes a file.
    """

    def __init__(
        self, config: GloveConfig, reference_pose: str, offsets: Mapping[str, float]
    ) -> None:
        self.config = config
        self.reference_pose = reference_pose
        self.offsets = dict(offsets)
        missing = {s.joint for s in config.servos} - self.offsets.keys()
        if missing:
            raise ConfigurationError(f"Missing reference offsets: {sorted(missing)}")
        self.zeros: dict[int, int] = {}
        self.low: dict[int, int] = {}
        self.high: dict[int, int] = {}

    def _positions(self, positions: Mapping[int, int]) -> dict[int, int]:
        expected = {s.motor.motor_id for s in self.config.servos}
        if set(positions) != expected:
            raise ConfigurationError(
                "Calibration samples must contain exactly the configured motor IDs."
            )
        if any(type(p) is not int or not 0 <= p <= 4095 for p in positions.values()):
            raise ConfigurationError("Calibration positions must be encoder ticks in 0..4095.")
        return dict(positions)

    def capture_zero(self, positions: Mapping[int, int]) -> None:
        self.zeros = self._positions(positions)
        self.low = dict.fromkeys(self.zeros, 0)
        self.high = dict.fromkeys(self.zeros, 0)

    def observe(self, positions: Mapping[int, int]) -> None:
        if not self.zeros:
            raise ConfigurationError("Capture the reference zero before recording travel.")
        for motor_id, position in self._positions(positions).items():
            delta = (position - self.zeros[motor_id] + 2048) % 4096 - 2048
            self.low[motor_id] = min(self.low[motor_id], delta)
            self.high[motor_id] = max(self.high[motor_id], delta)

    def result(self) -> GloveConfig:
        if not self.zeros:
            raise ConfigurationError("Calibration has no reference samples.")
        servos = []
        for servo in self.config.servos:
            motor_id = servo.motor.motor_id
            zero = self.zeros[motor_id]
            lo, hi = zero + self.low[motor_id], zero + self.high[motor_id]
            if lo == hi:
                raise ConfigurationError(f"{servo.finger}: no motion range was observed.")
            if lo < 0 or hi > 4095:
                raise ConfigurationError(
                    f"{servo.finger}: travel crosses the encoder wrap; remount the horn."
                )
            motor = replace(servo.motor, zero_position=zero, min_position=lo, max_position=hi)
            servos.append(replace(servo, motor=motor, offset=self.offsets[servo.joint]))
        return replace(self.config, servos=tuple(servos), reference_pose=self.reference_pose)
