"""Hardware facade exposing logical glove joints over the XL330 motor layer."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

from xl330 import ConfigurationError, RegisterBus, XL330Driver

from .config import CONFIG_PATH, GloveConfig, open_driver


class Glove:
    """A configured glove with injectable transport and explicit torque lifecycle.

    Joint angles are calibrated joint radians, independent of simulation gears.
    Current commands are signed motor milliamps.
    """

    def __init__(
        self, config: GloveConfig, *, bus: RegisterBus | None = None, simulate: bool = False
    ) -> None:
        if bus is not None and simulate:
            raise ConfigurationError("Supply either a transport or simulate=True.")
        self.config = config
        motors = [s.motor for s in config.servos]
        self.driver = (
            XL330Driver(bus, motors)
            if bus is not None
            else open_driver(motors, config.device, config.baudrate, simulate)
        )
        self._joints = {s.joint: s for s in config.servos}

    @classmethod
    def from_file(cls, path: str | Path = CONFIG_PATH, *, simulate: bool = False) -> Glove:
        return cls(GloveConfig.load(path), simulate=simulate)

    def __enter__(self) -> Glove:
        self.driver.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.driver.__exit__(exc_type, exc, traceback)

    def read_joint_angles(self) -> dict[str, float]:
        angles = self.driver.read_angles()
        return {s.joint: angles[s.motor.motor_id] + s.offset for s in self.config.servos}

    def command_joint_angles(self, targets: Mapping[str, float], *, clamp: bool = False) -> None:
        self._validate_joints(targets)
        self.driver.command_angles(
            {
                self._joints[joint].motor.motor_id: angle - self._joints[joint].offset
                for joint, angle in targets.items()
            },
            clamp=clamp,
        )

    def command_joint_currents(self, targets: Mapping[str, int]) -> None:
        self._validate_joints(targets)
        self.driver.command_currents(
            {self._joints[joint].motor.motor_id: current for joint, current in targets.items()}
        )

    def _validate_joints(self, targets: Mapping[str, object]) -> None:
        unknown = set(targets) - self._joints.keys()
        if unknown:
            raise ConfigurationError(f"Unknown glove joints: {sorted(unknown)}")
