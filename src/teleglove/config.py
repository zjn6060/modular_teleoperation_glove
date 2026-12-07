"""Validated, versioned glove configuration and atomic JSON persistence."""

from __future__ import annotations

import json
import math
import os
import tempfile
from collections.abc import Mapping
from dataclasses import dataclass, field
from numbers import Integral, Real
from pathlib import Path
from types import MappingProxyType
from typing import Any

from utils.paths import ASSET_DIR
from xl330 import ConfigurationError, DynamixelBus, MotorConfig, SimulatedBus, XL330Driver

CONFIG_PATH = ASSET_DIR / "config" / "servos.json"
DEFAULT_SERVOS = (
    ("index", 2, "index_motor"),
    ("middle", 3, "middle_motor"),
    ("ring", 4, "ring_motor"),
    ("little", 5, "little_motor"),
)


@dataclass(frozen=True, slots=True)
class ServoConfig:
    """One logical glove joint and its calibrated motor connection."""

    finger: str
    joint: str
    motor: MotorConfig
    offset: float = 0.0
    extensions: Mapping[str, Any] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        if not isinstance(self.motor, MotorConfig):
            raise ConfigurationError("Servo motor must be a MotorConfig.")
        if not isinstance(self.finger, str) or not self.finger.strip():
            raise ConfigurationError("A servo needs a nonempty finger name.")
        if not isinstance(self.joint, str) or not self.joint.strip():
            raise ConfigurationError("A servo needs a nonempty joint name.")
        if (
            isinstance(self.offset, bool)
            or not isinstance(self.offset, Real)
            or not math.isfinite(self.offset)
        ):
            raise ConfigurationError("Joint offset must be a finite angle in radians.")
        object.__setattr__(self, "extensions", MappingProxyType(dict(self.extensions)))

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> ServoConfig:
        try:
            known = {
                "finger",
                "joint",
                "name",
                "motor_id",
                "zero_position",
                "direction",
                "min_position",
                "max_position",
                "offset",
            }
            return cls(
                finger=value["finger"],
                joint=value["joint"],
                motor=MotorConfig(
                    motor_id=value["motor_id"],
                    name=value.get("name", value["joint"]),
                    zero_position=value.get("zero_position", 2048),
                    direction=value.get("direction", 1),
                    min_position=value.get("min_position", 0),
                    max_position=value.get("max_position", 4095),
                ),
                offset=value.get("offset", 0.0),
                extensions={k: v for k, v in value.items() if k not in known},
            )
        except (KeyError, TypeError) as error:
            raise ConfigurationError(f"Invalid servo configuration: {error}") from error

    def to_dict(self) -> dict[str, Any]:
        return {
            **self.extensions,
            "finger": self.finger,
            "joint": self.joint,
            "motor_id": self.motor.motor_id,
            "name": self.motor.name,
            "zero_position": self.motor.zero_position,
            "direction": self.motor.direction,
            "min_position": self.motor.min_position,
            "max_position": self.motor.max_position,
            "offset": self.offset,
        }


@dataclass(frozen=True, slots=True)
class GloveConfig:
    """Hardware configuration independent of MuJoCo, UI, and control loops."""

    servos: tuple[ServoConfig, ...]
    device: str = "/dev/ttyUSB0"
    baudrate: int = 1_000_000
    reference_pose: str | None = None
    schema_version: int = 1
    extensions: Mapping[str, Any] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "servos", tuple(self.servos))
        if not self.servos or not all(isinstance(s, ServoConfig) for s in self.servos):
            raise ConfigurationError("Configure at least one ServoConfig.")
        if not isinstance(self.device, str) or not self.device.strip():
            raise ConfigurationError("Serial device must be a nonempty path.")
        if (
            isinstance(self.baudrate, bool)
            or not isinstance(self.baudrate, Integral)
            or self.baudrate <= 0
        ):
            raise ConfigurationError("Baud rate must be a positive integer.")
        if type(self.schema_version) is not int or self.schema_version != 1:
            raise ConfigurationError("Unsupported glove configuration schema version.")
        if self.reference_pose is not None and (
            not isinstance(self.reference_pose, str) or not self.reference_pose
        ):
            raise ConfigurationError("Reference pose must be a nonempty name or null.")
        for label, values in (
            ("motor IDs", [s.motor.motor_id for s in self.servos]),
            ("joint names", [s.joint for s in self.servos]),
        ):
            if len(values) != len(set(values)):
                raise ConfigurationError(f"Glove {label} must be unique.")
        object.__setattr__(self, "extensions", MappingProxyType(dict(self.extensions)))

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> GloveConfig:
        if not isinstance(value, Mapping):
            raise ConfigurationError("Glove configuration must be a JSON object.")
        try:
            known = {"servos", "device", "baudrate", "reference_pose", "schema_version"}
            return cls(
                servos=tuple(ServoConfig.from_mapping(s) for s in value["servos"]),
                device=value.get("device", "/dev/ttyUSB0"),
                baudrate=value.get("baudrate", 1_000_000),
                reference_pose=value.get("reference_pose"),
                schema_version=value.get("schema_version", 1),
                extensions={k: v for k, v in value.items() if k not in known},
            )
        except (KeyError, TypeError) as error:
            raise ConfigurationError(f"Invalid glove configuration: {error}") from error

    def to_dict(self) -> dict[str, Any]:
        return {
            **self.extensions,
            "schema_version": self.schema_version,
            "device": self.device,
            "baudrate": self.baudrate,
            "reference_pose": self.reference_pose,
            "servos": [s.to_dict() for s in self.servos],
        }

    @classmethod
    def load(cls, path: str | Path = CONFIG_PATH) -> GloveConfig:
        path = Path(path)
        try:
            return cls.from_mapping(json.loads(path.read_text()))
        except (OSError, ValueError) as error:
            raise ConfigurationError(f"Cannot load glove configuration {path}: {error}") from error

    def save(self, path: str | Path = CONFIG_PATH) -> None:
        """Replace a configuration atomically; failed writes keep the old file."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w", dir=path.parent, encoding="utf-8", delete=False
            ) as handle:
                temporary = Path(handle.name)
                json.dump(self.to_dict(), handle, indent=2, ensure_ascii=False, allow_nan=False)
                handle.write("\n")
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temporary, path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)


def load_config(path: str | Path = CONFIG_PATH) -> dict[str, Any]:
    """Return the validated JSON representation for experiment programs."""
    return GloveConfig.load(path).to_dict()


def save_config(config: Mapping[str, Any] | GloveConfig, path: str | Path = CONFIG_PATH) -> None:
    parsed = config if isinstance(config, GloveConfig) else GloveConfig.from_mapping(config)
    parsed.save(path)


def motor_configs(config: Mapping[str, Any] | GloveConfig) -> list[MotorConfig]:
    parsed = config if isinstance(config, GloveConfig) else GloveConfig.from_mapping(config)
    return [s.motor for s in parsed.servos]


def open_driver(motors: list[MotorConfig], device: str, baud: int, simulate: bool) -> XL330Driver:
    """Construct an unopened driver; torque and settings remain caller-owned."""
    bus = (
        SimulatedBus(
            (m.motor_id for m in motors),
            initial_positions={m.motor_id: m.zero_position for m in motors},
        )
        if simulate
        else DynamixelBus(device, baud)
    )
    return XL330Driver(bus, motors)
