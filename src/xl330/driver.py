"""XL330 motor lifecycle, telemetry, and bounded position/current commands."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from numbers import Integral

from .bus import DynamixelBus, RegisterBus
from .errors import CommunicationError, ConfigurationError, SafetyError
from .models import MotorConfig, MotorState, MotorTelemetry
from .registers import (
    REGISTER_SIZE,
    SUPPORTED_MODES,
    TORQUE_CONSTANT_NM_PER_AMP,
    XL330_MODEL_NUMBERS,
    OperatingMode,
    Register,
)


def _decode_signed(value: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return int(value) - (1 << bits) if int(value) & sign else int(value)


class XL330Driver:
    """High-level controller for an arbitrary set of XL330 motors.

    Opening the driver is read-only. Motion must be enabled explicitly with
    :meth:`enable_torque`, which first commands every motor to hold its current
    position before enabling torque.
    """

    def __init__(
        self,
        bus: RegisterBus,
        motors: Iterable[MotorConfig],
        *,
        validate_model: bool = True,
    ) -> None:
        motor_tuple = tuple(motors)
        if not motor_tuple:
            raise ConfigurationError("At least one motor must be configured.")
        ids = [motor.motor_id for motor in motor_tuple]
        if len(ids) != len(set(ids)):
            raise ConfigurationError("Motor IDs must be unique.")
        names = [motor.name for motor in motor_tuple if motor.name]
        if len(names) != len(set(names)):
            raise ConfigurationError("Nonempty motor names must be unique.")
        self.bus = bus
        self.motors = motor_tuple
        self.validate_model = validate_model
        self._by_id = {motor.motor_id: motor for motor in motor_tuple}
        self._torque_enabled: set[int] = set()
        self._modes: dict[int, int] = {}
        self._model_numbers: dict[int, int] = {}
        self._is_open = False

    @classmethod
    def from_serial(
        cls,
        motors: Iterable[MotorConfig],
        *,
        device: str = "/dev/ttyUSB0",
        baudrate: int = 1_000_000,
        protocol_version: float = 2.0,
        validate_model: bool = True,
    ) -> XL330Driver:
        bus = DynamixelBus(device, baudrate, protocol_version)
        return cls(bus, motors, validate_model=validate_model)

    @property
    def is_open(self) -> bool:
        return self._is_open

    @property
    def motor_ids(self) -> tuple[int, ...]:
        return tuple(self._by_id)

    @property
    def model_numbers(self) -> dict[int, int]:
        return dict(self._model_numbers)

    def open(self) -> dict[int, int]:
        if self._is_open:
            return self.ping_all()
        self.bus.open()
        try:
            models = self.ping_all()
            if self.validate_model:
                wrong = {
                    motor_id: model
                    for motor_id, model in models.items()
                    if model not in XL330_MODEL_NUMBERS
                }
                if wrong:
                    details = ", ".join(f"ID {key}: model {value}" for key, value in wrong.items())
                    raise ConfigurationError(f"Expected XL330 motors; received {details}.")
        except Exception:
            self.bus.close()
            raise
        self._model_numbers = models
        self._is_open = True
        return models

    def close(self) -> list[str]:
        """Disable torque where enabled, close the port, and return cleanup errors."""
        failures: list[str] = []
        for motor_id in tuple(self._torque_enabled):
            try:
                self._write(motor_id, Register.TORQUE_ENABLE, 0)
            except Exception as exc:  # Continue trying every motor during cleanup.
                failures.append(str(exc))
        self._torque_enabled.clear()
        self._modes.clear()
        try:
            self.bus.close()
        except Exception as exc:
            failures.append(str(exc))
        self._is_open = False
        self._model_numbers = {}
        return failures

    def __enter__(self) -> XL330Driver:
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        failures = self.close()
        if failures:
            message = "Motor cleanup failed: " + "; ".join(failures)
            if exc is not None:
                exc.add_note(message)
            else:
                raise SafetyError(message)

    def _require_open(self) -> None:
        if not self._is_open:
            raise SafetyError("Open the driver before accessing motors.")

    def _config(self, motor_id: int) -> MotorConfig:
        try:
            return self._by_id[motor_id]
        except KeyError as exc:
            raise ConfigurationError(f"Motor ID {motor_id} is not configured.") from exc

    def _read(self, motor_id: int, register: Register) -> int:
        self._require_open()
        self._config(motor_id)
        return self.bus.read(motor_id, int(register), REGISTER_SIZE[register])

    def _write(self, motor_id: int, register: Register, value: int) -> None:
        self._require_open()
        self._config(motor_id)
        self.bus.write(motor_id, int(register), REGISTER_SIZE[register], value)

    def ping_all(self) -> dict[int, int]:
        if not self.bus.is_open:
            raise SafetyError("Open the bus before pinging motors.")
        return {motor_id: self.bus.ping(motor_id) for motor_id in self.motor_ids}

    def read_register(self, motor_id: int, register: Register) -> int:
        return self._read(motor_id, register)

    def write_register(self, motor_id: int, register: Register, value: int) -> None:
        """Write a model register explicitly; application code owns its safety."""
        self._write(motor_id, register, value)

    def read_positions(self) -> dict[int, int]:
        self._require_open()
        errors = self.bus.sync_read(
            self.motor_ids, int(Register.HARDWARE_ERROR), REGISTER_SIZE[Register.HARDWARE_ERROR]
        )
        failed = {motor_id: value for motor_id, value in errors.items() if value}
        if failed:
            details = ", ".join(f"ID {key}: {value:#04x}" for key, value in failed.items())
            raise CommunicationError(f"Hardware error status is nonzero ({details}).")
        return self.bus.sync_read(
            self.motor_ids, int(Register.PRESENT_POSITION), REGISTER_SIZE[Register.PRESENT_POSITION]
        )

    def read_angles(self) -> dict[int, float]:
        return {
            motor_id: self._by_id[motor_id].position_to_radians(position)
            for motor_id, position in self.read_positions().items()
        }

    def read_states(self) -> dict[int, MotorState]:
        self._require_open()
        errors = self.bus.sync_read(
            self.motor_ids, int(Register.HARDWARE_ERROR), REGISTER_SIZE[Register.HARDWARE_ERROR]
        )
        positions = self.bus.sync_read(
            self.motor_ids, int(Register.PRESENT_POSITION), REGISTER_SIZE[Register.PRESENT_POSITION]
        )
        return {
            motor_id: MotorState(
                motor_id=motor_id,
                position=positions[motor_id],
                angle=self._by_id[motor_id].position_to_radians(positions[motor_id]),
                hardware_error=errors[motor_id],
            )
            for motor_id in self.motor_ids
        }

    def read_telemetry(self) -> dict[int, MotorTelemetry]:
        """Read a synchronized feedback snapshot for all configured motors."""
        self._require_open()
        hardware_errors = self.bus.sync_read(
            self.motor_ids,
            int(Register.HARDWARE_ERROR),
            REGISTER_SIZE[Register.HARDWARE_ERROR],
        )
        torque_enabled = self.bus.sync_read(
            self.motor_ids,
            int(Register.TORQUE_ENABLE),
            REGISTER_SIZE[Register.TORQUE_ENABLE],
        )
        fields = {
            int(register): REGISTER_SIZE[register]
            for register in (
                Register.MOVING,
                Register.PRESENT_PWM,
                Register.PRESENT_CURRENT,
                Register.PRESENT_VELOCITY,
                Register.PRESENT_POSITION,
                Register.PRESENT_INPUT_VOLTAGE,
                Register.PRESENT_TEMPERATURE,
            )
        }
        feedback = self.bus.sync_read_block(
            self.motor_ids,
            int(Register.MOVING),
            int(Register.PRESENT_TEMPERATURE) - int(Register.MOVING) + 1,
            fields,
        )

        snapshots: dict[int, MotorTelemetry] = {}
        for motor_id in self.motor_ids:
            values = feedback[motor_id]
            position = _decode_signed(values[int(Register.PRESENT_POSITION)], 32)
            velocity = _decode_signed(values[int(Register.PRESENT_VELOCITY)], 32)
            current = _decode_signed(values[int(Register.PRESENT_CURRENT)], 16)
            pwm = _decode_signed(values[int(Register.PRESENT_PWM)], 16)
            torque_constant = TORQUE_CONSTANT_NM_PER_AMP.get(self._model_numbers.get(motor_id))
            snapshots[motor_id] = MotorTelemetry(
                motor_id=motor_id,
                position_raw=position,
                position_rad=self._by_id[motor_id].position_to_radians(position),
                velocity_raw=velocity,
                velocity_rpm=velocity * 0.229,
                current_raw=current,
                current_ma=float(current),
                estimated_torque_nm=(
                    current / 1000.0 * torque_constant if torque_constant is not None else None
                ),
                pwm_raw=pwm,
                pwm_percent=pwm * 0.113,
                input_voltage_v=values[int(Register.PRESENT_INPUT_VOLTAGE)] * 0.1,
                temperature_c=float(values[int(Register.PRESENT_TEMPERATURE)]),
                moving=bool(values[int(Register.MOVING)]),
                torque_enabled=bool(torque_enabled[motor_id]),
                hardware_error=hardware_errors[motor_id],
            )
        return snapshots

    def enable_torque(self, motor_ids: Iterable[int] | None = None) -> dict[int, int]:
        """Make torque-on harmless, then enable torque on the requested motors.

        Position-mode motors (3, 5) first hold their current positions;
        current-mode motors (0) first get a zero goal current. Returns the
        position holds.
        """
        self._require_open()
        ids = self._normalize_ids(motor_ids)
        modes = {motor_id: self._read(motor_id, Register.OPERATING_MODE) for motor_id in ids}
        invalid = {
            motor_id: mode for motor_id, mode in modes.items() if mode not in SUPPORTED_MODES
        }
        if invalid:
            details = ", ".join(f"ID {key}: mode {value}" for key, value in invalid.items())
            raise SafetyError(f"Torque requires mode 0, 3, or 5 ({details}).")

        current_ids = [motor_id for motor_id in ids if modes[motor_id] == OperatingMode.CURRENT]
        if current_ids:
            self.bus.sync_write(
                {motor_id: 0 for motor_id in current_ids},
                int(Register.GOAL_CURRENT),
                REGISTER_SIZE[Register.GOAL_CURRENT],
            )
        all_positions = self.read_positions()
        holds = {
            motor_id: all_positions[motor_id]
            for motor_id in ids
            if modes[motor_id] != OperatingMode.CURRENT
        }
        outside_limits = {
            motor_id: position
            for motor_id, position in holds.items()
            if not self._by_id[motor_id].min_position
            <= position
            <= self._by_id[motor_id].max_position
        }
        if outside_limits:
            details = ", ".join(
                f"ID {motor_id}: {position}" for motor_id, position in outside_limits.items()
            )
            raise SafetyError(f"Current positions are outside configured limits ({details}).")
        self.bus.sync_write(
            holds, int(Register.GOAL_POSITION), REGISTER_SIZE[Register.GOAL_POSITION]
        )
        self._modes.update(modes)
        enabled_now: list[int] = []
        try:
            for motor_id in ids:
                enabled_now.append(motor_id)
                self._torque_enabled.add(motor_id)
                self._write(motor_id, Register.TORQUE_ENABLE, 1)
        except BaseException as error:
            for motor_id in enabled_now:
                try:
                    self._write(motor_id, Register.TORQUE_ENABLE, 0)
                    self._torque_enabled.discard(motor_id)
                except Exception as cleanup_error:
                    error.add_note(f"Could not release motor {motor_id}: {cleanup_error}")
            raise
        return holds

    def disable_torque(self, motor_ids: Iterable[int] | None = None) -> list[str]:
        self._require_open()
        ids = self._normalize_ids(motor_ids)
        failures: list[str] = []
        for motor_id in ids:
            try:
                self._write(motor_id, Register.TORQUE_ENABLE, 0)
                self._torque_enabled.discard(motor_id)
            except Exception as exc:
                failures.append(str(exc))
        return failures

    def command_positions(self, targets: Mapping[int, int]) -> None:
        self._require_open()
        normalized: dict[int, int] = {}
        for motor_id, position in targets.items():
            config = self._config(motor_id)
            if motor_id not in self._torque_enabled:
                raise SafetyError(f"Motor {config.label}: torque is not enabled by this driver.")
            if self._modes.get(motor_id) == OperatingMode.CURRENT:
                raise SafetyError(f"Motor {config.label}: position commands require mode 3 or 5.")
            if isinstance(position, bool) or not isinstance(position, Integral):
                raise ConfigurationError("Position commands must be integer encoder ticks.")
            position = int(position)
            if not config.min_position <= position <= config.max_position:
                raise SafetyError(
                    f"Motor {config.label}: target {position} is outside "
                    f"[{config.min_position}, {config.max_position}]."
                )
            normalized[motor_id] = position
        self.bus.sync_write(
            normalized, int(Register.GOAL_POSITION), REGISTER_SIZE[Register.GOAL_POSITION]
        )

    def command_angles(self, targets: Mapping[int, float], *, clamp: bool = False) -> None:
        positions = {
            motor_id: self._config(motor_id).radians_to_position(angle, clamp=clamp)
            for motor_id, angle in targets.items()
        }
        self.command_positions(positions)

    def command_currents(self, targets: Mapping[int, int]) -> None:
        """Write signed goal currents (about 1 mA per unit) to current-mode motors."""
        self._require_open()
        encoded: dict[int, int] = {}
        for motor_id, current in targets.items():
            config = self._config(motor_id)
            if motor_id not in self._torque_enabled:
                raise SafetyError(f"Motor {config.label}: torque is not enabled by this driver.")
            if self._modes.get(motor_id) != OperatingMode.CURRENT:
                raise SafetyError(f"Motor {config.label}: current commands require mode 0.")
            if isinstance(current, bool) or not isinstance(current, Integral):
                raise ConfigurationError("Current commands must be integer milliamps.")
            current = int(current)
            if not -32768 <= current <= 32767:
                raise ConfigurationError(
                    f"Motor {config.label}: current {current} is out of range."
                )
            encoded[motor_id] = current & 0xFFFF
        self.bus.sync_write(
            encoded, int(Register.GOAL_CURRENT), REGISTER_SIZE[Register.GOAL_CURRENT]
        )

    def set_operating_mode(self, mode: OperatingMode) -> None:
        """Write the EEPROM operating mode on every motor; torque must be off.

        Changing the mode can reset the control gains to that mode's defaults.
        """
        self._require_open()
        if mode not in SUPPORTED_MODES:
            raise ConfigurationError("This driver supports modes 0, 3, and 5.")
        enabled = {
            motor_id: value
            for motor_id, value in self.bus.sync_read(
                self.motor_ids, int(Register.TORQUE_ENABLE), REGISTER_SIZE[Register.TORQUE_ENABLE]
            ).items()
            if value
        }
        if enabled:
            ids = ", ".join(str(motor_id) for motor_id in enabled)
            raise SafetyError(f"Disable torque before changing the operating mode (ID {ids}).")
        for motor_id in self.motor_ids:
            self._write(motor_id, Register.OPERATING_MODE, int(mode))

    def configure_position_control(
        self,
        *,
        operating_mode: OperatingMode | None = None,
        current_limit: int | None = None,
        position_p_gain: int | None = None,
        position_d_gain: int | None = None,
        profile_velocity: int | None = None,
        profile_acceleration: int | None = None,
        watchdog: int | None = None,
    ) -> None:
        """Apply explicit position-control settings while torque is disabled.

        Operating mode and current limit are EEPROM-backed on XL330 motors.
        The method changes only values supplied by the caller.
        """
        self._require_open()
        torque_states = self.bus.sync_read(
            self.motor_ids, int(Register.TORQUE_ENABLE), REGISTER_SIZE[Register.TORQUE_ENABLE]
        )
        if self._torque_enabled or any(torque_states.values()):
            raise SafetyError("Disable torque before changing control settings.")
        if operating_mode not in (
            None,
            OperatingMode.POSITION,
            OperatingMode.CURRENT_BASED_POSITION,
        ):
            raise ConfigurationError("This driver supports position modes 3 and 5.")
        settings = (
            (Register.OPERATING_MODE, operating_mode),
            (Register.CURRENT_LIMIT, current_limit),
            (Register.POSITION_P_GAIN, position_p_gain),
            (Register.POSITION_D_GAIN, position_d_gain),
            (Register.PROFILE_VELOCITY, profile_velocity),
            (Register.PROFILE_ACCELERATION, profile_acceleration),
            (Register.BUS_WATCHDOG, watchdog),
        )
        # Validate the whole request before applying any of its settings.
        for register, value in settings:
            if value is None:
                continue
            if isinstance(value, bool) or not isinstance(value, Integral):
                raise ConfigurationError(f"{register.name} must be an integer.")
            if not 0 <= value < 1 << (8 * REGISTER_SIZE[register]):
                raise ConfigurationError(f"{register.name} does not fit its register width.")
            if int(value) < 0:
                raise ConfigurationError(f"{register.name} must be nonnegative.")
            if (
                register in (Register.POSITION_P_GAIN, Register.POSITION_D_GAIN)
                and int(value) > 16383
            ):
                raise ConfigurationError(
                    f"{register.name} must be in 0..16383 (raw register units)."
                )
        for register, value in settings:
            if value is None:
                continue
            for motor_id in self.motor_ids:
                self._write(motor_id, register, int(value))

    def _normalize_ids(self, motor_ids: Iterable[int] | None) -> tuple[int, ...]:
        ids = self.motor_ids if motor_ids is None else tuple(motor_ids)
        if not ids:
            raise ConfigurationError("At least one motor ID is required.")
        if len(ids) != len(set(ids)):
            raise ConfigurationError("Motor IDs must be unique.")
        for motor_id in ids:
            self._config(motor_id)
        return ids
