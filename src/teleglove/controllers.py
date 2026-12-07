"""Hardware position control with explicit homing state and bounded target slew."""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from enum import Enum

from xl330 import OperatingMode, Register, SafetyError, XL330Driver
from xl330.registers import TICKS_PER_REVOLUTION

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class PositionControlOptions:
    max_speed: float = 6.0
    home_speed: float = 0.3
    home_timeout: float = 15.0
    home_tolerance_ticks: int = 13
    stable_time: float = 0.2
    max_dt: float = 0.05

    def __post_init__(self) -> None:
        for name in ("max_speed", "home_speed", "home_timeout", "stable_time", "max_dt"):
            value = getattr(self, name)
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive.")
        if type(self.home_tolerance_ticks) is not int or self.home_tolerance_ticks < 1:
            raise ValueError("home_tolerance_ticks must be a positive integer.")


class ControlPhase(str, Enum):
    IDLE = "IDLE"
    HOMING = "HOMING"
    READY = "READY"
    FAULT = "FAULT"
    STOPPED = "STOPPED"


@dataclass(frozen=True, slots=True)
class PositionStatus:
    phase: ControlPhase
    targets: Mapping[int, float]
    elapsed: float


class PositionController:
    """Home configured motors, then follow targets without any simulation dependency.

    The application owns the driver's context and its torque/current session.
    Exceptions stop the controller and propagate to that context for cleanup.
    Call update at the application's control rate using a monotonic clock.
    """

    def __init__(
        self,
        driver: XL330Driver,
        home: Mapping[int, float],
        limits: Mapping[int, tuple[float, float]],
        *,
        options: PositionControlOptions | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self.driver = driver
        self.home = dict(home)
        self.limits = dict(limits)
        self.options = options or PositionControlOptions()
        self.clock = clock
        self.phase = ControlPhase.IDLE
        self.last: dict[int, float] = {}
        self.started = self.previous = 0.0
        self.stable_since: float | None = None
        self._next_report = 0.0
        if (
            not self.home
            or set(self.home) != set(driver.motor_ids)
            or set(self.limits) != set(self.home)
        ):
            raise ValueError("Home targets and limits must match the configured motors.")
        for motor_id, target in self.home.items():
            lo, hi = self.limits[motor_id]
            if (
                not all(math.isfinite(v) for v in (target, lo, hi))
                or not lo <= target <= hi
                or lo >= hi
            ):
                raise ValueError(f"Invalid home target or range for motor {motor_id}.")

    def start(self) -> None:
        if self.phase != ControlPhase.IDLE:
            raise SafetyError("Position controller has already been started.")
        for motor_id in self.driver.motor_ids:
            mode = self.driver.read_register(motor_id, Register.OPERATING_MODE)
            if mode not in (OperatingMode.POSITION, OperatingMode.CURRENT_BASED_POSITION):
                raise SafetyError(f"ID {motor_id}: position control requires mode 3 or 5.")
        now = self.clock()
        if not math.isfinite(now):
            raise ValueError("Control clock must be finite.")
        holds = self.driver.enable_torque()
        self.last = {
            m.motor_id: m.position_to_radians(holds[m.motor_id]) for m in self.driver.motors
        }
        self.started = self.previous = now
        self._next_report = self.started
        self.phase = ControlPhase.HOMING

    def update(self, targets: Mapping[int, float]) -> PositionStatus:
        if self.phase not in (ControlPhase.HOMING, ControlPhase.READY):
            raise SafetyError(f"Cannot update a controller in phase {self.phase.value}.")
        try:
            return self._update(targets)
        except BaseException as error:
            self.phase = ControlPhase.FAULT
            try:
                failures = self.driver.disable_torque()
                if failures:
                    error.add_note(
                        "Controller fault: torque release failed: " + "; ".join(failures)
                    )
            except Exception as cleanup_error:
                error.add_note(f"Controller fault: torque release failed: {cleanup_error}")
            raise

    def stop(self) -> None:
        """Explicitly release torque; a stopped controller needs a new instance."""
        failures = self.driver.disable_torque() if self.driver.is_open else []
        self.phase = ControlPhase.FAULT if failures else ControlPhase.STOPPED
        if failures:
            raise SafetyError("Cannot stop controller: " + "; ".join(failures))

    def _update(self, targets: Mapping[int, float]) -> PositionStatus:
        if set(targets) != set(self.home) or not all(math.isfinite(v) for v in targets.values()):
            raise ValueError("Targets must contain a finite angle for every configured motor.")
        now = self.clock()
        if not math.isfinite(now) or now < self.previous:
            raise SafetyError("Control clock must be finite and monotonic.")
        dt = min(now - self.previous, self.options.max_dt)
        self.previous = now
        actual = self.driver.read_angles()
        if self.phase == ControlPhase.HOMING:
            tolerance = self.options.home_tolerance_ticks * 2 * math.pi / TICKS_PER_REVOLUTION
            arrived = all(abs(actual[i] - self.home[i]) <= tolerance + 1e-12 for i in self.home)
            commanded_home = all(abs(self.last[i] - self.home[i]) < 1e-9 for i in self.home)
            if arrived and commanded_home:
                if self.stable_since is None:
                    self.stable_since = now
                if now - self.stable_since >= self.options.stable_time:
                    self.phase = ControlPhase.READY
                    logger.info(
                        "Reference position reached within +/- %s ticks.",
                        self.options.home_tolerance_ticks,
                    )
            else:
                self.stable_since = None
            if self.phase == ControlPhase.HOMING:
                errors = ", ".join(
                    f"ID {i}: {actual[i] - self.home[i]:+.3f} rad "
                    f"({round((actual[i] - self.home[i]) * TICKS_PER_REVOLUTION / (2 * math.pi)):+d} ticks)"
                    for i in self.home
                )
                if now - self.started >= self.options.home_timeout:
                    raise SafetyError(
                        f"Reference homing timed out ({errors}); sliders stayed locked. "
                        f"Arrival tolerance is +/-{self.options.home_tolerance_ticks} ticks."
                    )
                if now >= self._next_report:
                    logger.info(
                        "HOMING: sliders locked; arrival tolerance +/- %s ticks; %s",
                        self.options.home_tolerance_ticks,
                        errors,
                    )
                    self._next_report = now + 1.0
                targets = self.home
        speed = (
            min(self.options.home_speed, self.options.max_speed)
            if self.phase == ControlPhase.HOMING
            else self.options.max_speed
        )
        commands = {}
        for motor_id, target in targets.items():
            if self.phase == ControlPhase.READY:
                lo, hi = self.limits[motor_id]
                target = max(lo, min(hi, target))
            delta = max(-speed * dt, min(speed * dt, target - self.last[motor_id]))
            commands[motor_id] = self.last[motor_id] + delta
        self.driver.command_angles(commands, clamp=False)
        self.last.update(commands)
        return PositionStatus(self.phase, dict(commands), now - self.started)
