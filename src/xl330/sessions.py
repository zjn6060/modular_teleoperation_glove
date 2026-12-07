"""Transactional XL330 current settings with verified restoration and torque-off exit."""

from __future__ import annotations

import logging
import math
import sys
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager

from .driver import XL330Driver
from .errors import SafetyError
from .models import MotorConfig
from .registers import CONTROL_STATE_REGISTERS, OperatingMode, Register

logger = logging.getLogger(__name__)


def check_position_modes(driver: XL330Driver) -> None:
    for motor_id in driver.motor_ids:
        mode = driver.read_register(motor_id, Register.OPERATING_MODE)
        if mode not in (OperatingMode.POSITION, OperatingMode.CURRENT_BASED_POSITION):
            raise SafetyError(f"ID {motor_id}: Position control requires mode 3 or 5 (got {mode}).")


@contextmanager
def temporary_current_limit(
    driver: XL330Driver,
    motor_id: int | None = None,
    current_ma: int | None = None,
    *,
    label: str = "CURRENT LIMIT",
) -> Iterator[None]:
    """Temporarily change one mode-5 motor's current cap, restoring it torque-off.

    Only raise Current Limit when necessary to allow the requested Goal Current.
    Other motors and all PID gains keep their existing settings.
    """
    if current_ma is None:
        yield
        return
    if motor_id not in driver.motor_ids:
        raise ValueError(f"ID {motor_id} is not a configured glove motor.")
    if type(current_ma) is not int or not 1 <= current_ma <= 1750:
        raise ValueError("Current limit must be an integer in 1..1750 mA.")
    if (
        driver.read_register(motor_id, Register.OPERATING_MODE)
        != OperatingMode.CURRENT_BASED_POSITION
    ):
        raise SafetyError(f"ID {motor_id}: temporary current limiting requires mode 5.")
    if driver.read_register(motor_id, Register.TORQUE_ENABLE):
        raise SafetyError(f"ID {motor_id}: disable torque before changing the current setting.")
    old_limit = driver.read_register(motor_id, Register.CURRENT_LIMIT)
    old_goal = driver.read_register(motor_id, Register.GOAL_CURRENT)
    test_limit = max(old_limit, current_ma)

    def write_verified(register, value):
        driver.write_register(motor_id, register, value)
        if driver.read_register(motor_id, register) != value:
            raise SafetyError(f"ID {motor_id}: {register.name} readback does not match {value}.")

    try:
        # The EEPROM limit must permit the new RAM goal before it is written.
        if test_limit != old_limit:
            write_verified(Register.CURRENT_LIMIT, test_limit)
        if current_ma != old_goal:
            write_verified(Register.GOAL_CURRENT, current_ma)
        logger.info(
            f"{label} ID {motor_id}: Goal Current {old_goal} -> {current_ma} mA; "
            f"Current Limit {old_limit} -> {test_limit} mA. PID gains unchanged. "
            "Settings will be restored on normal exit or Ctrl+C."
        )
        yield
    finally:
        active_error = sys.exc_info()[1]
        try:
            failures = driver.disable_torque()
            if failures:
                raise SafetyError(
                    "Cannot restore current settings until torque is off: " + "; ".join(failures)
                )
            # Restore the RAM goal first, before lowering the EEPROM ceiling.
            if driver.read_register(motor_id, Register.GOAL_CURRENT) != old_goal:
                write_verified(Register.GOAL_CURRENT, old_goal)
            if driver.read_register(motor_id, Register.CURRENT_LIMIT) != old_limit:
                write_verified(Register.CURRENT_LIMIT, old_limit)
            logger.info(
                f"{label} ID {motor_id}: restored Goal Current={old_goal} mA, "
                f"Current Limit={old_limit} mA; torque OFF."
            )
        except Exception as cleanup_error:
            if active_error is None:
                raise
            active_error.add_note(f"Current-limit restoration failed: {cleanup_error}")
            logger.error(f"Current-limit restoration failed: {cleanup_error}")


@contextmanager
def uniform_current_limit(driver: XL330Driver, current_ma: int) -> Iterator[None]:
    """Apply one temporary current cap to every configured mode-5 motor.

    Preflight all modes, release torque before EEPROM writes, and roll back
    already-configured motors if any later setup or viewer operation fails.
    """
    if type(current_ma) is not int or not 1 <= current_ma <= 1750:
        raise ValueError("Uniform current must be an integer in 1..1750 mA.")
    for motor_id in driver.motor_ids:
        if (
            driver.read_register(motor_id, Register.OPERATING_MODE)
            != OperatingMode.CURRENT_BASED_POSITION
        ):
            raise SafetyError(f"ID {motor_id}: uniform current limiting requires mode 5.")
    failures = driver.disable_torque()
    if failures:
        raise SafetyError(
            "Could not release torque before applying current limits: " + "; ".join(failures)
        )
    with ExitStack() as stack:
        for motor_id in driver.motor_ids:
            stack.enter_context(
                temporary_current_limit(driver, motor_id, current_ma, label="UNIFORM CURRENT")
            )
        logger.info(
            f"sim2real: all configured motors use {current_ma} mA in both directions. PID gains unchanged."
        )
        yield


@contextmanager
def current_control_session(driver: XL330Driver, motor: MotorConfig, cap: int) -> Iterator[None]:
    """Scope mode, current, and restoration to one motor on a shared bus; exit torque off."""
    if type(cap) is not int or not 1 <= cap <= 1750:
        raise ValueError("Current cap must be an integer in 1..1750 mA.")
    if motor.motor_id not in driver.motor_ids:
        raise ValueError("The selected motor is not configured on this driver.")
    mid = motor.motor_id

    def read(address: int, size: int) -> int:
        return driver.read_register(mid, Register(address))

    def write(a: int, s: int, value: int) -> None:
        driver.write_register(mid, Register(a), value)
        actual = read(a, s)
        if actual != value:
            raise SafetyError(
                f"ID {mid}: register {a} readback mismatch (expected={value}, actual={actual})."
            )

    mode = read(11, 1)
    if mode not in (0, 3, 5) or read(10, 1) != 0:
        raise SafetyError(
            "Current control requires mode 0/3/5 and Drive Mode 0; no settings changed."
        )
    watchdog = read(98, 1)
    if watchdog == 255:
        raise SafetyError("Clear the existing Bus Watchdog fault before starting.")
    saved = {(a, s): read(a, s) for a, s in CONTROL_STATE_REGISTERS}
    state = driver.read_telemetry()[mid]
    logger.info(
        f"Preflight ID {mid}: mode={mode}, torque={int(state.torque_enabled)}, "
        f"position={state.position_raw}, limits=[{motor.min_position}, {motor.max_position}], "
        f"EF-horizontal={motor.zero_position}, hardware_error=0x{state.hardware_error:02X}, "
        f"voltage={state.input_voltage_v:.1f}V, temperature={state.temperature_c:.0f}C. "
        "No register writes yet."
    )
    if state.hardware_error or not math.isfinite(state.position_rad):
        raise SafetyError(
            f"ID {mid}: hardware error=0x{state.hardware_error:02X} or invalid position before current control."
        )
    if not motor.min_position <= state.position_raw <= motor.max_position:
        logger.info(
            "Starting outside calibrated travel: feedback stays OFF; return manually before arming."
        )
    try:
        failures = driver.disable_torque((mid,))
        if failures or read(64, 1):
            raise SafetyError(f"Cannot disable torque: {failures}")
        write(98, 1, 0)
        driver.write_register(mid, Register.OPERATING_MODE, int(OperatingMode.CURRENT))
        write(38, 2, cap)
        write(102, 2, 0)
        yield
    finally:
        original_error = sys.exc_info()[1]
        restore_errors = []
        torque_off = False
        try:
            # No mode/EEPROM writes unless torque-off is confirmed.
            failures = driver.disable_torque((mid,))
            if failures or read(64, 1):
                raise SafetyError(f"Torque-off failed; manual power removal required: {failures}")
            torque_off = True
            write(98, 1, 0)
            write(102, 2, 0)
            write(11, 1, mode)
            # A failed individual restore must not skip later settings/watchdog.
            for (address, size), value in saved.items():
                try:
                    write(address, size, value)
                except Exception as exc:
                    restore_errors.append(str(exc))
            write(98, 1, watchdog)
        except Exception as exc:
            restore_errors.append(str(exc))
        if restore_errors:
            message = (
                "Restore incomplete; "
                + ("torque OFF confirmed. " if torque_off else "torque OFF NOT confirmed. ")
                + " | ".join(restore_errors)
            )
            logger.info(message)
            if original_error is not None:
                original_error.add_note(message)
            else:
                raise SafetyError(message)
        else:
            logger.info(
                "Original mode/current/gains/profiles restored; torque OFF. "
                "Previous Goal Position was not replayed; initialize a fresh position target before torque ON."
            )
