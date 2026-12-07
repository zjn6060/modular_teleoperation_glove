"""XL330 control-table definitions, register widths, and conversion constants."""

from enum import IntEnum


class OperatingMode(IntEnum):
    CURRENT = 0
    VELOCITY = 1
    POSITION = 3
    EXTENDED_POSITION = 4
    CURRENT_BASED_POSITION = 5
    PWM = 16


class Register(IntEnum):
    GOAL_VELOCITY = 104
    FEEDFORWARD_FIRST_GAIN = 90
    FEEDFORWARD_SECOND_GAIN = 88
    VELOCITY_P_GAIN = 78
    VELOCITY_I_GAIN = 76
    PWM_LIMIT = 36
    MODEL_NUMBER = 0
    FIRMWARE_VERSION = 6
    DRIVE_MODE = 10
    OPERATING_MODE = 11
    CURRENT_LIMIT = 38
    TORQUE_ENABLE = 64
    LED = 65
    HARDWARE_ERROR = 70
    POSITION_D_GAIN = 80
    POSITION_I_GAIN = 82
    POSITION_P_GAIN = 84
    BUS_WATCHDOG = 98
    GOAL_PWM = 100
    GOAL_CURRENT = 102
    PROFILE_ACCELERATION = 108
    PROFILE_VELOCITY = 112
    GOAL_POSITION = 116
    MOVING = 122
    PRESENT_PWM = 124
    PRESENT_CURRENT = 126
    PRESENT_VELOCITY = 128
    PRESENT_POSITION = 132
    PRESENT_INPUT_VOLTAGE = 144
    PRESENT_TEMPERATURE = 146


REGISTER_SIZE = {
    Register.GOAL_VELOCITY: 4,
    Register.FEEDFORWARD_FIRST_GAIN: 2,
    Register.FEEDFORWARD_SECOND_GAIN: 2,
    Register.VELOCITY_P_GAIN: 2,
    Register.VELOCITY_I_GAIN: 2,
    Register.PWM_LIMIT: 2,
    Register.MODEL_NUMBER: 2,
    Register.FIRMWARE_VERSION: 1,
    Register.DRIVE_MODE: 1,
    Register.OPERATING_MODE: 1,
    Register.CURRENT_LIMIT: 2,
    Register.TORQUE_ENABLE: 1,
    Register.LED: 1,
    Register.HARDWARE_ERROR: 1,
    Register.POSITION_D_GAIN: 2,
    Register.POSITION_I_GAIN: 2,
    Register.POSITION_P_GAIN: 2,
    Register.BUS_WATCHDOG: 1,
    Register.GOAL_PWM: 2,
    Register.GOAL_CURRENT: 2,
    Register.PROFILE_ACCELERATION: 4,
    Register.PROFILE_VELOCITY: 4,
    Register.GOAL_POSITION: 4,
    Register.MOVING: 1,
    Register.PRESENT_PWM: 2,
    Register.PRESENT_CURRENT: 2,
    Register.PRESENT_VELOCITY: 4,
    Register.PRESENT_POSITION: 4,
    Register.PRESENT_INPUT_VOLTAGE: 2,
    Register.PRESENT_TEMPERATURE: 1,
}

TICKS_PER_REVOLUTION = 4096
MIN_POSITION = 0
MAX_POSITION = TICKS_PER_REVOLUTION - 1
XL330_MODEL_NUMBERS = frozenset((1190, 1200))
SUPPORTED_MODES = frozenset(
    (OperatingMode.CURRENT, OperatingMode.POSITION, OperatingMode.CURRENT_BASED_POSITION)
)

# Approximate slopes derived from the 5 V stall ratings in the ROBOTIS
# e-manual. XL330 current feedback measures input current, not phase current,
# so these values are useful for trends only and are not calibrated torque.
TORQUE_CONSTANT_NM_PER_AMP = {
    1190: 0.215 / 1.47,  # XL330-M077
    1200: 0.520 / 1.47,  # XL330-M288
}


# Tuning state changed by current-mode sessions; never include GOAL_POSITION.
CONTROL_STATE_REGISTERS = tuple(
    (register, REGISTER_SIZE[register])
    for register in (
        Register.PWM_LIMIT,
        Register.CURRENT_LIMIT,
        Register.VELOCITY_I_GAIN,
        Register.VELOCITY_P_GAIN,
        Register.POSITION_D_GAIN,
        Register.POSITION_I_GAIN,
        Register.POSITION_P_GAIN,
        Register.FEEDFORWARD_SECOND_GAIN,
        Register.FEEDFORWARD_FIRST_GAIN,
        Register.GOAL_PWM,
        Register.GOAL_CURRENT,
        Register.GOAL_VELOCITY,
        Register.PROFILE_ACCELERATION,
        Register.PROFILE_VELOCITY,
    )
)
