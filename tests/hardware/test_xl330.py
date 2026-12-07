import math

import pytest

from xl330 import (
    CommunicationError,
    ConfigurationError,
    MotorConfig,
    OperatingMode,
    SafetyError,
    SimulatedBus,
    XL330Driver,
)
from xl330.registers import Register


def make_driver(ids=(1, 2, 3)):
    motors = [
        MotorConfig(
            motor_id=motor_id,
            name=f"motor_{motor_id}",
            zero_position=2048,
            min_position=1800,
            max_position=2300,
        )
        for motor_id in ids
    ]
    bus = SimulatedBus(ids)
    return XL330Driver(bus, motors), bus


def test_motor_configuration_and_angle_conversion():
    motor = MotorConfig(7, zero_position=2048, direction=-1, min_position=1000, max_position=3000)
    position = motor.radians_to_position(math.pi / 2)
    assert position == 1024
    assert motor.position_to_radians(position) == pytest.approx(math.pi / 2)
    with pytest.raises(SafetyError):
        motor.radians_to_position(math.pi)
    assert motor.radians_to_position(math.pi, clamp=True) == 1000


def test_configuration_rejects_duplicate_ids():
    bus = SimulatedBus((1,))
    with pytest.raises(ConfigurationError):
        XL330Driver(bus, (MotorConfig(1), MotorConfig(1)))


def test_open_validates_every_motor_before_motion():
    driver, bus = make_driver()
    bus.model_numbers[2] = 999
    with pytest.raises(ConfigurationError):
        driver.open()
    assert not bus.is_open
    assert not any(
        address == Register.TORQUE_ENABLE and value == 1 for _, address, _, value in bus.writes
    )


def test_enable_holds_all_positions_before_enabling_torque():
    driver, bus = make_driver()
    driver.open()
    holds = driver.enable_torque()

    first_enable = next(
        index
        for index, (_, address, _, value) in enumerate(bus.writes)
        if address == Register.TORQUE_ENABLE and value == 1
    )
    goals_before_enable = {
        motor_id: value
        for motor_id, address, _, value in bus.writes[:first_enable]
        if address == Register.GOAL_POSITION
    }
    assert holds == {1: 2048, 2: 2048, 3: 2048}
    assert goals_before_enable == holds

    assert driver.close() == []
    assert all(
        bus.registers[motor_id][Register.TORQUE_ENABLE] == 0 for motor_id in driver.motor_ids
    )


def test_commands_require_enabled_torque_and_respect_limits():
    driver, bus = make_driver((1,))
    driver.open()
    with pytest.raises(SafetyError):
        driver.command_positions({1: 2050})

    driver.enable_torque()
    driver.command_angles({1: math.radians(5)})
    assert bus.registers[1][Register.GOAL_POSITION] == 2105
    with pytest.raises(SafetyError):
        driver.command_positions({1: 3000})
    driver.close()


def test_enable_rejects_current_position_outside_mechanical_limits():
    driver, bus = make_driver((1,))
    bus.registers[1][Register.PRESENT_POSITION] = 2500
    driver.open()
    with pytest.raises(SafetyError, match="outside configured limits"):
        driver.enable_torque()
    assert bus.registers[1][Register.TORQUE_ENABLE] == 0
    driver.close()


def test_hardware_error_stops_position_read():
    driver, bus = make_driver((1,))
    driver.open()
    bus.registers[1][Register.HARDWARE_ERROR] = 4
    with pytest.raises(CommunicationError, match="Hardware error"):
        driver.read_positions()
    driver.close()


def test_telemetry_converts_signed_values_and_physical_units():
    driver, bus = make_driver((1,))
    bus.registers[1].update(
        {
            Register.PRESENT_POSITION: 2100,
            Register.PRESENT_VELOCITY: (1 << 32) - 2,
            Register.PRESENT_CURRENT: (1 << 16) - 100,
            Register.PRESENT_PWM: 10,
            Register.PRESENT_INPUT_VOLTAGE: 49,
            Register.PRESENT_TEMPERATURE: 31,
            Register.MOVING: 1,
            Register.TORQUE_ENABLE: 1,
        }
    )
    driver.open()
    sample = driver.read_telemetry()[1]
    assert sample.position_raw == 2100
    assert sample.velocity_raw == -2
    assert sample.velocity_rpm == pytest.approx(-0.458)
    assert sample.current_ma == -100
    assert sample.estimated_torque_nm == pytest.approx(-0.052 / 1.47)
    assert sample.pwm_percent == pytest.approx(1.13)
    assert sample.input_voltage_v == pytest.approx(4.9)
    assert sample.temperature_c == 31
    assert sample.moving
    assert sample.torque_enabled
    driver.close()


def test_context_manager_closes_bus_after_exception():
    driver, bus = make_driver((1,))
    with pytest.raises(RuntimeError):
        with driver:
            driver.enable_torque()
            raise RuntimeError("application failed")
    assert not bus.is_open
    assert bus.registers[1][Register.TORQUE_ENABLE] == 0


def test_current_mode_zeroes_goal_current_before_torque_and_accepts_signed_currents():
    driver, bus = make_driver((1, 2))
    driver.open()
    driver.set_operating_mode(OperatingMode.CURRENT)
    assert all(bus.registers[motor_id][Register.OPERATING_MODE] == 0 for motor_id in (1, 2))
    bus.registers[1][Register.GOAL_CURRENT] = 50

    assert driver.enable_torque() == {}
    first_enable = next(
        index
        for index, (_, address, _, value) in enumerate(bus.writes)
        if address == Register.TORQUE_ENABLE and value == 1
    )
    zeroed = {
        motor_id
        for motor_id, address, _, value in bus.writes[:first_enable]
        if address == Register.GOAL_CURRENT and value == 0
    }
    assert zeroed == {1, 2}

    driver.command_currents({1: -15, 2: 10})
    assert bus.registers[1][Register.GOAL_CURRENT] == (1 << 16) - 15
    assert bus.registers[2][Register.GOAL_CURRENT] == 10
    with pytest.raises(SafetyError, match="mode 3 or 5"):
        driver.command_positions({1: 2048})
    driver.close()


def test_mode_change_requires_torque_off_and_currents_require_mode_zero():
    driver, bus = make_driver((1,))
    driver.open()
    driver.enable_torque()
    with pytest.raises(SafetyError, match="Disable torque"):
        driver.set_operating_mode(OperatingMode.CURRENT)
    with pytest.raises(SafetyError, match="mode 0"):
        driver.command_currents({1: 5})
    driver.close()


def test_position_pd_configuration_leaves_current_and_ki_unchanged():
    driver, bus = make_driver((2, 3))
    with driver:
        before = {
            i: (
                bus.registers[i][Register.CURRENT_LIMIT],
                bus.registers[i][Register.GOAL_CURRENT],
                bus.registers[i][Register.POSITION_I_GAIN],
            )
            for i in (2, 3)
        }
        driver.configure_position_control(position_p_gain=450, position_d_gain=20)
        for i in (2, 3):
            assert bus.registers[i][Register.POSITION_P_GAIN] == 450
            assert bus.registers[i][Register.POSITION_D_GAIN] == 20
            assert (
                bus.registers[i][Register.CURRENT_LIMIT],
                bus.registers[i][Register.GOAL_CURRENT],
                bus.registers[i][Register.POSITION_I_GAIN],
            ) == before[i]
        assert {(address, size) for _, address, size, _ in bus.writes} == {(84, 2), (80, 2)}


@pytest.mark.parametrize("field", ("position_p_gain", "position_d_gain"))
@pytest.mark.parametrize("value", (-1, 16384))
def test_invalid_position_gain_rejects_entire_configuration_without_writes(field, value):
    driver, bus = make_driver((2,))
    with driver:
        with pytest.raises(ConfigurationError):
            driver.configure_position_control(current_limit=40, **{field: value})
        assert bus.writes == []


def test_pd_configuration_rejects_torque_enabled_outside_this_driver():
    driver, bus = make_driver((2,))
    bus.registers[2][Register.TORQUE_ENABLE] = 1
    with driver:
        with pytest.raises(SafetyError, match="Disable torque"):
            driver.configure_position_control(position_d_gain=20)
        assert bus.writes == []


def test_lost_torque_enable_ack_still_releases_that_motor(monkeypatch):
    driver, bus = make_driver((1, 2))
    original_write = bus.write

    def lose_ack(motor_id, address, size, value):
        original_write(motor_id, address, size, value)
        if motor_id == 2 and address == Register.TORQUE_ENABLE and value == 1:
            raise CommunicationError("torque enable ACK lost")

    monkeypatch.setattr(bus, "write", lose_ack)
    with driver:
        with pytest.raises(CommunicationError):
            driver.enable_torque()
        assert all(bus.registers[i][Register.TORQUE_ENABLE] == 0 for i in (1, 2))


def test_context_does_not_silently_hide_torque_cleanup_failure(monkeypatch):
    driver, bus = make_driver((1,))
    original_write = bus.write

    def cannot_release(motor_id, address, size, value):
        if address == Register.TORQUE_ENABLE and value == 0:
            raise CommunicationError("release failed")
        original_write(motor_id, address, size, value)

    monkeypatch.setattr(bus, "write", cannot_release)
    with pytest.raises(SafetyError, match="cleanup failed"):
        with driver:
            driver.enable_torque()
    assert not bus.is_open
