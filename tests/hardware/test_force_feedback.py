"""Force-feedback extensions and hardware fault cleanup without MuJoCo."""

import pytest

from teleglove.force_feedback import FeedbackOptions, ForceFeedbackController
from xl330 import CommunicationError, MotorConfig, Register, SafetyError, SimulatedBus, XL330Driver
from xl330.sessions import current_control_session


class CustomSpring:
    def update(self, requested, boundary, enabled):
        return 10000 if enabled and requested > boundary else 0


def test_custom_law_obeys_cap_slew_and_releases_outside_travel():
    bus = SimulatedBus([17])
    motor = MotorConfig(17, min_position=1800, max_position=2300)
    with XL330Driver(bus, [motor]) as driver, current_control_session(driver, motor, 20):
        controller = ForceFeedbackController(
            driver,
            motor,
            boundary=0.2,
            lower=0,
            upper=0.5,
            law=CustomSpring(),
            options=FeedbackOptions(max_current_ma=20),
        )
        controller.update(driver.read_telemetry()[17], 0, True, 0.01)
        first = controller.update(driver.read_telemetry()[17], 0.3, True, 0.05)
        second = controller.update(driver.read_telemetry()[17], 0.3, True, 0.05)
        assert first.current_ma == -10
        assert second.current_ma == -20
        bus.registers[17][Register.PRESENT_POSITION] = 1700
        outside = controller.update(driver.read_telemetry()[17], 0.3, True, 0.01)
        assert outside.current_ma == 0
        assert outside.armed
        assert bus.read(17, Register.GOAL_CURRENT, 2) == 0
        controller.stop()
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0


def test_watchdog_ack_failure_releases_newly_enabled_torque(monkeypatch):
    bus = SimulatedBus([17])
    motor = MotorConfig(17)
    write = bus.write

    def lose_ack(motor_id, address, size, value):
        write(motor_id, address, size, value)
        if address == Register.BUS_WATCHDOG and value == 10:
            raise CommunicationError("watchdog ACK lost")

    monkeypatch.setattr(bus, "write", lose_ack)
    with XL330Driver(bus, [motor]) as driver, current_control_session(driver, motor, 20):
        controller = ForceFeedbackController(
            driver,
            motor,
            boundary=0.2,
            lower=0,
            upper=0.5,
            options=FeedbackOptions(max_current_ma=20),
        )
        with pytest.raises(CommunicationError):
            controller.update(driver.read_telemetry()[17], 0, True, 0.01)
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0
        assert not controller.armed


def test_feedback_stall_releases_torque():
    bus = SimulatedBus([17])
    motor = MotorConfig(17)
    with XL330Driver(bus, [motor]) as driver, current_control_session(driver, motor, 20):
        controller = ForceFeedbackController(
            driver,
            motor,
            boundary=0.2,
            lower=0,
            upper=0.5,
            options=FeedbackOptions(max_current_ma=20),
        )
        controller.update(driver.read_telemetry()[17], 0, True, 0.01)
        with pytest.raises(SafetyError, match="stalled"):
            controller.update(driver.read_telemetry()[17], 0.3, True, 0.2)
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0


@pytest.mark.parametrize("fault", ["mode", "cap"])
def test_feedback_preflight_rejects_bad_session_before_torque(fault):
    bus = SimulatedBus([17])
    motor = MotorConfig(17)
    with XL330Driver(bus, [motor]) as driver:
        if fault == "cap":
            bus.registers[17][Register.OPERATING_MODE] = 0
            bus.registers[17][Register.CURRENT_LIMIT] = 10
        controller = ForceFeedbackController(
            driver,
            motor,
            boundary=0.2,
            lower=0,
            upper=0.5,
            options=FeedbackOptions(max_current_ma=20),
        )
        with pytest.raises(SafetyError):
            controller.update(driver.read_telemetry()[17], 0, True, 0.01)
        assert bus.writes == []


def test_feedback_output_cannot_be_sent_to_another_motor():
    from dataclasses import replace

    bus = SimulatedBus([17])
    motor = MotorConfig(17)
    with XL330Driver(bus, [motor]) as driver, current_control_session(driver, motor, 20):
        controller = ForceFeedbackController(
            driver,
            motor,
            boundary=0.2,
            lower=0,
            upper=0.5,
            options=FeedbackOptions(max_current_ma=20),
        )
        output = controller.prepare(driver.read_telemetry()[17], 0, True, 0.01)
        with pytest.raises(SafetyError, match="another motor"):
            controller.send(replace(output, motor_id=18))
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0


def test_two_finger_controllers_share_bus_without_releasing_each_other():
    from contextlib import ExitStack

    bus = SimulatedBus([17, 18])
    motors = [MotorConfig(17), MotorConfig(18)]
    with XL330Driver(bus, motors) as driver, ExitStack() as stack:
        for motor in motors:
            stack.enter_context(current_control_session(driver, motor, 20))
        controllers = [
            ForceFeedbackController(
                driver,
                motor,
                boundary=0.2,
                lower=0,
                upper=0.5,
                options=FeedbackOptions(max_current_ma=20),
            )
            for motor in motors
        ]
        for controller in controllers:
            state = driver.read_telemetry()[controller.motor.motor_id]
            controller.update(state, 0, True, 0.01)
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 1
        assert bus.read(18, Register.TORQUE_ENABLE, 1) == 1
        controllers[0].stop()
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0
        assert bus.read(18, Register.TORQUE_ENABLE, 1) == 1
        assert bus.read(18, Register.OPERATING_MODE, 1) == 0
        controllers[1].stop()
    assert all(bus.registers[i][Register.OPERATING_MODE] == 3 for i in [17, 18])
