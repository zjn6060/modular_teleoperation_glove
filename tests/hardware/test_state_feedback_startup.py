"""Verify passive feedback startup using a bus with torque already enabled."""

import pytest

from tests.hardware import test_state_feedback as feedback
from xl330 import CommunicationError, SimulatedBus
from xl330.registers import Register


ARGS = ["--simulate", "--ids", "5", "3", "4", "--names", "Thumb", "Index", "Middle"]


def powered_bus():
    bus = SimulatedBus([5, 3, 4, 9])
    for registers in bus.registers.values():
        registers[Register.TORQUE_ENABLE] = 1
        registers[Register.OPERATING_MODE] = 5
    return bus


def test_feedback_disables_selected_motors_before_plotting(monkeypatch, capsys):
    bus = powered_bus()
    monkeypatch.setattr(feedback, "SimulatedBus", lambda _ids: bus)
    plots = []

    class Plot:
        def __init__(self, motors, **kwargs):
            assert [motor.name for motor in motors] == ["Thumb", "Index", "Middle"]
            assert all(bus.registers[i][Register.TORQUE_ENABLE] == 0 for i in [5, 3, 4])
            self.is_open = True
            self.closed = False
            plots.append(self)

        def update(self, telemetry, **kwargs):
            assert set(telemetry) == {5, 3, 4}
            assert all(not sample.torque_enabled for sample in telemetry.values())
            self.is_open = False

        def close(self):
            self.closed = True

    monkeypatch.setattr(feedback, "RealtimeMotorPlot", Plot)
    assert feedback.main(ARGS) == 0
    assert "torque OFF verified" in capsys.readouterr().out
    assert plots[0].closed
    assert not bus.is_open
    assert bus.registers[9][Register.TORQUE_ENABLE] == 1
    assert bus.writes == [(i, Register.TORQUE_ENABLE, 1, 0) for i in [5, 3, 4]]


@pytest.mark.parametrize("failure", ["write_error", "stuck_on"])
def test_feedback_aborts_if_torque_cannot_be_disabled(monkeypatch, capsys, failure):
    bus = powered_bus()
    original_write = bus.write

    def write(motor_id, address, size, value):
        if motor_id == 3 and address == Register.TORQUE_ENABLE:
            if failure == "write_error":
                raise CommunicationError("Motor 3: failed to disable torque")
            return  # Simulate an acknowledged write that leaves torque on.
        original_write(motor_id, address, size, value)

    monkeypatch.setattr(bus, "write", write)
    monkeypatch.setattr(feedback, "SimulatedBus", lambda _ids: bus)

    def unexpected_plot(*args, **kwargs):
        pytest.fail("Must not open a plot when torque-off initialization fails")

    monkeypatch.setattr(feedback, "RealtimeMotorPlot", unexpected_plot)
    assert feedback.main(ARGS) == 1
    assert "State feedback failed" in capsys.readouterr().err
    assert not bus.is_open
    assert bus.registers[5][Register.TORQUE_ENABLE] == 0
    assert bus.registers[4][Register.TORQUE_ENABLE] == 0
    assert bus.registers[3][Register.TORQUE_ENABLE] == 1
