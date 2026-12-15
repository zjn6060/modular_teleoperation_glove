"""Exercise real encoders feeding the selectable preview without serial or GUI."""

import math
from contextlib import nullcontext
from types import SimpleNamespace

import numpy as np
import pytest

from simulation.teleglove.feedback_view import RelativeMotorFeedback
from simulation.teleglove.model import preview_spec
from tests.hardware import teleglove_bridge as bridge
from tests.simulation import view_teleglove
from xl330 import CommunicationError, MotorConfig, Register, SafetyError, SimulatedBus, XL330Driver

IDS = [5, 3, 4]


def setup_feedback(directions=(1, 1, 1)):
    motors = [MotorConfig(i, direction=direction) for i, direction in zip(IDS, directions)]
    bus = SimulatedBus(IDS)
    driver = XL330Driver(bus, motors)
    driver.open()
    model, data = preview_spec(3).load()
    hook = RelativeMotorFeedback(driver, motors)
    hook.bind(model, data)
    return bus, driver, model, data, hook


def poll(hook):
    hook.next_read = 0
    hook()


def test_encoders_update_correct_finger_without_motor_commands():
    bus, driver, model, data, hook = setup_feedback()
    try:
        reference = data.ctrl.copy()
        for motor_id, actuator_name in [(5, "thumb_A"), (3, "j2"), (4, "j10")]:
            bus.registers[motor_id][Register.PRESENT_POSITION] += 32
            previous = data.ctrl.copy()
            poll(hook)
            actuator = model.actuator(actuator_name).id
            changed = np.flatnonzero(data.ctrl != previous)
            assert list(changed) == [actuator]
            assert data.ctrl[actuator] - reference[actuator] == pytest.approx(
                32 * 2 * math.pi / 4096
            )
        assert not bus.writes
        assert "Thumb ID 5" in hook.status_text()
        assert "Index ID 3" in hook.status_text()
        assert "Middle ID 4" in hook.status_text()
    finally:
        driver.close()


def test_encoder_wrap_direction_model_limit_and_rezero():
    bus, driver, model, data, hook = setup_feedback(directions=(-1, 1, 1))
    try:
        thumb = model.actuator("thumb_A").id
        original = data.ctrl[thumb]
        bus.registers[5][Register.PRESENT_POSITION] = 4090
        hook.reset()
        bus.registers[5][Register.PRESENT_POSITION] = 6
        poll(hook)
        assert hook.displacement[5] == 12
        assert data.ctrl[thumb] == pytest.approx(original - 12 * 2 * math.pi / 4096)
        bus.registers[5][Register.PRESENT_POSITION] = 1006
        poll(hook)
        assert data.ctrl[thumb] == model.actuator_ctrlrange[thumb, 0]
        assert "model limit" in hook.status_text()
        hook.reset()
        hook()
        assert data.ctrl[thumb] == original
        assert hook.displacement == {5: 0, 3: 0, 4: 0}
        assert not hook.clipped
        assert not bus.writes
    finally:
        driver.close()


@pytest.mark.parametrize(
    "register,value", [(Register.TORQUE_ENABLE, 1), (Register.HARDWARE_ERROR, 4)]
)
def test_feedback_stops_on_torque_or_hardware_fault(register, value):
    bus, driver, _model, _data, hook = setup_feedback()
    try:
        bus.registers[3][register] = value
        with pytest.raises(SafetyError):
            poll(hook)
        assert not bus.writes
    finally:
        driver.close()


def test_default_command_uses_current_three_finger_setup_and_verified_torque_off(monkeypatch):
    bus = SimulatedBus(IDS, initial_positions={5: 2119, 3: 512, 4: 3719})
    for registers in bus.registers.values():
        registers[Register.TORQUE_ENABLE] = 1
    selected = []

    def open_driver(motors, device, baud, simulate):
        assert device == "/dev/ttyUSB0"
        assert baud == 1_000_000
        selected.extend(motors)
        return XL330Driver(bus, motors)

    def viewer(make_hook, *, fingers, preview, status_text):
        assert fingers == 3 and preview
        assert all(bus.registers[i][Register.TORQUE_ENABLE] == 0 for i in IDS)
        model, data = preview_spec(fingers).load()
        hook = make_hook(model, data)
        before = data.ctrl.copy()
        bus.registers[5][Register.PRESENT_POSITION] += 64
        poll(hook)
        assert list(np.flatnonzero(data.ctrl != before)) == [model.actuator("thumb_A").id]
        assert "Thumb ID 5" in status_text()

    monkeypatch.setattr(bridge, "open_driver", open_driver)
    monkeypatch.setattr(bridge, "run", viewer)
    monkeypatch.setattr(bridge, "load_config", lambda *a: pytest.fail("Old config must not load"))
    assert bridge.main(["real2sim", "--device", "/dev/ttyUSB0"]) == 0
    assert [(m.name, m.motor_id) for m in selected] == [("thumb", 5), ("index", 3), ("middle", 4)]
    assert not bus.is_open
    assert bus.writes == [(i, Register.TORQUE_ENABLE, 1, 0) for i in IDS] * 2


@pytest.mark.parametrize("failure", ["write_error", "stuck_on"])
def test_default_command_aborts_if_torque_off_cannot_be_confirmed(monkeypatch, failure):
    bus = SimulatedBus(IDS)
    bus.registers[3][Register.TORQUE_ENABLE] = 1
    original_write = bus.write

    def write(i, address, size, value):
        if i == 3 and address == Register.TORQUE_ENABLE:
            if failure == "write_error":
                raise CommunicationError("Motor 3: write failed")
            return
        original_write(i, address, size, value)

    monkeypatch.setattr(bus, "write", write)
    monkeypatch.setattr(bridge, "open_driver", lambda motors, *a: XL330Driver(bus, motors))
    monkeypatch.setattr(bridge, "run", lambda *a, **k: pytest.fail("Must abort before viewer"))
    assert bridge.main(["real2sim"]) == 1
    assert not bus.is_open


@pytest.mark.parametrize(
    "args",
    [
        ["--fingers", "4"],
        ["--ids", "5", "3"],
        ["--ids", "5", "3", "3"],
        ["--directions", "1", "1"],
        ["--rate", "nan"],
        ["--baud", "0"],
    ],
)
def test_bad_relative_options_are_rejected_before_hardware(monkeypatch, args):
    monkeypatch.setattr(bridge, "open_driver", lambda *a: pytest.fail("No hardware on invalid CLI"))
    with pytest.raises(SystemExit) as exc:
        bridge.main(["real2sim", *args])
    assert exc.value.code == 2


def test_real_viewer_loop_keeps_motor_feedback_in_control(monkeypatch):
    """Use the real MuJoCo loop with a stand-in window and physical encoders."""
    bus = SimulatedBus(IDS)
    now = [0.0]
    viewers = []
    controllers = []
    original_controls = view_teleglove.FingerControls

    class Controls(original_controls):
        def __init__(self, model, data):
            super().__init__(model, data)
            controllers.append(self)

    class Viewer:
        def __init__(self, model, data, **kwargs):
            self.model, self.data = model, data
            self.reference = data.ctrl.copy()
            self.frame = 0
            self.cam = SimpleNamespace(lookat=np.zeros(3))
            self.status = []
            viewers.append(self)

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def lock(self):
            return nullcontext()

        def is_running(self):
            return self.frame < 2

        def sync(self):
            self.frame += 1
            now[0] += 0.06
            bus.registers[5][Register.PRESENT_POSITION] += 10
            # Editing a follower slider must not take over a sensed finger.
            self.data.ctrl[self.model.actuator("j3").id] += 0.1

        def set_texts(self, texts):
            self.status.append(texts)

    monkeypatch.setattr(bridge, "open_driver", lambda motors, *a: XL330Driver(bus, motors))
    monkeypatch.setattr(
        bridge,
        "RelativeMotorFeedback",
        lambda driver, motors, **kwargs: RelativeMotorFeedback(
            driver, motors, clock=lambda: now[0], **kwargs
        ),
    )
    monkeypatch.setattr(view_teleglove.mujoco.viewer, "launch_passive", Viewer)
    monkeypatch.setattr(view_teleglove, "FingerControls", Controls)
    monkeypatch.setattr(view_teleglove.time, "sleep", lambda seconds: None)
    assert bridge.main(["real2sim", "--simulate"]) == 0
    viewer = viewers[0]
    thumb = viewer.model.actuator("thumb_A").id
    assert viewer.data.ctrl[thumb] - viewer.reference[thumb] == pytest.approx(
        20 * 2 * math.pi / 4096
    )
    assert controllers[0].drivers == controllers[0].defaults
    assert "encoder 2068" in viewer.status[-1][2]
    assert not bus.is_open
    assert all(
        address == Register.TORQUE_ENABLE and value == 0 for _, address, _, value in bus.writes
    )
