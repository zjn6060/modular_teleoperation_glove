"""Verify GUI LRA triggers remain independent of motor commands and physics."""

import time
from contextlib import nullcontext
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from simulation.teleglove.lra_sidebar import LraSidebar
from simulation.teleglove.model import FINGER_ORDER, preview_spec
from teleglove.lra import LraPulseSession
from tests.hardware import teleglove_bridge as bridge
from tests.simulation import view_teleglove
from tests.simulation.view_controls import FingerControls
from xl330 import Register, SimulatedBus, XL330Driver


@pytest.mark.parametrize("count", range(1, 6))
def test_lra_sidebar_signals_have_no_mechanical_force(count):
    spec = preview_spec(count, lra=True)
    model, data = spec.load()
    comparison = mujoco.MjData(model)
    spec.reset(model, comparison)
    sliders = [model.actuator(f"lra_{finger}_pulse").id for finger in FINGER_ORDER[:count]]
    sliders.append(model.actuator("lra_stop_all").id)
    assert model.njnt == 6 * count
    assert model.nu == 6 * count + count + 1
    assert np.all(model.actuator_trntype[sliders] == mujoco.mjtTrn.mjTRN_SITE)
    data.ctrl[sliders] = 1
    followers = FingerControls(model, data)
    followers.read_targets(data)
    followers.apply_targets(data)
    np.testing.assert_array_equal(data.ctrl[sliders], np.ones(count + 1))
    mujoco.mj_forward(model, data)
    mujoco.mj_forward(model, comparison)
    np.testing.assert_array_equal(data.qfrc_actuator, comparison.qfrc_actuator)
    np.testing.assert_array_equal(data.actuator_force[sliders], np.zeros(count + 1))


def test_sidebar_pulse_is_edge_triggered_with_rearm_and_stop():
    model, data = preview_spec(3, lra=True).load()
    events = []
    session = SimpleNamespace(
        check=lambda: None,
        trigger=lambda channel: events.append(("pulse", channel)),
        stop=lambda: events.append(("stop",)),
    )
    sidebar = LraSidebar(model, session, [2, 0, 1])
    thumb = model.actuator("lra_thumb_pulse").id
    data.ctrl[thumb] = 1
    for _ in range(100):
        sidebar.update(data)
    assert events == [("pulse", 2)]
    data.ctrl[thumb] = 0
    sidebar.update(data)
    data.ctrl[thumb] = 1
    sidebar.update(data)
    assert events == [("pulse", 2), ("pulse", 2)]
    data.ctrl[model.actuator("lra_index_pulse").id] = 1
    data.ctrl[sidebar.stop_control] = 1
    sidebar.update(data)
    assert events[-1] == ("stop",)
    assert len(events) == 3  # Stop takes priority over other newly raised sliders.
    assert not sidebar.latched
    assert not np.any(data.ctrl[list(sidebar.controls) + [sidebar.stop_control]])


def wait_for(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, "LRA worker timed out"
        time.sleep(0.005)


def test_live_viewer_sidebar_keeps_motors_passive_and_works_while_paused(monkeypatch):
    bus = SimulatedBus([5, 4, 3])
    sessions = []
    viewers = []

    def pulse_session(fd, channels):
        assert fd is None
        session = LraPulseSession(fd, channels)
        sessions.append(session)
        return session

    class Viewer:
        def __init__(self, model, data, **kwargs):
            self.model, self.data = model, data
            self.keyboard = kwargs["key_callback"]
            self.cam = SimpleNamespace(lookat=np.zeros(3))
            self.frame = 0
            self.status = []
            viewers.append(self)

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def lock(self):
            return nullcontext()

        def is_running(self):
            return self.frame < 3

        def sync(self):
            self.frame += 1
            if self.frame == 1:
                self.data.ctrl[self.model.actuator("lra_index_pulse").id] = 1
                self.data.ctrl[self.model.actuator("j2").id] = 1
                bus.registers[4][Register.PRESENT_POSITION] += 16
                self.keyboard(32)  # Pause simulation; sidebar must still work.
            elif self.frame == 2:
                wait_for(lambda: (1, 56, 60_000) in sessions[0].frames)
                self.keyboard(259)  # Backspace cancels LRA and captures motor zero.

        def set_texts(self, texts):
            self.status.append(texts)

    monkeypatch.setattr(bridge, "open_driver", lambda motors, *args: XL330Driver(bus, motors))
    monkeypatch.setattr(bridge, "LraPulseSession", pulse_session)
    monkeypatch.setattr(
        bridge, "open_lra_port", lambda *a: pytest.fail("No hardware in simulation")
    )
    monkeypatch.setattr(view_teleglove.mujoco.viewer, "launch_passive", Viewer)
    assert (
        bridge.main(
            [
                "real2sim",
                "--simulate",
                "--ids",
                "5",
                "4",
                "3",
                "--directions",
                "-1",
                "-1",
                "-1",
                "--lra-device",
                "/dev/ttyUSB1",
            ]
        )
        == 0
    )
    assert [frame for frame in sessions[0].frames if frame[1]] == [(1, 56, 60_000)]
    assert sessions[0].frames[-5:] == [(i, 0, 0) for i in range(5)]
    assert not sessions[0].thread.is_alive()
    assert not bus.is_open
    assert all(
        address == Register.TORQUE_ENABLE and value == 0 for _, address, _, value in bus.writes
    )
    assert "LRA SIMULATED" in viewers[0].status[-1][2]
    assert viewers[0].data.time == 0  # Pulse was handled even while physics stayed paused.


@pytest.mark.parametrize(
    "args",
    [
        ["--lra-device", "/dev/ttyUSB0"],
        ["--lra-channels", "0", "1", "2"],
        ["--lra-device", "/dev/ttyUSB1", "--lra-channels", "0", "1"],
        ["--lra-device", "/dev/ttyUSB1", "--lra-channels", "0", "1", "1"],
        ["--lra-device", "/dev/ttyUSB1", "--settings-only"],
    ],
)
def test_invalid_lra_setup_is_rejected_before_hardware(monkeypatch, args):
    monkeypatch.setattr(bridge, "open_driver", lambda *a: pytest.fail("No motor connection"))
    with pytest.raises(SystemExit) as exc:
        bridge.main(["real2sim", *args])
    assert exc.value.code == 2
