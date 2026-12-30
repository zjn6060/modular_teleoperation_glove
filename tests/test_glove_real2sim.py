"""Exercise current glove feedback with simulated encoder and XL330 inputs."""

from contextlib import contextmanager, nullcontext
import json
import math
from types import SimpleNamespace

import mujoco
import numpy as np
import pytest

from driver import Register, SimulatedBus, XL330Driver
from simulation.glove import encoder_uart, real2sim


ENCODER_JOINTS = (
    "revolute_1_1", "revolute_1_3", "revolute_1_2", "revolute_1", "固定ad_h_doglove_m3指尖轴",
    "thumb_base_pitch", "thumb_carrier_yaw", "thumb_motor", "middle_motor", "ring_motor",
)


def test_cli_mirrors_ten_encoders_and_torque_off_servo(monkeypatch, tmp_path):
    encoder_targets = (1, 2, 3, 4, 5, -6, -7, 8, 9, -10)
    config = tmp_path / "real2sim.json"
    config.write_text(json.dumps({
        "reference_pose": "cad_reference",
        "encoder_channels": [{"joint": joint, "zero_deg": 180, "direction": -1} for joint in ENCODER_JOINTS],
        "servos": [{"joint": "index_motor", "motor_id": 2, "zero_position": 2048, "direction": 1}],
    }))
    samples = iter((real2sim.ENCODER_PACKET.pack(*(180 - target for target in encoder_targets)),
                    real2sim.ENCODER_PACKET.pack(*([180] * 10)) + b"\x00", bytes(64)))

    def receive(size):
        payload = next(samples, None)
        if payload is None:
            raise BlockingIOError
        return payload[:size]

    frames = []

    @contextmanager
    def launch(model, data):
        assert (model.njnt, model.neq) == (34, 14)
        assert model.body("ad01").id > 0
        assert model.jnt_range[model.joint("thumb_base_pitch").id, 0] == pytest.approx(-1.0472)

        def sync():
            joints = (*ENCODER_JOINTS, "index_motor")
            frames.append({joint: data.joint(joint).qpos[0] for joint in joints})

        yield SimpleNamespace(lock=nullcontext, cam=SimpleNamespace(lookat=[0.0] * 3),
                              is_running=lambda: len(frames) < 2, sync=sync)

    bus = SimulatedBus([2], initial_position=1900)
    monkeypatch.setattr(real2sim.mujoco.viewer, "launch_passive", launch)
    monkeypatch.setattr(real2sim, "open_udp", lambda *_: SimpleNamespace(recv=receive))
    monkeypatch.setattr(real2sim.time, "sleep", lambda _: None)
    monkeypatch.setattr(XL330Driver, "from_serial", lambda motors, **_kwargs: XL330Driver(bus, motors))

    assert real2sim.main(["--config", str(config), "--rate", "2"]) == 0
    expected = {joint: math.radians(target) for joint, target in zip(ENCODER_JOINTS, encoder_targets, strict=True)}
    expected["index_motor"] = (1900 - 2048) * 2 * math.pi / 4096
    for frame in frames:
        assert frame == pytest.approx(expected, abs=1e-3)
    assert bus.writes == [(2, Register.TORQUE_ENABLE, 1, 0)]
    assert not bus.is_open


def test_passive_linkage_feedback_preserves_closures():
    rocker = "joint_d___carrier_to_rocker_5"
    model, controls = real2sim.feedback_model({rocker})
    data = mujoco.MjData(model)
    real2sim.reset_pose(model, data, real2sim.LATEST_REFERENCE_POSE)
    real2sim.apply_targets(model, data, controls, {rocker: 0.1})
    mujoco.mj_step(model, data, nstep=1000)

    assert data.joint(rocker).qpos[0] == pytest.approx(0.1, abs=1e-3)
    assert data.joint("middle_motor").qpos[0] > 0.05
    equality = data.efc_type[:data.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    assert np.max(np.abs(data.efc_pos[:data.nefc][equality])) < 5e-6


def test_stock_uart_routes_u21_from_adc_seven_to_a_logical_slot(monkeypatch, tmp_path):
    config = tmp_path / "real2sim.json"
    config.write_text(json.dumps({
        "reference_pose": "cad_reference",
        "encoder_channels": [
            {"joint": "revolute_1_1", "zero_deg": 90, "direction": 1, "adc_channel": 7},
            *([None] * 9),
        ],
    }))

    reference_uv = 3_300_000
    counts = [0] * encoder_uart.ADC_CHANNELS
    counts[7] = round(120 / 360 * (reference_uv / 1_000_000) / 5 * 0x7FFFFF)
    trailer = (((reference_uv + sum(counts)) & 0xFFFF) << 16) | 42
    valid = encoder_uart.FRAME.pack(encoder_uart.HEADER, reference_uv, *counts, trailer)
    corrupt = encoder_uart.FRAME.pack(encoder_uart.HEADER, reference_uv, *counts, trailer ^ (1 << 16))
    pieces = iter((b"garbage" + corrupt + valid[:3], valid[3:]))
    port = SimpleNamespace(in_waiting=8192, read=lambda _: next(pieces, b""))

    def open_serial(device, baud, *, timeout):
        assert (device, baud, timeout) == ("/dev/mock", 921_600, 0)
        return nullcontext(port)

    @contextmanager
    def launch(model, data):
        frames = []

        def sync():
            frames.append(data.joint("revolute_1_1").qpos[0])

        yield SimpleNamespace(lock=nullcontext, cam=SimpleNamespace(lookat=[0.0] * 3),
                              is_running=lambda: len(frames) < 2, sync=sync)
        assert frames[0] == pytest.approx(0, abs=1e-6)
        assert frames[1] == pytest.approx(math.radians(30), abs=1e-4)

    monkeypatch.setattr(real2sim.serial, "Serial", open_serial)
    monkeypatch.setattr(real2sim.mujoco.viewer, "launch_passive", launch)
    monkeypatch.setattr(real2sim.time, "sleep", lambda _: None)
    assert real2sim.main(["--config", str(config), "--encoder-dev", "/dev/mock", "--rate", "2"]) == 0


@pytest.mark.parametrize("count", [9, 16])
def test_calibration_rejects_non_ten_channel_layouts(count, tmp_path):
    config = tmp_path / "real2sim.json"
    config.write_text(json.dumps({"reference_pose": "cad_reference", "encoder_channels": [None] * count}))
    with pytest.raises(ValueError, match="ten entries"):
        real2sim.load_calibration(config)
