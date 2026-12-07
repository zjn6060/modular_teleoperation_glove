"""Configuration, logical-joint API, and extensible controller regression tests."""

import copy

import pytest

from teleglove import Glove, GloveConfig, ServoConfig, ZeroCalibration
from teleglove.controllers import ControlPhase, PositionController, PositionControlOptions
from teleglove.feedback import VirtualWall, ramp_current
from xl330 import ConfigurationError, MotorConfig, Register, SafetyError, SimulatedBus, XL330Driver


@pytest.fixture
def config():
    # A non-default ID and logical name ensure APIs are not tied to four fingers.
    return GloveConfig(
        (
            ServoConfig(
                "custom",
                "custom_joint",
                MotorConfig(17, "custom", 2048, -1, 1800, 2300),
                offset=0.25,
            ),
        ),
        reference_pose="custom_home",
    )


@pytest.mark.parametrize(
    "change",
    [
        {"baudrate": 0},
        {"baudrate": True},
        {"schema_version": 2},
        {"device": ""},
        {"servos": []},
    ],
)
def test_invalid_config_fails_before_driver_creation(config, change):
    data = config.to_dict()
    data.update(change)
    with pytest.raises(ConfigurationError):
        GloveConfig.from_mapping(data)


@pytest.mark.parametrize(
    "field,value",
    [
        ("motor_id", True),
        ("direction", 0),
        ("offset", float("nan")),
        ("zero_position", 5000),
        ("joint", ""),
    ],
)
def test_invalid_servo_fields_are_rejected(config, field, value):
    data = config.to_dict()
    data["servos"][0][field] = value
    with pytest.raises(ConfigurationError):
        GloveConfig.from_mapping(data)


def test_duplicate_ids_and_joint_names_are_rejected(config):
    data = config.to_dict()
    data["servos"].append(copy.deepcopy(data["servos"][0]))
    with pytest.raises(ConfigurationError, match="unique"):
        GloveConfig.from_mapping(data)


def test_extensions_survive_atomic_roundtrip(config, tmp_path):
    data = config.to_dict()
    data["sensor"] = {"type": "external_force_sensor"}
    data["servos"][0]["mount"] = "prototype_b"
    parsed = GloveConfig.from_mapping(data)
    path = tmp_path / "glove.json"
    parsed.save(path)
    assert GloveConfig.load(path).to_dict() == data


def test_failed_atomic_write_preserves_previous_calibration(config, tmp_path, monkeypatch):
    path = tmp_path / "glove.json"
    config.save(path)
    original = path.read_bytes()

    def fail_replace(*args):
        raise OSError("disk write failed")

    monkeypatch.setattr("teleglove.config.os.replace", fail_replace)
    with pytest.raises(OSError):
        config.save(path)
    assert path.read_bytes() == original
    assert sorted(p.name for p in tmp_path.iterdir()) == ["glove.json"]


def test_glove_maps_signed_joint_targets_and_keeps_torque_explicit(config):
    bus = SimulatedBus([17])
    with Glove(config, bus=bus) as glove:
        assert glove.read_joint_angles() == {"custom_joint": 0.25}
        assert bus.read(17, Register.TORQUE_ENABLE, 1) == 0
        with pytest.raises(SafetyError):
            glove.command_joint_angles({"custom_joint": 0.35})
        glove.driver.enable_torque()
        glove.command_joint_angles({"custom_joint": 0.35})
        assert bus.read(17, Register.GOAL_POSITION, 4) < 2048
        assert glove.read_joint_angles()["custom_joint"] == pytest.approx(0.35, abs=0.002)
        before = list(bus.writes)
        with pytest.raises(ConfigurationError, match="Unknown"):
            glove.command_joint_angles({"other_joint": 0.0})
        assert bus.writes == before
    assert not bus.is_open
    assert bus.registers[17][Register.TORQUE_ENABLE] == 0


def test_calibration_rejects_missing_samples_and_preserves_extension(config):
    recorder = ZeroCalibration(config, "new_home", {"custom_joint": 0.5})
    with pytest.raises(ConfigurationError, match="Capture"):
        recorder.observe({17: 2048})
    with pytest.raises(ConfigurationError, match="exactly"):
        recorder.capture_zero({2: 2048})
    recorder.capture_zero({17: 2000})
    with pytest.raises(ConfigurationError, match="no motion"):
        recorder.result()
    recorder.observe({17: 1900})
    recorder.observe({17: 2100})
    result = recorder.result()
    assert result.reference_pose == "new_home"
    assert result.servos[0].motor.direction == -1
    assert result.servos[0].motor.min_position == 1900
    assert result.servos[0].offset == 0.5


def test_calibration_rejects_encoder_wrap(config):
    recorder = ZeroCalibration(config, "home", {"custom_joint": 0})
    recorder.capture_zero({17: 10})
    recorder.observe({17: 4090})
    with pytest.raises(ConfigurationError, match="wrap"):
        recorder.result()


def test_position_controller_is_model_independent_and_faults_on_bad_targets(config):
    bus = SimulatedBus([17])
    now = [0.0]
    with XL330Driver(bus, [config.servos[0].motor]) as driver:
        controller = PositionController(
            driver,
            {17: 0.0},
            {17: (-0.2, 0.2)},
            options=PositionControlOptions(max_speed=0.5, stable_time=0.02),
            clock=lambda: now[0],
        )
        controller.start()
        now[0] = 0.01
        assert controller.update({17: 0.0}).phase == ControlPhase.HOMING
        now[0] = 0.05
        assert controller.update({17: 0.2}).phase == ControlPhase.READY
        assert abs(controller.last[17]) <= 0.5 * 0.04
        before = list(bus.writes)
        with pytest.raises(ValueError):
            controller.update({17: float("nan")})
        assert controller.phase == ControlPhase.FAULT
        assert not any(a == Register.GOAL_POSITION for _, a, _, _ in bus.writes[len(before) :])
        assert bus.registers[17][Register.TORQUE_ENABLE] == 0


def test_current_law_is_pluggable_and_rejects_invalid_values():
    wall = VirtualWall(stiffness=100, max_current=20)
    assert wall.update(0.3, 0.1, True) == pytest.approx(20)
    assert wall.update(0.0, 0.1, True) == 0
    assert wall.update(0.3, 0.1, False) == 0
    with pytest.raises(ValueError):
        wall.update(float("nan"), 0.1, True)
    assert ramp_current(20, 0, 0.1, rate=100, max_dt=0.01) == 1


def test_multiple_motors_can_extend_one_finger():
    config = GloveConfig.from_mapping(
        {
            "servos": [
                {"finger": "thumb", "joint": "thumb_abduction", "motor_id": 17},
                {"finger": "thumb", "joint": "thumb_flexion", "motor_id": 18},
            ]
        }
    )
    with Glove(config, simulate=True) as glove:
        assert set(glove.read_joint_angles()) == {"thumb_abduction", "thumb_flexion"}


def test_simulated_glove_starts_at_each_calibrated_zero(config):
    from dataclasses import replace

    servo = config.servos[0]
    calibrated = replace(
        config, servos=(replace(servo, motor=replace(servo.motor, zero_position=1950)),)
    )
    with Glove(calibrated, simulate=True) as glove:
        assert glove.read_joint_angles() == {"custom_joint": servo.offset}
        glove.driver.enable_torque()
        glove.command_joint_angles({"custom_joint": servo.offset + 0.1})
