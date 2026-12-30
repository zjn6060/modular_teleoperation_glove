"""Outcome checks for the imported CAD model; no hardware is accessed."""

import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("mujoco")
pytest.importorskip("numpy")


@pytest.fixture(scope="module")
def validation_report():
    directory = Path(__file__).resolve().parents[1] / "simulation/glove/latest"
    spec = importlib.util.spec_from_file_location("latest_glove_validator", directory / "validate_model.py")
    validator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(validator)
    return validator.validate_model(directory / "scene.xml")


def test_latest_model_has_complete_drive_and_loop_topology(validation_report):
    structure = validation_report["structure"]
    assert len(structure["actuators"]) == 7
    assert (structure["connects"], structure["welds"]) == (10, 4)
    assert structure["equalities"] == 14


def test_latest_model_preserves_cad_rest_geometry(validation_report):
    geometry = validation_report["rest_geometry"]
    assert geometry["source_mesh_poses_checked"] > 100
    assert geometry["max_position_error_m"] < 1e-6
    assert geometry["max_rotation_error_rad"] < 1e-5


def test_each_actuator_moves_its_fingertip_with_housing_fixed(validation_report):
    motions = validation_report["dynamics"]["motions"]
    assert len(motions) == 7
    assert all(item["fingertip_displacement_m"] > 1e-4 for item in motions)
    assert all(item["housing_position_error_m"] < 2e-6 for item in motions)


def test_idle_endpoints_and_combined_commands_are_stable(validation_report):
    dynamics = validation_report["dynamics"]
    scenarios = [dynamics["idle"], *dynamics["endpoints"], *dynamics["combined"],
                 dynamics["return_to_reference"]]
    assert len(dynamics["combined"]) == 3
    expected_endpoints = sum(abs(limit) >= 1e-12
                             for limits in validation_report["structure"]["ctrlrange_rad"] for limit in limits)
    assert len(dynamics["endpoints"]) == expected_endpoints
    assert all(item["motor_tracking_error_rad"] < 2e-3 for item in scenarios)
    assert all(item["cad_limit_violation_rad"] < 1e-4 for item in scenarios)
    assert all(item["equality"]["connect_m"] < 5e-6 for item in scenarios)
    assert all(item["equality"]["weld_translation_m"] < 2e-6 for item in scenarios)
    assert dynamics["return_to_reference"]["fingertip_pivot_return_error_m"] < 5e-6
