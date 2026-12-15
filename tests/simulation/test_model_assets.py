"""Load every shipped model and validate the consolidated mesh directories."""

import hashlib
import json
import subprocess
import sys

import mujoco
import pytest

from utils.paths import ASSET_DIR, ROOT


@pytest.mark.parametrize(
    "path,controls",
    [
        ("teleglove/four_finger/scene.xml", 8),
        ("teleglove/five_finger/scene.xml", 30),
        ("robots/tiangong/tg2_inspirehand.xml", 19),
        ("robots/tiangong/tg2_with_hands.urdf", 0),
        ("robots/tiangong/tg2_with_hands_no_legs.urdf", 0),
        ("doglove/DOGlove-v3.xml", 21),
        ("doglove/DOGlove-v3-teleop-scene.xml", 21),
        ("doglove/DOGlove_Ver20241223.urdf", 0),
    ],
)
def test_model_loads_with_expected_controls(path, controls):
    model = mujoco.MjModel.from_xml_path(str(ASSET_DIR / path))
    assert model.nu == controls
    assert model.nmesh > 0


@pytest.mark.parametrize("folder", ["robots/tiangong", "doglove"])
def test_meshes_have_one_directory_and_match_provenance(folder):
    root = ASSET_DIR / folder
    meshes = list(root.rglob("*.STL"))
    assert meshes
    assert all(p.parent == root / "meshes" for p in meshes)
    provenance = json.loads((root / "provenance.json").read_text())
    for path, digest in provenance["sha256"].items():
        assert hashlib.sha256((root / path).read_bytes()).hexdigest() == digest


@pytest.mark.parametrize(
    "program",
    [
        "hardware/teleglove_bridge.py",
        "hardware/glove_zero_calibration.py",
        "hardware/test_motor_connection.py",
        "hardware/test_state_feedback.py",
        "hardware/lra_check.py",
        "simulation/haptic_demo.py",
        "simulation/view_teleglove.py",
        "simulation/view_doglove.py",
    ],
)
def test_program_help_runs_outside_checkout(program, tmp_path):
    script = ROOT / "tests" / program
    result = subprocess.run(
        [sys.executable, "-B", str(script), "--help"],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert result.returncode == 0, result.stderr
    assert "usage:" in result.stdout
