"""Enforce production dependency boundaries as new integrations are added."""

import ast
import os
import subprocess
import sys

from utils.paths import ROOT


def test_core_imports_without_simulation_plotting_or_sdk(tmp_path):
    code = """import sys
for name in ("mujoco", "matplotlib", "numpy", "dynamixel_sdk"):
    sys.modules[name] = None
from teleglove import Glove, GloveConfig, ZeroCalibration, PositionController, VirtualWall
from xl330 import XL330Driver, MotorConfig, SimulatedBus
"""
    result = subprocess.run(
        [sys.executable, "-B", "-c", code],
        cwd=tmp_path,
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        capture_output=True,
        text=True,
        timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_library_never_imports_experiments_and_hardware_core_never_imports_simulation():
    for path in (ROOT / "src").rglob("*.py"):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            modules = (
                [node.module or ""]
                if isinstance(node, ast.ImportFrom)
                else [a.name for a in node.names]
                if isinstance(node, ast.Import)
                else []
            )
            for name in modules:
                assert name.split(".")[0] != "tests", path
                if path.relative_to(ROOT / "src").parts[0] in ("xl330", "teleglove"):
                    assert name.split(".")[0] not in ("simulation", "mujoco", "matplotlib"), path
