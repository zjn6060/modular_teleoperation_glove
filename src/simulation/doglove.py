"""DOGlove asset selection over the shared simulation model API."""

from __future__ import annotations

import mujoco

from simulation.model import ModelSpec, apply_joint_targets
from utils.paths import ASSET_DIR


def model_spec(scene: bool = False) -> ModelSpec:
    name = "DOGlove-v3-teleop-scene.xml" if scene else "DOGlove-v3.xml"
    return ModelSpec(ASSET_DIR / "doglove" / name)


def load_model(scene: bool = False) -> tuple[mujoco.MjModel, mujoco.MjData]:
    return model_spec(scene).load()


def reset_pose(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    model_spec().reset(model, data)


def apply_controls(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    apply_joint_targets(model, data)
