"""TeleGlove model variants and reference coordinates; no motor I/O."""

from __future__ import annotations

import mujoco

from simulation.model import ModelSpec
from utils.paths import ASSET_DIR

REFERENCE_POSE = "ef_horizontal"
SCENE_PATH = ASSET_DIR / "teleglove" / "four_finger" / "scene.xml"


def model_spec(fingers: int = 4) -> ModelSpec:
    """Select a shipped model, or use ModelSpec directly for an external model."""
    variants = {4: "four_finger", 5: "five_finger"}
    if fingers not in variants:
        raise ValueError("fingers must be 4 or 5")
    return ModelSpec(
        ASSET_DIR / "teleglove" / variants[fingers] / "scene.xml",
        REFERENCE_POSE if fingers == 4 else None,
    )


def reset_reference_pose(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Reset the calibrated four-finger reference, including control targets."""
    ModelSpec(SCENE_PATH, REFERENCE_POSE).reset(model, data)


def reference_angles() -> dict[str, float]:
    """Read reference joint radians for an application's calibration procedure."""
    model, data = model_spec(4).load()
    return {
        model.actuator(i).name: float(data.qpos[model.jnt_qposadr[model.actuator_trnid[i, 0]]])
        for i in range(model.nu)
    }
