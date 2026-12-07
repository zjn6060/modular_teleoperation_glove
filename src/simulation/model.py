"""Model descriptions and joint-position operations shared by simulation adapters."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np


@dataclass(frozen=True, slots=True)
class ModelSpec:
    """An explicit model entry point and optional named reset keyframe."""

    path: Path
    reference_pose: str | None = None

    def load(self) -> tuple[mujoco.MjModel, mujoco.MjData]:
        path = Path(self.path).resolve()
        if not path.is_file():
            raise FileNotFoundError(f"Simulation model does not exist: {path}")
        model = mujoco.MjModel.from_xml_path(str(path))
        data = mujoco.MjData(model)
        self.reset(model, data)
        return model, data

    def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if self.reference_pose:
            key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, self.reference_pose)
            if key < 0:
                raise ValueError(f"Model is missing reference pose {self.reference_pose!r}.")
            mujoco.mj_resetDataKeyframe(model, data, key)
        else:
            mujoco.mj_resetData(model, data)
        mujoco.mj_forward(model, data)
        if not self.reference_pose:
            data.ctrl[:] = data.actuator_length


def apply_joint_targets(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Apply position targets kinematically, with signed gear and joint limits."""
    if np.any(model.actuator_trntype != mujoco.mjtTrn.mjTRN_JOINT):
        raise ValueError("Kinematic position targets require joint transmissions.")
    joints = model.actuator_trnid[:, 0]
    gears = model.actuator_gear[:, 0]
    if np.any(model.jnt_type[joints] != mujoco.mjtJoint.mjJNT_HINGE) or np.any(gears == 0):
        raise ValueError("Kinematic position targets require geared hinge joints.")
    if len(set(joints)) != len(joints):
        raise ValueError("Kinematic position targets require one actuator per joint.")
    if not np.all(np.isfinite(data.ctrl)):
        raise ValueError("Position targets must be finite.")
    limited = model.actuator_ctrllimited.astype(bool)
    data.ctrl[limited] = np.clip(
        data.ctrl[limited],
        model.actuator_ctrlrange[limited, 0],
        model.actuator_ctrlrange[limited, 1],
    )
    targets = data.ctrl / gears
    joint_limited = model.jnt_limited[joints].astype(bool)
    targets[joint_limited] = np.clip(
        targets[joint_limited],
        model.jnt_range[joints[joint_limited], 0],
        model.jnt_range[joints[joint_limited], 1],
    )
    data.qpos[model.jnt_qposadr[joints]] = targets
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)
