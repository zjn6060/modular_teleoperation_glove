"""TeleGlove preview actuator groups and follower control mapping."""

import mujoco
import numpy as np

from simulation.teleglove.model import FINGER_CONTROLS


def control_groups(names):
    """Resolve each finger's abduction control and linkage followers by name."""
    indices = {name: i for i, name in enumerate(names)}
    selected = {finger: c for finger, c in FINGER_CONTROLS.items() if c[0] in indices}
    expected = {name for controls in selected.values() for name in controls}
    if not selected or set(indices) != expected or len(indices) != len(names):
        raise ValueError("Actuator names do not match FINGER_CONTROLS.")
    lateral = {indices[controls[0]] for controls in selected.values()}
    if "thumb_H" in indices:
        lateral.add(indices["thumb_H"])
    if "thumb_carrier_yaw" in indices:
        lateral.add(indices["thumb_carrier_yaw"])
    groups = {indices[name]: finger for finger, controls in selected.items() for name in controls}
    defaults = {finger: indices[controls[1]] for finger, controls in selected.items()}
    if "thumb_A" in indices:
        defaults["thumb"] = indices["thumb_A"]
    return lateral, groups, defaults


class FingerControls:
    """Track edited sliders and let the other linkage actuators follow passively."""

    def __init__(self, model, data):
        self.model = model
        self.joint_actuators = np.flatnonzero(model.actuator_trntype == mujoco.mjtTrn.mjTRN_JOINT)
        names = [model.actuator(i).name for i in self.joint_actuators]
        lateral, groups, defaults = control_groups(names)
        self.lateral = {int(self.joint_actuators[i]) for i in lateral}
        self.groups = {int(self.joint_actuators[i]): finger for i, finger in groups.items()}
        self.defaults = {finger: int(self.joint_actuators[i]) for finger, i in defaults.items()}
        self.qadr = model.jnt_qposadr[model.actuator_trnid[self.joint_actuators, 0]]
        self.reset(data)

    def reset(self, data):
        self.drivers = dict(self.defaults)
        self.targets = data.ctrl.copy()
        self.displayed = data.ctrl.copy()

    def read_targets(self, data):
        changed = self.joint_actuators[
            np.flatnonzero(
                np.abs(data.ctrl[self.joint_actuators] - self.displayed[self.joint_actuators])
                > 1e-5
            )
        ]
        for i in changed:
            self.targets[i] = data.ctrl[i]
            if i not in self.lateral:
                self.drivers[self.groups[i]] = int(i)

    def apply_targets(self, data):
        data.ctrl[self.joint_actuators] = data.qpos[self.qadr]
        for i in self.lateral:
            data.ctrl[i] = self.targets[i]
        for i in self.drivers.values():
            data.ctrl[i] = self.targets[i]

    def finish_frame(self, data):
        self.displayed = data.ctrl.copy()
