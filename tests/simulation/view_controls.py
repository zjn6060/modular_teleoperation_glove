"""Five-finger TeleGlove actuator groups and follower control mapping."""

import numpy as np

FINGER_CONTROLS = {
    "index": ("index_mcp_abduction", "j2", "j3", "j5", "j6", "j7"),
    "middle": ("middle_mcp_abduction", "j10", "j12", "j13", "j14", "j15"),
    "little": ("little_mcp_abduction", "j18", "j20", "j21", "j22", "j24"),
    "ring": ("ring_mcp_abduction", "j26", "j28", "j29", "j30", "j31"),
    "thumb": (
        "thumb_mcp_abduction",
        "thumb_A",
        "thumb_C",
        "thumb_D",
        "thumb_E",
        "thumb_F",
        "thumb_H",
    ),
}


def control_groups(names):
    """Resolve each finger's abduction control and linkage followers by name."""
    indices = {name: i for i, name in enumerate(names)}
    expected = {name for controls in FINGER_CONTROLS.values() for name in controls}
    if set(indices) != expected or len(indices) != len(names):
        raise ValueError("Actuator names do not match FINGER_CONTROLS.")
    lateral = {indices[controls[0]] for controls in FINGER_CONTROLS.values()}
    lateral.add(indices["thumb_H"])
    groups = {
        indices[name]: finger for finger, controls in FINGER_CONTROLS.items() for name in controls
    }
    defaults = {finger: indices[controls[1]] for finger, controls in FINGER_CONTROLS.items()}
    return lateral, groups, defaults


class FiveFingerControls:
    """Track edited sliders and let the other linkage actuators follow passively."""

    def __init__(self, model, data):
        self.model = model
        names = [model.actuator(i).name for i in range(model.nu)]
        self.lateral, self.groups, self.defaults = control_groups(names)
        self.qadr = model.jnt_qposadr[model.actuator_trnid[:, 0]]
        self.reset(data)

    def reset(self, data):
        self.drivers = dict(self.defaults)
        self.targets = data.ctrl.copy()
        self.displayed = data.ctrl.copy()

    def read_targets(self, data):
        changed = np.flatnonzero(np.abs(data.ctrl - self.displayed) > 1e-5)
        for i in changed:
            self.targets[i] = data.ctrl[i]
            if i not in self.lateral:
                self.drivers[self.groups[i]] = int(i)

    def apply_targets(self, data):
        data.ctrl[:] = data.qpos[self.qadr]
        for i in self.lateral:
            data.ctrl[i] = self.targets[i]
        for i in self.drivers.values():
            data.ctrl[i] = self.targets[i]

    def finish_frame(self, data):
        self.displayed = data.ctrl.copy()
