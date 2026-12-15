"""TeleGlove model variants and reference coordinates; no motor I/O."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass

import mujoco

from simulation.model import ModelSpec
from utils.paths import ASSET_DIR

REFERENCE_POSE = "ef_horizontal"
SCENE_PATH = ASSET_DIR / "teleglove" / "four_finger" / "scene.xml"
FINGER_CONTROLS = {
    "thumb": (
        "thumb_base_pitch",
        "thumb_carrier_yaw",
        "thumb_A",
        "thumb_C",
        "thumb_D",
        "thumb_H",
    ),
    "index": ("index_mcp_abduction", "j2", "j3", "j5", "j6", "j7"),
    "middle": ("middle_mcp_abduction", "j10", "j12", "j13", "j14", "j15"),
    "ring": ("ring_mcp_abduction", "j26", "j28", "j29", "j30", "j31"),
    "little": ("little_mcp_abduction", "j18", "j20", "j21", "j22", "j24"),
}
FINGER_ORDER = tuple(FINGER_CONTROLS)


@dataclass(frozen=True, slots=True)
class FingerPreviewSpec(ModelSpec):
    """Build a thumb-first subset without modifying the shipped assembly files."""

    fingers: tuple[str, ...] = FINGER_ORDER
    lra: bool = False

    def load(self) -> tuple[mujoco.MjModel, mujoco.MjData]:
        scene = ET.parse(self.path).getroot()
        include = scene.find("include")
        robot = ET.parse(self.path.parent / include.attrib["file"]).getroot()
        compiler = robot.find("compiler")
        compiler.set("meshdir", str((self.path.parent / compiler.attrib["meshdir"]).resolve()))
        palm = robot.find("worldbody/body[@name='palm_base']")
        roots = {
            finger: palm.find(f"body[@name='link_{finger}_mcp_abduction']")
            for finger in FINGER_ORDER
        }
        for body in roots.values():
            palm.remove(body)
        for index, finger in enumerate(self.fingers):
            palm.insert(index, roots[finger])

        # Remove closed-loop constraints belonging to the omitted body subtrees.
        bodies = {body.attrib["name"] for body in palm.iter("body")}
        equality = robot.find("equality")
        for constraint in list(equality):
            if any(constraint.get(key) not in bodies for key in ("body1", "body2")):
                equality.remove(constraint)

        # Group sidebar sliders in the same thumb-first order as the model.
        actuators = robot.find("actuator")
        by_name = {actuator.attrib["name"]: actuator for actuator in actuators}
        actuators[:] = [
            by_name[name] for finger in self.fingers for name in FINGER_CONTROLS[finger]
        ]
        if self.lra:
            # Zero-force site transmissions provide native sidebar sliders only.
            # They are not joints and must never drive the mechanism or motors.
            ET.SubElement(palm, "site", name="lra_sidebar_anchor", size="0.0001", rgba="0 0 0 0")
            for name in [*(f"lra_{finger}_pulse" for finger in self.fingers), "lra_stop_all"]:
                ET.SubElement(
                    actuators,
                    "general",
                    name=name,
                    site="lra_sidebar_anchor",
                    gear="0 0 0 0 0 0",
                    gaintype="fixed",
                    gainprm="0",
                    biastype="none",
                    ctrllimited="true",
                    ctrlrange="0 1",
                )
        scene.remove(include)
        scene[:0] = list(robot)
        scene.set("model", f"TeleGlove {' / '.join(self.fingers)} preview")
        # Fit the selected mechanisms and fingertip attachments, rather than
        # retaining the older assembly's fixed camera center and extent.
        statistic = scene.find("statistic")
        if statistic is not None:
            statistic.attrib.pop("center", None)
            statistic.attrib.pop("extent", None)
        model = mujoco.MjModel.from_xml_string(ET.tostring(scene, encoding="unicode"))
        data = mujoco.MjData(model)
        self.reset(model, data)
        return model, data


def preview_spec(fingers: int = 4, *, lra: bool = False) -> FingerPreviewSpec:
    """Select the first N fingers: thumb, index, middle, ring, little."""
    if type(fingers) is not int or not 1 <= fingers <= 5:
        raise ValueError("fingers must be an integer from 1 to 5")
    return FingerPreviewSpec(
        ASSET_DIR / "teleglove" / "five_finger" / "scene.xml",
        fingers=FINGER_ORDER[:fingers],
        lra=lra,
    )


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
