"""Single-index virtual-wall scenario used by the interactive feedback demo."""

import xml.etree.ElementTree as ET

import mujoco

from simulation.teleglove.kinematics import LinkageContactModel
from simulation.teleglove.model import reset_reference_pose
from utils.paths import ASSET_DIR
from xl330.errors import SafetyError

HERE = ASSET_DIR / "teleglove" / "four_finger"


def build_scene(servo, motor, wall_fraction=0.65):
    """Build an isolated scene; only the green proxy and orange box collide."""
    root = ET.parse(HERE / "robot.xml").getroot()
    root.find("compiler").set("meshdir", str(HERE / "assets"))
    for geom in root.iter("geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
    root.find("option/flag").set("contact", "enable")
    scene = ET.parse(HERE / "scene.xml").getroot()
    root.append(scene.find("keyframe"))
    root.append(scene.find("visual"))
    body = root.find(".//body[@name='short_fgh']")
    ET.SubElement(
        body,
        "geom",
        name="haptic_tip",
        type="sphere",
        size="0.004",
        pos="0.018271096 0.016378935 -0.00125",
        mass="0",
        contype="1",
        conaffinity="2",
        rgba="0.1 0.9 0.3 1",
        group="0",
    )
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    reset_reference_pose(model, data)
    aid = model.actuator(servo["joint"]).id
    gear = float(model.actuator_gear[aid, 0])
    if gear not in (-1, 1):
        raise SafetyError("Expected a unit signed actuator gear.")
    physical = sorted(
        gear * (motor.position_to_radians(p) + servo["offset"])
        for p in (motor.min_position, motor.max_position)
    )
    lo = max(float(model.actuator_ctrlrange[aid, 0]), physical[0])
    hi = min(float(model.actuator_ctrlrange[aid, 1]), physical[1])
    if hi - lo < 0.1:
        raise SafetyError("Insufficient calibrated flexion range.")
    data.ctrl[aid] = lo + wall_fraction * (hi - lo)
    for _ in range(2500):
        mujoco.mj_step(model, data)
    center = data.geom("haptic_tip").xpos.copy()
    ET.SubElement(
        root.find("worldbody"),
        "geom",
        name="haptic_box",
        type="box",
        pos=" ".join(map(str, center)),
        size="0.006 0.006 0.006",
        contype="2",
        conaffinity="1",
        rgba="1 0.55 0.1 0.7",
        group="0",
    )
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model.actuator_ctrlrange[aid] = [lo, hi]
    data = mujoco.MjData(model)
    reset_reference_pose(model, data)
    if data.ncon:
        raise SafetyError("Box overlaps horizontal reference; increase --wall-fraction.")
    return model, data, aid, gear, lo, hi


def create_contact_model(model, data, aid, gear, lo, hi):
    return LinkageContactModel(
        model,
        data,
        aid,
        gear,
        lo,
        hi,
        passive_joints=("j3", "j5", "j6", "j7"),
        tip_geom="haptic_tip",
        obstacle_geom="haptic_box",
        reset_pose=reset_reference_pose,
    )
