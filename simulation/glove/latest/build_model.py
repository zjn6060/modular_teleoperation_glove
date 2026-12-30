#!/usr/bin/env python3
"""Convert the latest Onshape URDF export into a closed-chain MuJoCo model."""

from __future__ import annotations

import math
import copy
import argparse
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np


HERE = Path(__file__).resolve().parent
SOURCE_URDF = HERE / "source.urdf"
OUTPUT = HERE

RENAME_JOINTS = {
    "joint_a___motor_input": "little_motor",
    "joint_a___motor_input_1": "index_motor",
    "joint_a___motor_input_2": "ring_motor",
    "joint_a___motor_input_3": "middle_motor",
    "c04_掌板上下转动_水平轴__30度": "thumb_base_pitch",
    "12_载架左右转动_随动竖轴_负30至正5度": "thumb_carrier_yaw",
    "固定ad_a_舵机输入": "thumb_motor",
}

MOTOR_ORDER = (
    "index_motor",
    "middle_motor",
    "ring_motor",
    "little_motor",
    "thumb_base_pitch",
    "thumb_carrier_yaw",
    "thumb_motor",
)

FINGER_BASE_JOINTS = {
    "食指_底座对手掌_转动",
    "中指_底座对手掌_转动",
    "无名指_底座对手掌_转动",
    "小指_底座对手掌_转动",
}

# Conservative simulation envelopes, independently swept against the exported
# passive-joint limits. These are NOT physical-servo calibration/limits.
PREVIEW_RANGES = {
    "index_motor": "-0.90 0",
    "middle_motor": "0 0.70",
    "ring_motor": "-0.90 0",
    "little_motor": "-0.09 0.55",
}


def split_rotating_horns(robot: ET.Element) -> dict[str, str]:
    """The native rigid servo library incorrectly groups horns with housings.

    Keep the exported A joint and all reference transforms. Move only the horn
    visual/inertia onto a fixed child of AB; the remaining motor group will be
    welded to its carrier in MJCF to restore the missing A-D loop.
    """
    links = {e.get("name"): e for e in robot.findall("link")}
    joints = {joint.get("name"): joint for joint in robot.findall("joint")}
    housings = {}
    for source_name, name in RENAME_JOINTS.items():
        if not source_name.startswith("joint_a___motor_input"):
            continue
        finger = name.removesuffix("_motor")
        joint = joints[source_name]
        housing_name = joint.find("child").get("link")
        housings[finger] = housing_name
        housing = links[housing_name]
        rotating_name = f"{finger}_rotating_servo_horn"
        rotating = ET.SubElement(robot, "link", {"name": rotating_name})
        for item in list(housing):
            if item.tag in ("visual", "collision", "inertial"):
                housing.remove(item)
                rotating.append(item)
        fixed = ET.SubElement(robot, "joint", {
            "name": f"{finger}_horn_to_input", "type": "fixed"})
        fixed.append(copy.deepcopy(joint.find("origin")))
        fixed.append(copy.deepcopy(joint.find("parent")))
        ET.SubElement(fixed, "child", {"link": rotating_name})
        # The middle horn retaining screw was also on the housing branch.
        if finger == "middle":
            screw = next(j for j in robot.findall("joint")
                         if j.get("name") == "fastened_1_3")
            screw.find("parent").set("link", rotating_name)
    return housings


def numbers(text: str | None, count: int) -> list[float]:
    values = [float(x) for x in (text or "").split()]
    if len(values) != count:
        raise ValueError(f"Expected {count} values, got {values!r}")
    return values


def rotate_rpy(vector: list[float], rpy: list[float]) -> list[float]:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    return [sum(rotation[i][j] * vector[j] for j in range(3)) for i in range(3)]


def collapse_cylindrical_mates(robot: ET.Element) -> list[str]:
    """Lock cylindrical translation at zero while retaining its rotation."""
    links_by_name = {link.get("name"): link for link in robot.findall("link")}
    joints = list(robot.findall("joint"))
    outgoing: dict[str, list[ET.Element]] = {}
    for joint in joints:
        outgoing.setdefault(joint.find("parent").get("link"), []).append(joint)

    collapsed: list[str] = []
    for prismatic in joints:
        if prismatic.get("type") != "prismatic":
            continue
        dummy_name = prismatic.find("child").get("link")
        dummy = links_by_name[dummy_name]
        children = outgoing.get(dummy_name, [])
        if len(children) != 1 or dummy.findall("visual") or dummy.findall("collision"):
            raise ValueError(f"Unexpected prismatic helper structure at {prismatic.get('name')}")
        hinge = children[0]
        origin = prismatic.find("origin")
        hinge_origin = hinge.find("origin")
        if any(abs(x) > 1e-12 for x in numbers(hinge_origin.get("xyz", "0 0 0"), 3)):
            raise ValueError(f"Non-zero helper hinge origin at {hinge.get('name')}")

        replacement = ET.Element(
            "joint",
            {
                "name": hinge.get("name"),
                "type": "continuous" if hinge.get("type") == "continuous" else "revolute",
            },
        )
        ET.SubElement(replacement, "parent", {"link": prismatic.find("parent").get("link")})
        ET.SubElement(replacement, "child", {"link": hinge.find("child").get("link")})
        ET.SubElement(replacement, "origin", dict(origin.attrib))
        ET.SubElement(replacement, "axis", dict(hinge.find("axis").attrib))
        limit = hinge.find("limit")
        if limit is not None:
            ET.SubElement(replacement, "limit", dict(limit.attrib))

        robot.remove(prismatic)
        robot.remove(hinge)
        robot.remove(dummy)
        robot.append(replacement)
        collapsed.append(prismatic.get("name"))
    return collapsed


def remove_loop_closures(robot: ET.Element) -> list[dict[str, object]]:
    """Remove duplicate loop links and return revolute closure metadata."""
    links_by_name = {link.get("name"): link for link in robot.findall("link")}
    closures: list[dict[str, object]] = []
    for joint in list(robot.findall("joint")):
        duplicate = joint.find("child").get("link")
        match = re.match(r"^(.*)__\d+__loop_closure$", duplicate)
        if match is None:
            continue
        actual = match.group(1)
        if actual not in links_by_name:
            raise ValueError(f"Missing physical link {actual!r} for {duplicate!r}")
        if joint.get("type") == "fixed":
            robot.remove(joint)
            robot.remove(links_by_name[duplicate])
            continue
        origin = joint.find("origin")
        closures.append(
            {
                "name": joint.get("name").replace("_loop_closure", ""),
                "body1": joint.find("parent").get("link"),
                "body2": actual,
                "xyz": numbers(origin.get("xyz", "0 0 0"), 3),
                "rpy": numbers(origin.get("rpy", "0 0 0"), 3),
                "axis": numbers(joint.find("axis").get("xyz"), 3),
            }
        )
        robot.remove(joint)
        robot.remove(links_by_name[duplicate])
    return closures


def prepare_urdf() -> tuple[Path, list[dict[str, object]], list[str], dict[str, str]]:
    urdf_path = OUTPUT / "pkg_01_full_glove/urdf/pkg_01_full_glove.urdf"
    urdf_path.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(SOURCE_URDF)
    robot = tree.getroot()

    collapsed = collapse_cylindrical_mates(robot)
    closures = remove_loop_closures(robot)
    housings = split_rotating_horns(robot)

    for joint in robot.findall("joint"):
        original_name = joint.get("name")
        if original_name in FINGER_BASE_JOINTS:
            joint.set("type", "fixed")
            for child_tag in ("axis", "limit", "dynamics"):
                child = joint.find(child_tag)
                if child is not None:
                    joint.remove(child)
        if original_name in RENAME_JOINTS:
            joint.set("name", RENAME_JOINTS[original_name])

    for mesh in robot.findall(".//mesh"):
        mesh.set("filename", f"../meshes/{Path(mesh.get('filename')).name}")

    # Keep exported inertia orientation/anisotropy, but floor tiny principal
    # moments which otherwise fail MuJoCo's numerical positive-definite check.
    # CAD masses are not physically calibrated; this remains a mechanism preview.
    for inertial in robot.findall(".//inertial"):
        mass = inertial.find("mass")
        mass.set("value", f"{max(float(mass.get('value')), 1e-8):.12g}")
        inertia = inertial.find("inertia")
        matrix = np.array([[float(inertia.get(key)) for key in row] for row in
                           (("ixx", "ixy", "ixz"), ("ixy", "iyy", "iyz"),
                            ("ixz", "iyz", "izz"))])
        values, vectors = np.linalg.eigh(matrix)
        values = np.maximum(values, 1e-12)
        if values[2] > values[0] + values[1]:
            values[:] = np.mean(values)
        matrix = (vectors * values) @ vectors.T
        for key, i, j in (("ixx", 0, 0), ("iyy", 1, 1), ("izz", 2, 2),
                          ("ixy", 0, 1), ("ixz", 0, 2), ("iyz", 1, 2)):
            inertia.set(key, f"{matrix[i, j]:.12g}")

    mujoco_extension = ET.SubElement(robot, "mujoco")
    ET.SubElement(
        mujoco_extension,
        "compiler",
        {
            "discardvisual": "false",
            "fusestatic": "false",
            "balanceinertia": "true",
            "boundmass": "1e-8",
            "boundinertia": "1e-12",
        },
    )

    with urdf_path.open("wb") as stream:
        tree.write(stream, encoding="utf-8", xml_declaration=True)
        stream.write(b"\n")
    return urdf_path, closures, collapsed, housings


def build_mjcf(urdf_path: Path, closures: list[dict[str, object]], housings: dict[str, str]) -> Path:
    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    base_path = OUTPUT / "robot_imported.xml"
    mujoco.mj_saveLastXML(str(base_path), model)

    tree = ET.parse(base_path)
    root = tree.getroot()
    root.set("model", "tactivector_latest")
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.Element("compiler")
        root.insert(0, compiler)
    compiler.set("angle", "radian")
    compiler.set("meshdir", "pkg_01_full_glove/meshes")
    compiler.set("autolimits", "true")

    default = ET.Element("default")
    default_class = ET.SubElement(default, "default", {"class": "glove"})
    ET.SubElement(default_class, "joint", {"damping": "0.01", "armature": "0.00005"})
    ET.SubElement(default_class, "position", {"kp": "5", "dampratio": "1"})
    root.insert(1, default)

    for body in root.findall(".//body"):
        body.set("childclass", "glove")
    for geom in root.findall(".//geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
        geom.set("group", "2")

    asset = root.find("asset")
    for mesh in asset.findall("mesh"):
        mesh_file = Path(mesh.get("file")).name
        mesh.set("file", mesh_file)

    option = ET.SubElement(
        root,
        "option",
        {
            "timestep": "0.001",
            "integrator": "implicitfast",
            "solver": "Newton",
            "iterations": "100",
            "tolerance": "1e-10",
            "gravity": "0 0 0",
        },
    )
    ET.SubElement(option, "flag", {"contact": "disable"})

    equality = ET.SubElement(root, "equality")
    for closure in closures:
        xyz = closure["xyz"]
        axis_parent = rotate_rpy(closure["axis"], closure["rpy"])
        norm = math.sqrt(sum(x * x for x in axis_parent))
        axis_parent = [x / norm for x in axis_parent]
        anchors = [xyz, [xyz[i] + 0.01 * axis_parent[i] for i in range(3)]]
        for index, anchor in enumerate(anchors, 1):
            ET.SubElement(
                equality,
                "connect",
                {
                    "name": f"{closure['name']}_{index}",
                    "body1": str(closure["body1"]),
                    "body2": str(closure["body2"]),
                    "anchor": " ".join(f"{x:.12g}" for x in anchor),
                    "solref": "0.002 1",
                    "solimp": "0.9999 0.99999 0.001 0.5 2",
                },
            )

    for finger, housing_name in housings.items():
        ET.SubElement(equality, "weld", {
            "name": f"{finger}_motor_housing_mount",
            "body1": housing_name,
            "body2": f"{finger}___motor_carrier_ade___native_blueprint",
            "solref": "0.002 1",
            "solimp": "0.9999 0.99999 0.001 0.5 2",
        })

    joint_by_name = {joint.get("name"): joint for joint in root.findall(".//joint")}
    actuator = ET.SubElement(root, "actuator")
    for name in MOTOR_ORDER:
        joint = joint_by_name[name]
        attrs = {
            "name": name,
            "joint": name,
            "class": "glove",
            "kp": "5",
            "dampratio": "1",
            "forcerange": "-0.5 0.5",
        }
        joint_range = PREVIEW_RANGES.get(name, joint.get("range"))
        if joint_range:
            attrs["ctrlrange"] = joint_range
        elif name.endswith("_motor"):
            attrs["ctrlrange"] = "-1.2 1.2"
        else:
            attrs["ctrlrange"] = "-1.57079632679 1.57079632679"
        ET.SubElement(actuator, "position", attrs)

    keyframe = ET.SubElement(root, "keyframe")
    nq = model.nq
    ET.SubElement(
        keyframe,
        "key",
        {
            "name": "cad_reference",
            "qpos": " ".join("0" for _ in range(nq)),
            "ctrl": " ".join("0" for _ in MOTOR_ORDER),
        },
    )

    output_path = OUTPUT / "robot.xml"
    ET.indent(tree, space="  ")
    with output_path.open("wb") as stream:
        tree.write(stream, encoding="utf-8", xml_declaration=True)
        stream.write(b"\n")
    return output_path


def main() -> None:
    global SOURCE_URDF, OUTPUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-urdf", type=Path, default=SOURCE_URDF)
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    SOURCE_URDF, OUTPUT = args.source_urdf.resolve(), args.output.resolve()
    if not (OUTPUT / "pkg_01_full_glove/meshes").is_dir():
        parser.error("The output must already contain pkg_01_full_glove/meshes from the STL export.")
    urdf_path, closures, collapsed, housings = prepare_urdf()
    output_path = build_mjcf(urdf_path, closures, housings)
    model = mujoco.MjModel.from_xml_path(str(output_path))
    print(f"wrote {output_path}")
    print(f"collapsed cylindrical helpers: {len(collapsed)}")
    print(f"loop closures: {len(closures)} ({2 * len(closures)} connect equalities)")
    print("restored motor housing mounts: 4 weld equalities")
    print(
        f"compiled: bodies={model.nbody - 1} joints={model.njnt} "
        f"actuators={model.nu} equalities={model.neq} meshes={model.nmesh}"
    )


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise
