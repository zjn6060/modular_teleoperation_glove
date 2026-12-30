#!/usr/bin/env python3
"""Reproducible, hardware-free validation of the latest CAD glove.

This checks kinematics and numerical stability, not calibrated dynamics or
collision clearance. Run directly or import ``validate_model`` from pytest.
Only NumPy and MuJoCo are required beyond the Python standard library.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


DEFAULT_SCENE = Path(__file__).with_name("scene.xml")
ACTUATORS = (
    "index_motor", "middle_motor", "ring_motor", "little_motor",
    "thumb_base_pitch", "thumb_carrier_yaw", "thumb_motor",
)
# These are reference-relative simulation ranges, not hardware servo angles.
VALIDATED_RANGES = np.array([
    [-0.90, 0.0], [0.0, 0.70], [-0.90, 0.0], [-0.09, 0.55],
    [-1.0472, 0.0], [-0.610865, 0.0], [-0.175077, 1.21899],
])
FINGERS = ("index", "middle", "ring", "little")
TOLERANCES = {
    "rest_equality": 1e-8,
    "rest_geometry_position_m": 1e-6,
    "rest_geometry_rotation_rad": 1e-5,
    "settled_connect_m": 5e-6,
    "settled_weld_translation_m": 2e-6,
    "housing_position_m": 2e-6,
    "housing_rotation_rad": 2e-5,
    "motor_tracking_rad": 2e-3,
    "passive_limit_violation_rad": 1e-4,
    "settled_velocity_rad_s": 1e-3,
}


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def _id(model: mujoco.MjModel, kind: mujoco.mjtObj, name: str) -> int:
    result = mujoco.mj_name2id(model, kind, name)
    _require(result >= 0, f"Missing {kind.name}: {name}")
    return result


def _housing_weld(model: mujoco.MjModel, finger: str) -> tuple[int, int]:
    weld = _id(model, mujoco.mjtObj.mjOBJ_EQUALITY, f"{finger}_motor_housing_mount")
    carrier = _id(model, mujoco.mjtObj.mjOBJ_BODY, f"{finger}___motor_carrier_ade___native_blueprint")
    _require(model.eq_type[weld] == mujoco.mjtEq.mjEQ_WELD and model.eq_obj2id[weld] == carrier,
             f"{finger}: motor housing must be welded to its carrier")
    return int(model.eq_obj1id[weld]), carrier


def _angle(rotation: np.ndarray) -> float:
    return float(np.arccos(np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0)))


def _pose(position: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    result = np.eye(4)
    result[:3, 3] = position
    result[:3, :3] = rotation.reshape(3, 3)
    return result


def _quaternion_rotation(quaternion: np.ndarray) -> np.ndarray:
    result = np.empty(9)
    mujoco.mju_quat2Mat(result, quaternion)
    return result.reshape(3, 3)


def _urdf_origin(element: ET.Element) -> np.ndarray:
    origin = element.find("origin")
    if origin is None:
        return np.eye(4)
    position = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    roll, pitch, yaw = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])
    return _pose(position, rotation)


def _urdf_reference(path: Path) -> tuple[ET.Element, dict[str, np.ndarray]]:
    robot = ET.parse(path).getroot()
    incoming = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    poses: dict[str, np.ndarray] = {}
    visiting: set[str] = set()

    def world(name: str) -> np.ndarray:
        if name not in poses:
            _require(name not in visiting, f"URDF tree cycle at {name}")
            visiting.add(name)
            joint = incoming.get(name)
            poses[name] = (np.eye(4) if joint is None else
                           world(joint.find("parent").get("link")) @ _urdf_origin(joint))
            visiting.remove(name)
        return poses[name]

    for link in robot.findall("link"):
        world(link.get("name"))
    return robot, poses


def reset_reference(model: mujoco.MjModel) -> mujoco.MjData:
    data = mujoco.MjData(model)
    key = _id(model, mujoco.mjtObj.mjOBJ_KEY, "cad_reference")
    mujoco.mj_resetDataKeyframe(model, data, key)
    mujoco.mj_forward(model, data)
    return data


def validate_structure(model: mujoco.MjModel) -> dict:
    names = tuple(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
                  for i in range(model.nu))
    _require(names == ACTUATORS, f"Expected seven ordered actuators; got {names}")
    _require(model.neq == 14, f"Expected 14 equalities; got {model.neq}")
    connections = int(np.sum(model.eq_type == mujoco.mjtEq.mjEQ_CONNECT))
    welds = int(np.sum(model.eq_type == mujoco.mjtEq.mjEQ_WELD))
    _require((connections, welds) == (10, 4), "Expected ten connects and four motor-housing welds")
    _require(bool(np.all(model.actuator_ctrllimited)), "Every actuator must have a control range")
    ranges = model.actuator_ctrlrange
    _require(bool(np.all(ranges[:, 0] >= VALIDATED_RANGES[:, 0] - 1e-8) and
                  np.all(ranges[:, 1] <= VALIDATED_RANGES[:, 1] + 1e-8)),
             f"Control ranges exceed swept, validated envelope: {ranges.tolist()}")
    _require(bool(np.all(ranges[:, 0] <= 0) and np.all(ranges[:, 1] >= 0)),
             "CAD zero must be within every control range")
    _require(len(set(model.actuator_trnid[:, 0].tolist())) == 7,
             "Actuators must control seven distinct joints")
    reset_reference(model)
    return {
        "bodies_including_world": int(model.nbody), "joints": int(model.njnt),
        "actuators": list(names), "equalities": int(model.neq),
        "connects": connections, "welds": welds, "ctrlrange_rad": ranges.tolist(),
    }


def validate_rest_geometry(model: mujoco.MjModel, source_path: Path,
                           prepared_path: Path) -> dict:
    """Compare CAD frames and actual mesh poses, including the relocated horns."""
    source, source_poses = _urdf_reference(source_path)
    _, prepared_poses = _urdf_reference(prepared_path)
    data = reset_reference(model)
    body_errors: list[tuple[float, float]] = []
    visual_errors: list[tuple[float, float]] = []
    source_visuals = 0
    for name, expected in prepared_poses.items():
        bid = _id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        actual = _pose(data.xpos[bid], data.xmat[bid])
        body_errors.append((float(np.linalg.norm(expected[:3, 3] - actual[:3, 3])),
                            _angle(expected[:3, :3].T @ actual[:3, :3])))

    horn_destinations = {
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, _housing_weld(model, finger)[0]):
        f"{finger}_rotating_servo_horn" for finger in FINGERS
    }
    for link in source.findall("link"):
        name = link.get("name")
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            _require(mesh is not None, f"Expected exported mesh visual for {name}")
            _require(np.allclose(np.fromstring(mesh.get("scale", "1 1 1"), sep=" "), 1),
                     f"Unsupported mesh scale on source visual {name}")
            source_visuals += 1
            target_body = horn_destinations.get(name, name)
            bid = _id(model, mujoco.mjtObj.mjOBJ_BODY, target_body)
            mesh_name = Path(mesh.get("filename")).stem
            candidates = []
            for gid in range(model.body_geomadr[bid], model.body_geomadr[bid] + model.body_geomnum[bid]):
                if model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
                    continue
                mid = int(model.geom_dataid[gid])
                if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid) == mesh_name:
                    candidates.append((gid, mid))
            _require(len(candidates) == 1, f"Expected one {mesh_name} visual on {target_body}")
            gid, mid = candidates[0]
            # MuJoCo recenters mesh vertices in principal-axis coordinates.
            # Undo that compiler transform before comparing to the CAD visual.
            compiler_pose = _pose(model.mesh_pos[mid], _quaternion_rotation(model.mesh_quat[mid]))
            actual = _pose(data.geom_xpos[gid], data.geom_xmat[gid]) @ np.linalg.inv(compiler_pose)
            expected = source_poses[name] @ _urdf_origin(visual)
            visual_errors.append((float(np.linalg.norm(expected[:3, 3] - actual[:3, 3])),
                                  _angle(expected[:3, :3].T @ actual[:3, :3])))

    _require(source_visuals > 100, "Unexpectedly incomplete source CAD assembly")
    position_error = max(item[0] for item in body_errors + visual_errors)
    angle_error = max(item[1] for item in body_errors + visual_errors)
    _require(position_error < TOLERANCES["rest_geometry_position_m"],
             f"CAD rest-pose translation changed by {position_error:g} m")
    _require(angle_error < TOLERANCES["rest_geometry_rotation_rad"],
             f"CAD rest-pose rotation changed by {angle_error:g} rad")
    return {
        "prepared_body_frames_checked": len(body_errors), "source_mesh_poses_checked": source_visuals,
        "max_position_error_m": position_error, "max_rotation_error_rad": angle_error,
        "omitted_source_helper_links": sorted(set(source_poses) - set(prepared_poses)),
    }


def _equality_metrics(model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, float]:
    metrics = {"connect_m": 0.0, "weld_translation_m": 0.0, "weld_rotation": 0.0}
    mask = data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY
    for eq in range(model.neq):
        values = np.abs(data.efc_pos[mask & (data.efc_id == eq)])
        if not len(values):
            continue
        if model.eq_type[eq] == mujoco.mjtEq.mjEQ_CONNECT:
            metrics["connect_m"] = max(metrics["connect_m"], float(np.max(values)))
        elif model.eq_type[eq] == mujoco.mjtEq.mjEQ_WELD:
            metrics["weld_translation_m"] = max(metrics["weld_translation_m"], float(np.max(values[:3])))
            metrics["weld_rotation"] = max(metrics["weld_rotation"], float(np.max(values[3:])))
    return metrics


def _check_numeric_state(data: mujoco.MjData, scenario: str) -> None:
    _require(all(np.isfinite(value).all() for value in (data.qpos, data.qvel, data.qacc)),
             f"{scenario}: non-finite simulator state")
    _require(not np.any(data.warning.number),
             f"{scenario}: MuJoCo warnings {data.warning.number.tolist()}")


def _housing_poses(model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, np.ndarray]:
    result = {}
    for finger in FINGERS:
        housing, carrier = _housing_weld(model, finger)
        result[finger] = np.linalg.inv(_pose(data.xpos[carrier], data.xmat[carrier])) @ \
            _pose(data.xpos[housing], data.xmat[housing])
    return result


def _settled_metrics(model: mujoco.MjModel, data: mujoco.MjData, target: np.ndarray,
                     baseline_housings: dict[str, np.ndarray], name: str) -> dict:
    _check_numeric_state(data, name)
    equality = _equality_metrics(model, data)
    _require(equality["connect_m"] < TOLERANCES["settled_connect_m"],
             f"{name}: connect residual {equality}")
    _require(equality["weld_translation_m"] < TOLERANCES["settled_weld_translation_m"],
             f"{name}: weld translation residual {equality}")
    motor_qpos = data.qpos[model.jnt_qposadr[model.actuator_trnid[:, 0]]]
    tracking = float(np.max(np.abs(motor_qpos - target)))
    _require(tracking < TOLERANCES["motor_tracking_rad"], f"{name}: motor error {tracking:g} rad")
    violation = 0.0
    for joint in np.flatnonzero(model.jnt_limited):
        value = float(data.qpos[model.jnt_qposadr[joint]])
        low, high = model.jnt_range[joint]
        violation = max(violation, float(low - value), float(value - high))
    _require(violation < TOLERANCES["passive_limit_violation_rad"],
             f"{name}: CAD joint-limit violation {violation:g} rad")
    housing_position = housing_angle = 0.0
    for finger, actual in _housing_poses(model, data).items():
        expected = baseline_housings[finger]
        housing_position = max(housing_position, float(np.linalg.norm(actual[:3, 3] - expected[:3, 3])))
        housing_angle = max(housing_angle, _angle(expected[:3, :3].T @ actual[:3, :3]))
    _require(housing_position < TOLERANCES["housing_position_m"],
             f"{name}: housing moved {housing_position:g} m relative to carrier")
    _require(housing_angle < TOLERANCES["housing_rotation_rad"],
             f"{name}: housing rotated {housing_angle:g} rad relative to carrier")
    velocity = float(np.max(np.abs(data.qvel)))
    _require(velocity < TOLERANCES["settled_velocity_rad_s"],
             f"{name}: did not settle, velocity {velocity:g} rad/s")
    return {
        "name": name, "target_rad": target.tolist(), "actual_rad": motor_qpos.tolist(),
        "motor_tracking_error_rad": tracking, "cad_limit_violation_rad": max(0.0, violation),
        "housing_position_error_m": housing_position, "housing_rotation_error_rad": housing_angle,
        "max_velocity_rad_s": velocity, "equality": equality,
    }


def _scenario(model: mujoco.MjModel, target: np.ndarray, name: str,
              ramp_seconds: float = 1.5, settle_seconds: float = 2.5,
              data: mujoco.MjData | None = None) -> tuple[dict, mujoco.MjData]:
    reference = reset_reference(model)
    data = reference if data is None else data
    housings = _housing_poses(model, reference)
    start_control = data.ctrl.copy()
    peak = {"connect_m": 0.0, "weld_translation_m": 0.0, "weld_rotation": 0.0}
    ramp_steps = int(round(ramp_seconds / model.opt.timestep))
    settle_steps = int(round(settle_seconds / model.opt.timestep))
    # Sampling every 20 ms keeps the validator fast. Peak values are reported,
    # not asserted as exact per-step maxima; all settled residuals are checked.
    block = max(1, int(round(0.02 / model.opt.timestep)))
    elapsed = 0
    while elapsed < ramp_steps + settle_steps:
        steps = min(block, ramp_steps + settle_steps - elapsed)
        fraction = min(1.0, (elapsed + steps) / max(1, ramp_steps))
        data.ctrl[:] = start_control + (target - start_control) * fraction
        mujoco.mj_step(model, data, nstep=steps)
        _check_numeric_state(data, name)
        for key, value in _equality_metrics(model, data).items():
            peak[key] = max(peak[key], value)
        elapsed += steps
    mujoco.mj_forward(model, data)
    result = _settled_metrics(model, data, target, housings, name)
    result["sampled_transient_equality_peak"] = peak
    return result, data


def validate_dynamics(model: mujoco.MjModel) -> dict:
    reference = reset_reference(model)
    rest_equality = _equality_metrics(model, reference)
    _require(max(rest_equality.values()) < TOLERANCES["rest_equality"],
             f"CAD reference violates constraints: {rest_equality}")
    zero = np.zeros(model.nu)
    idle, _ = _scenario(model, zero, "idle_10_seconds", ramp_seconds=0, settle_seconds=10)
    motions = []
    for actuator, name in enumerate(ACTUATORS):
        low, high = model.actuator_ctrlrange[actuator]
        endpoint = low if abs(low) > abs(high) else high
        target = zero.copy()
        target[actuator] = math.copysign(min(0.2, abs(endpoint)), endpoint)
        result, data = _scenario(model, target, f"motion_{name}")
        finger = name.split("_", 1)[0]
        tip = _id(model, mujoco.mjtObj.mjOBJ_BODY, f"doglove_{finger}_distal_m3")
        displacement = float(np.linalg.norm(data.xpos[tip] - reference.xpos[tip]))
        _require(displacement > 1e-4, f"{name}: fingertip did not move ({displacement:g} m)")
        result["fingertip_displacement_m"] = displacement
        motions.append(result)
    endpoints = []
    for actuator, name in enumerate(ACTUATORS):
        for side, endpoint in zip(("lower", "upper"), model.actuator_ctrlrange[actuator]):
            if abs(endpoint) < 1e-12:
                continue  # Zero endpoints are covered by idle/reference.
            target = zero.copy()
            target[actuator] = endpoint
            result, _ = _scenario(model, target, f"endpoint_{name}_{side}")
            endpoints.append(result)
    combined = []
    for side, targets in (("lower", model.actuator_ctrlrange[:, 0]),
                          ("upper", model.actuator_ctrlrange[:, 1])):
        result, _ = _scenario(model, targets.copy(), f"combined_{side}")
        combined.append(result)
    # Finger flexion has mixed signs, so all-lower/all-upper alone do not
    # exercise simultaneous full flexion of all four fingers.
    ranges = model.actuator_ctrlrange
    targets = np.where(np.abs(ranges[:, 0]) > np.abs(ranges[:, 1]), ranges[:, 0], ranges[:, 1])
    result, flexed = _scenario(model, targets, "combined_full_flexion")
    combined.append(result)
    returned, data = _scenario(model, zero, "return_to_cad_reference", data=flexed)
    return_error = 0.0
    for finger in (*FINGERS, "thumb"):
        tip = _id(model, mujoco.mjtObj.mjOBJ_BODY, f"doglove_{finger}_distal_m3")
        return_error = max(return_error, float(np.linalg.norm(data.xpos[tip] - reference.xpos[tip])))
    _require(return_error < 5e-6, f"Fingertip pivots did not return to CAD pose: {return_error:g} m")
    returned["fingertip_pivot_return_error_m"] = return_error
    return {"rest_equality": rest_equality, "idle": idle, "motions": motions,
            "endpoints": endpoints, "combined": combined, "return_to_reference": returned}


def validate_model(scene_path: Path = DEFAULT_SCENE, source_path: Path | None = None,
                   prepared_path: Path | None = None) -> dict:
    scene_path = Path(scene_path).resolve()
    directory = scene_path.parent
    source_path = Path(source_path) if source_path is not None else directory / "source.urdf"
    prepared_path = (Path(prepared_path) if prepared_path is not None else
                     directory / "pkg_01_full_glove/urdf/pkg_01_full_glove.urdf")
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    structure = validate_structure(model)
    geometry = validate_rest_geometry(model, source_path, prepared_path)
    dynamics = validate_dynamics(model)
    return {
        "status": "passed", "mujoco_version": mujoco.__version__, "scene": str(scene_path),
        "scope": "CAD rest geometry, closed-chain kinematics, numerical stability; not calibrated dynamics or collision clearance",
        "tolerances": TOLERANCES, "structure": structure, "rest_geometry": geometry,
        "dynamics": dynamics,
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    parser.add_argument("--source", type=Path, help="Raw exported URDF (defaults beside scene)")
    parser.add_argument("--prepared", type=Path, help="Prepared URDF (defaults to packaged URDF)")
    parser.add_argument("--output", "--outputJSON", type=Path, help="Also save the JSON report to this path")
    args = parser.parse_args(argv)
    report = validate_model(args.scene, args.source, args.prepared)
    text = json.dumps(report, indent=2, ensure_ascii=False)
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
