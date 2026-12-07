"""Closed-linkage contact geometry independent of motors and viewer interaction."""

from __future__ import annotations

from collections.abc import Callable, Sequence

import mujoco
import numpy as np


class KinematicsError(RuntimeError):
    """The configured linkage cannot produce a consistent contact pose."""


class LinkageContactModel:
    """One-DOF geometric contact proxy for a fixed box, not force simulation.

    Solve the four passive index joints from the closed-link constraints. Locate
    the FIRST sphere/box surface intersection along flexion before hardware opens.
    Real input and preview ctrl remain unrestricted by this virtual wall; only the
    rendered pose is clamped. This avoids solver softness and discrete tunnelling.
    """

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        aid: int,
        gear: float,
        lo: float,
        hi: float,
        *,
        passive_joints: Sequence[str],
        tip_geom: str,
        obstacle_geom: str,
        reset_pose: Callable[[mujoco.MjModel, mujoco.MjData], None],
    ) -> None:
        if not model.neq or np.any(model.eq_type != mujoco.mjtEq.mjEQ_CONNECT):
            raise ValueError("This solver requires connect-only closed-linkage constraints.")
        if gear not in (-1, 1) or not np.isfinite(lo) or not np.isfinite(hi) or lo >= hi:
            raise ValueError(
                "Contact geometry requires signed unit gear and a finite motion range."
            )
        if not passive_joints or len(passive_joints) != len(set(passive_joints)):
            raise ValueError("Configure a nonempty set of unique passive joint names.")
        self.model, self.aid, self.gear = model, aid, gear
        self.lo, self.hi = lo, hi
        self.qadr = model.jnt_qposadr[model.actuator_trnid[aid, 0]]
        self.passive = [model.jnt_qposadr[model.joint(name).id] for name in passive_joints]
        self.work = mujoco.MjData(model)
        self.reset_pose = reset_pose
        self.reset_pose(model, self.work)
        self.reference = self.work.qpos.copy()
        self.tip, self.box = model.geom(tip_geom).id, model.geom(obstacle_geom).id
        if (
            model.geom_type[self.tip] != mujoco.mjtGeom.mjGEOM_SPHERE
            or model.geom_type[self.box] != mujoco.mjtGeom.mjGEOM_BOX
        ):
            raise ValueError("Contact geometry requires a spherical tip and box obstacle.")
        self.samples = [lo]
        self.poses = [self.pose(lo, self.reference)]
        if self.gap(self.poses[0]) <= 0:
            raise KinematicsError("Virtual wall overlaps horizontal reference.")
        # A dense monotonic sweep brackets the first contact, not a far-side exit.
        for target in np.linspace(lo, hi, 161)[1:]:
            pose = self.pose(target, self.poses[-1])
            if self.gap(pose) <= 0:
                low, high = self.samples[-1], target
                safe_pose = self.poses[-1]
                for _ in range(18):
                    middle = (low + high) / 2
                    candidate = self.pose(middle, safe_pose)
                    if self.gap(candidate) > 1e-7:
                        low, safe_pose = middle, candidate
                    else:
                        high = middle
                self.boundary = low
                self.samples.append(low)
                self.poses.append(safe_pose)
                break
            self.samples.append(target)
            self.poses.append(pose)
        else:
            raise KinematicsError(
                "No geometric contact within calibrated travel; move the virtual box."
            )
        self.samples = np.asarray(self.samples)
        self.poses = np.asarray(self.poses)
        self.reset_pose(model, data)

    def pose(self, target: float, seed: np.ndarray) -> np.ndarray:
        d, m = self.work, self.model
        d.qpos[:] = self.reference
        d.qpos[self.passive] = seed[self.passive]
        d.qpos[self.qadr] = target / self.gear
        d.qvel[:] = 0
        # All connect equality residuals come first in this model; contact and
        # limit residuals are deliberately excluded from the kinematic solve.
        count = m.neq * 3
        for _ in range(20):
            mujoco.mj_forward(m, d)
            error = d.efc_pos[:count].copy()
            if np.max(np.abs(error)) < 1e-9:
                return d.qpos.copy()
            jac = np.empty((count, len(self.passive)))
            for column, index in enumerate(self.passive):
                original = d.qpos[index]
                d.qpos[index] += 1e-6
                mujoco.mj_forward(m, d)
                jac[:, column] = (d.efc_pos[:count] - error) / 1e-6
                d.qpos[index] = original
            step = np.linalg.lstsq(jac, -error, rcond=None)[0]
            d.qpos[self.passive] += np.clip(step, -0.15, 0.15)
        raise KinematicsError("Closed linkage kinematic solve failed; feedback unavailable.")

    def gap(self, pose: np.ndarray) -> float:
        d, m = self.work, self.model
        d.qpos[:] = pose
        mujoco.mj_forward(m, d)
        local = d.geom_xmat[self.box].reshape(3, 3).T @ (
            d.geom_xpos[self.tip] - d.geom_xpos[self.box]
        )
        delta = np.abs(local) - m.geom_size[self.box]
        return float(
            np.linalg.norm(np.maximum(delta, 0)) + min(np.max(delta), 0) - m.geom_size[self.tip, 0]
        )

    def render(self, data: mujoco.MjData, requested: float, dt: float = 0.008) -> float:
        if not np.isfinite(requested) or not np.isfinite(dt) or dt <= 0:
            raise ValueError("Contact rendering requires a finite target and positive timestep.")
        target = float(np.clip(requested, self.lo, self.boundary))
        if target >= self.boundary:
            pose = self.poses[-1]
        else:
            i = min(np.searchsorted(self.samples, target, side="right") - 1, len(self.samples) - 2)
            fraction = (target - self.samples[i]) / (self.samples[i + 1] - self.samples[i])
            seed = self.poses[i] + fraction * (self.poses[i + 1] - self.poses[i])
            pose = self.pose(target, seed)
        if self.gap(pose) < -1e-7:
            raise KinematicsError("Virtual wall geometric penetration; releasing.")
        data.qpos[:] = pose
        data.qvel[:] = 0
        data.qacc_warmstart[:] = 0
        data.qfrc_applied[:] = 0
        data.xfrc_applied[:] = 0
        data.time += dt
        mujoco.mj_forward(self.model, data)
        return target
