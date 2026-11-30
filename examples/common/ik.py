"""A damped-least-squares IK built on MuJoCo's own Jacobians.

The hand-rolled Jacobian in an earlier demo was the bug: it used a one-sided difference, mixed up
radians, and oscillated until the wrist joint hit its limit. MuJoCo already computes the Jacobian
of any body or site, so there is no reason to differentiate by hand.
"""

from __future__ import annotations

import mujoco
import numpy as np


def solve_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body: str,
    target: np.ndarray,
    joints: list[str],
    *,
    iters: int = 200,
    damping: float = 0.05,
    step: float = 0.25,
    tol: float = 2e-4,
) -> bool:
    """Move the listed joints so `body`'s origin reaches `target`. Returns whether it converged."""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    dof_ids = [
        model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]
        for name in joints
    ]
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    target = np.asarray(target, float)

    for _ in range(iters):
        mujoco.mj_forward(model, data)
        error = target - data.xpos[body_id]
        if float(np.linalg.norm(error)) < tol:
            return True
        mujoco.mj_jacBody(model, data, jacp, jacr, body_id)
        jac = jacp[:, dof_ids]
        # damped least squares: stable near singular configurations, which this arm has
        dq = jac.T @ np.linalg.solve(jac @ jac.T + damping**2 * np.eye(3), error)
        for dof, delta in zip(dof_ids, dq, strict=True):
            data.qpos[dof] += float(np.clip(delta * step, -0.15, 0.15))
        mujoco.mj_normalizeQuat(model, data.qpos)
    mujoco.mj_forward(model, data)
    return float(np.linalg.norm(target - data.xpos[body_id])) < 5e-3


def solve_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body: str,
    target: np.ndarray,
    axis_local: np.ndarray,
    axis_world: np.ndarray,
    joints: list[str],
    *,
    iters: int = 400,
    damping: float = 0.02,
    step: float = 0.35,
    orientation_weight: float = 0.5,
    tol: float = 2e-3,
) -> bool:
    """Position **and** tool direction, which a vertical grasp needs.

    The tool's local axis is driven to the requested world direction while its origin reaches the
    target. Without this the arm reaches the point with the tool at whatever angle the solver
    happens to leave it, and the jaws close on the cube's side.
    """
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    dof_ids = [
        model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]
        for name in joints
    ]
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    target = np.asarray(target, float)
    axis_local = np.asarray(axis_local, float)
    axis_world = np.asarray(axis_world, float)

    for _ in range(iters):
        mujoco.mj_forward(model, data)
        position_error = target - data.xpos[body_id]
        current_axis = data.xmat[body_id].reshape(3, 3) @ axis_local
        axis_error = axis_world - current_axis
        if float(np.linalg.norm(position_error)) < tol and float(np.linalg.norm(axis_error)) < 0.02:
            return True
        mujoco.mj_jacBody(model, data, jacp, jacr, body_id)
        jac = np.vstack([jacp[:, dof_ids], orientation_weight * jacr[:, dof_ids]])
        error = np.concatenate([position_error, orientation_weight * axis_error])
        dq = jac.T @ np.linalg.solve(jac @ jac.T + damping**2 * np.eye(6), error)
        for dof, delta in zip(dof_ids, dq, strict=True):
            data.qpos[dof] += float(np.clip(delta * step, -0.15, 0.15))
        mujoco.mj_normalizeQuat(model, data.qpos)
    mujoco.mj_forward(model, data)
    return (
        float(np.linalg.norm(target - data.xpos[body_id])) < 1e-2
        and float(np.linalg.norm(axis_world - data.xmat[body_id].reshape(3, 3) @ axis_local)) < 0.05
    )
