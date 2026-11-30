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


def solve_site(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site: str,
    target: np.ndarray,
    axis_local: np.ndarray,
    axis_world: np.ndarray,
    joints: list[str],
    *,
    iters: int = 400,
    damping: float = 0.02,
    step: float = 0.35,
    orientation_weight: float = 0.35,
    tol: float = 2e-3,
) -> bool:
    """Pose IK for a *site*, which is how a URDF-derived model exposes its tool centre point."""
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site)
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
        position_error = target - data.site_xpos[site_id]
        current_axis = data.site_xmat[site_id].reshape(3, 3) @ axis_local
        axis_error = axis_world - current_axis
        if float(np.linalg.norm(position_error)) < tol and float(np.linalg.norm(axis_error)) < 0.03:
            return True
        mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
        jac = np.vstack([jacp[:, dof_ids], orientation_weight * jacr[:, dof_ids]])
        error = np.concatenate([position_error, orientation_weight * axis_error])
        dq = jac.T @ np.linalg.solve(jac @ jac.T + damping**2 * np.eye(6), error)
        for dof, delta in zip(dof_ids, dq, strict=True):
            data.qpos[dof] += float(np.clip(delta * step, -0.12, 0.12))
        mujoco.mj_normalizeQuat(model, data.qpos)
    mujoco.mj_forward(model, data)
    return float(np.linalg.norm(target - data.site_xpos[site_id])) < 8e-3


def solve_scipy(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body: str,
    target: np.ndarray,
    joints: list[str],
    *,
    axis_local: np.ndarray | None = None,
    axis_world: np.ndarray | None = None,
    rest: np.ndarray | None = None,
    rest_weight: float = 0.02,
) -> bool:
    """Least-squares IK that does not wander.

    Damped least squares was enough for a five-joint arm, where a redundant chain has no freedom to
    spare. On a seven-joint one it drifts into whatever configuration the descent happened to reach
    -- the fingertip ended up a metre up and behind the shoulder. A bounded least-squares solve with
    a weak pull towards a rest pose is both stabler and easier to explain.
    """
    from scipy.optimize import least_squares

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    adr = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in joints
    ]
    lo = np.array(
        [model.jnt_range[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)][0] for n in joints]
    )
    hi = np.array(
        [model.jnt_range[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)][1] for n in joints]
    )
    x0 = np.clip(np.array([data.qpos[a] for a in adr]), lo, hi)
    target = np.asarray(target, float)
    rest = x0 if rest is None else np.asarray(rest, float)

    def apply(x: np.ndarray) -> None:
        for a, v in zip(adr, x, strict=True):
            data.qpos[a] = v
        mujoco.mj_forward(model, data)

    def residuals(x: np.ndarray) -> np.ndarray:
        apply(x)
        out = [target - data.xpos[body_id]]
        if axis_local is not None and axis_world is not None:
            axis = data.xmat[body_id].reshape(3, 3) @ np.asarray(axis_local, float)
            out.append(0.5 * (np.asarray(axis_world, float) - axis))
        out.append(rest_weight * (x - rest))
        return np.concatenate(out)

    solution = least_squares(residuals, x0, bounds=(lo, hi), max_nfev=800, xtol=1e-8, ftol=1e-8)
    apply(solution.x)
    return float(np.linalg.norm(target - data.xpos[body_id])) < 5e-3


def solve_site_scipy(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site: str,
    target: np.ndarray,
    joints: list[str],
    *,
    axis_local: np.ndarray | None = None,
    axis_world: np.ndarray | None = None,
    orientation_weight: float = 0.5,
    rest_weight: float = 0.01,
) -> bool:
    """Bounded least squares for a site, with an optional tool-direction term."""
    from scipy.optimize import least_squares

    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site)
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in joints]
    adr = [model.jnt_qposadr[j] for j in jids]
    lo = np.array([model.jnt_range[j][0] for j in jids])
    hi = np.array([model.jnt_range[j][1] for j in jids])
    x0 = np.clip(np.array([data.qpos[a] for a in adr]), lo, hi)
    target = np.asarray(target, float)

    def apply(x: np.ndarray) -> None:
        for a, v in zip(adr, x, strict=True):
            data.qpos[a] = v
        mujoco.mj_forward(model, data)

    def residuals(x: np.ndarray) -> np.ndarray:
        apply(x)
        parts = [target - data.site_xpos[site_id]]
        if axis_local is not None and axis_world is not None:
            axis = data.site_xmat[site_id].reshape(3, 3) @ np.asarray(axis_local, float)
            parts.append(orientation_weight * (np.asarray(axis_world, float) - axis))
        parts.append(rest_weight * (x - x0))
        return np.concatenate(parts)

    solution = least_squares(residuals, x0, bounds=(lo, hi), max_nfev=600, xtol=1e-9, ftol=1e-9)
    apply(solution.x)
    return float(np.linalg.norm(target - data.site_xpos[site_id])) < 6e-3
