"""constraints.py: Readers of the constraints an MPC problem declares, shared by the solver backends.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.common.geometry.algebra import tait_bryan_to_rotation_matrix

# Entries of extra_params that every backend reads, or may ignore without solving a
# different problem: the dynamics, the start anomaly and the initial guesses.
COMMON_PARAMETERS = frozenset(
    {
        "control_initial_guess",
        "disturbance_callable",
        "disturbance_vector",
        "dynamics_callable",
        "start_anom",
        "state_initial_guess",
        "u_0",
    }
)


def declared_features(problem):
    """Return the names of the extra_params entries that change the problem.

    An entry counts when it is outside COMMON_PARAMETERS and is not None or False. An
    empty target or an empty list of constraints declares nothing.
    """
    return {
        name
        for name, value in problem.extra_params.items()
        if name not in COMMON_PARAMETERS
        and value is not None
        and value is not False
        and not (isinstance(value, (dict, list, tuple)) and len(value) == 0)
    }


def bound_arrays(bounds, count):
    """Return the lower and upper limits of count components as two arrays.

    Inputs:
        bounds: One mapping per component with the optional entries "lower" and
            "upper", or None. A missing mapping, entry or value sets no limit.
    Outputs:
        Two arrays of length count with -inf and inf where there is no limit. Raises
        ValueError for more mappings than components, a NaN or lower > upper.
    """
    bounds = bounds or []
    lower, upper = np.full(count, -np.inf), np.full(count, np.inf)
    if len(bounds) > count:
        raise ValueError(f"{len(bounds)} bounds are declared for {count} components")
    for i, bound in enumerate(bounds):
        if bound.get("lower") is not None:
            lower[i] = float(bound["lower"])
        if bound.get("upper") is not None:
            upper[i] = float(bound["upper"])
    if not np.all(lower <= upper):
        raise ValueError("Each bound needs numbers with lower <= upper")
    return lower, upper


def affine_rows(problem):
    """Return (normal, offset) for each constraint normal @ x[:len(normal)] + offset >= 0.

    A constraint is a mapping with these two entries or an object with the attributes.
    Raises ValueError for a nonfinite value or a normal longer than the state.
    """
    rows = []
    for constraint in problem.extra_params.get("affine_constraints") or []:
        if hasattr(constraint, "normal"):
            normal, offset = constraint.normal, constraint.offset
        else:
            normal, offset = constraint["normal"], constraint["offset"]
        normal, offset = np.asarray(normal, dtype=float), float(offset)
        if (
            normal.ndim != 1
            or len(normal) > problem.num_states
            or not np.all(np.isfinite(normal))
            or not np.isfinite(offset)
        ):
            raise ValueError(
                "Affine constraint normal/offset have invalid shape or values"
            )
        rows.append((normal, offset))
    return rows


def pairwise_rows(problem):
    """Return (positions, tube radii, separation) for each neighbouring chaser.

    Outputs:
        Per neighbour, its center at every node with shape (num_steps, 3) in m, its
        tube radius at every node with shape (num_steps,) in m, and the minimum
        separation in m before any tube radius is added. Raises ValueError for a wrong
        shape or a negative or nonfinite value.
    """
    rows = []
    for pair in problem.extra_params.get("pairwise_constraints") or []:
        positions = np.asarray(pair["reference_positions"], dtype=float)
        if positions.shape == (3,):
            positions = np.tile(positions, (problem.num_steps, 1))
        radii = np.broadcast_to(
            np.asarray(pair.get("tube_radius", 0.0), dtype=float), (problem.num_steps,)
        )
        separation = float(pair["min_separation"])
        if (
            positions.shape != (problem.num_steps, 3)
            or not np.all(np.isfinite(positions))
            or not np.all(np.isfinite(radii))
            or np.any(radii < 0)
            or not np.isfinite(separation)
            or separation < 0
        ):
            raise ValueError(
                "Pairwise reference_positions/tube_radius have invalid shape or values"
            )
        rows.append((positions, radii, separation))
    return rows


def half_space_rows(problem):
    """Return (normals, offsets) for each family of half-spaces of the path itself.

    Outputs: one half-space per node, normals[k] @ position[k] >= offsets[k] in m,
    without any tube width; shapes (num_steps, 3) and (num_steps,). Raises ValueError
    for a wrong shape or a nonfinite value.
    """
    rows = []
    for normals, offsets in problem.extra_params.get("path_half_spaces") or []:
        normals, offsets = np.asarray(normals, float), np.asarray(offsets, float)
        if (
            normals.shape != (problem.num_steps, 3)
            or offsets.shape != (problem.num_steps,)
            or not np.all(np.isfinite(normals))
            or not np.all(np.isfinite(offsets))
        ):
            raise ValueError("Path half-spaces have invalid shape or values")
        rows.append((normals, offsets))
    return rows


def target_poses(problem):
    """Return the target center and its body-to-LVLH rotation at every node.

    The rotations come from rotation_matrices, else from the Tait-Bryan angles in
    orientations, else from orientation (rad) turning at the constant angular_velocity
    per unit of the independent variable.

    Outputs:
        The center with shape (3,) in m and the rotations with shape (num_steps, 3, 3).
        Raises ValueError for a wrong shape, a nonfinite value or an improper rotation.
    """
    target = problem.extra_params.get("target_params") or {}
    center = np.asarray(target.get("center", np.zeros(3)), dtype=float)
    if center.shape != (3,) or not np.all(np.isfinite(center)):
        raise ValueError("Target center must be a finite three-vector")
    rotations = target.get("rotation_matrices")
    orientations = target.get("orientations")
    if rotations is None:
        if orientations is None:
            angles = np.asarray(target.get("orientation", np.zeros(3)), dtype=float)
            rates = np.asarray(target.get("angular_velocity", np.zeros(3)), dtype=float)
            orientations = (
                angles[None, :]
                + np.arange(problem.num_steps)[:, None]
                * problem.anom_step
                * rates[None, :]
            )
        orientations = np.asarray(orientations, dtype=float)
        if orientations.shape != (problem.num_steps, 3):
            raise ValueError("target orientations must have shape (T,3)")
        rotations = np.array([tait_bryan_to_rotation_matrix(a) for a in orientations])
    rotations = np.asarray(rotations, dtype=float)
    if rotations.shape != (problem.num_steps, 3, 3) or not np.all(
        np.isfinite(rotations)
    ):
        raise ValueError("target rotation_matrices must have shape (T,3,3)")
    if not np.allclose(
        rotations.transpose(0, 2, 1) @ rotations, np.eye(3), atol=1e-7
    ) or not np.allclose(np.linalg.det(rotations), 1.0, atol=1e-7):
        raise ValueError("Target rotation matrices must be proper orthogonal matrices")
    return center, rotations
