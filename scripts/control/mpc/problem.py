# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu, Brett T. Lopez                *
# * Contact: {aaronjs, btlopez}@ucla.edu                    *
# *                                                         *
# ***********************************************************/

"""problem.py: Build the solver-agnostic MPC problem of one planning update.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from typing import Any, Protocol

import numpy as np
from orbexa.common.contracts import MPCProblem


class AffineDynamics(Protocol):
    """Prediction model ``x' = A(q) x + B u + d(q)`` over the independent variable q."""

    input_matrix: np.ndarray

    def state_matrix(self, q: float) -> np.ndarray:
        """Return A at q."""

    def disturbance(self, q: float) -> np.ndarray:
        """Return d at q."""


def _square_weight_matrix(matrix: np.ndarray, size: int) -> np.ndarray:
    """Return a weight matrix from a vector, scalar or matrix.

    A one-dimensional input becomes a diagonal matrix, a scalar becomes that scalar
    times the identity of order ``size``, and any other array is returned as given
    (as float)."""
    arr = np.asarray(matrix, dtype=float)
    if arr.ndim == 1:
        return np.diag(arr)
    if arr.ndim == 0:
        return np.eye(size) * float(arr)
    return arr


def build_mpc_problem(
    dynamics: AffineDynamics,
    *,
    initial_state: np.ndarray,
    final_state: np.ndarray,
    control_0: np.ndarray,
    start_anom: float,
    anom_step: float,
    num_steps: int,
    state_cost_matrix: np.ndarray,
    input_cost_matrix: np.ndarray,
    state_bounds: list[dict] | None = None,
    input_bounds: list[dict] | None = None,
    target_params: dict[str, Any] | None = None,
    affine_constraints: list[Any] | None = None,
    pairwise_constraints: list[dict] | None = None,
    path_half_spaces: list[tuple] | None = None,
    dynamic_tube: dict[str, Any] | None = None,
    terminal_cost_matrix: np.ndarray | None = None,
    state_reference: np.ndarray | None = None,
    input_reference: np.ndarray | None = None,
    state_initial_guess: np.ndarray | None = None,
    control_initial_guess: np.ndarray | None = None,
) -> MPCProblem:
    """Return the MPCProblem with the time-varying dynamics as callables.

    ``dynamics_matrix`` holds A at ``start_anom``. The constraints and initial guesses
    that are given, and the callables, go into ``extra_params``. Raises ValueError if
    the initial control guess is not one finite value per input.
    """
    input_matrix = np.asarray(dynamics.input_matrix)
    control_0 = np.asarray(control_0, dtype=float)
    if control_0.shape != (input_matrix.shape[1],):
        raise ValueError("Initial control guess must have one value per input")
    if not np.all(np.isfinite(control_0)):
        raise ValueError("Initial control guess must be finite")
    optional = {
        "dynamic_tube": dynamic_tube,
        "target_params": target_params or None,
        "affine_constraints": affine_constraints or None,
        "pairwise_constraints": pairwise_constraints or None,
        "path_half_spaces": path_half_spaces or None,
        "state_initial_guess": state_initial_guess,
        "control_initial_guess": control_initial_guess,
    }
    return MPCProblem(
        dynamics_matrix=dynamics.state_matrix(start_anom),
        input_matrix=input_matrix,
        state_cost_matrix=_square_weight_matrix(state_cost_matrix, len(initial_state)),
        input_cost_matrix=_square_weight_matrix(
            input_cost_matrix, input_matrix.shape[1]
        ),
        initial_state=initial_state,
        final_state=final_state,
        num_steps=num_steps,
        anom_step=anom_step,
        state_bounds=state_bounds,
        input_bounds=input_bounds,
        extra_params={
            "dynamics_callable": dynamics.state_matrix,
            "disturbance_callable": dynamics.disturbance,
            "start_anom": start_anom,
            "u_0": control_0,
        }
        | {name: value for name, value in optional.items() if value is not None},
        terminal_cost_matrix=terminal_cost_matrix,
        state_reference=state_reference,
        input_reference=input_reference,
    )
