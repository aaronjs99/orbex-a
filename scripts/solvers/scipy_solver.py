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

"""scipy_solver.py: SciPy solver backend for MPC optimization.

Copyright: Aaron John Sabu
"""

import time
from typing import Any

import numpy as np
from orbexa.common.contracts import MPCProblem, SolverResult
from orbexa.solvers.base import SolverBase
from orbexa.solvers.constraints import affine_rows, bound_arrays
from orbexa.solvers.proposals import AffinePrediction
from scipy import optimize as opt


class ScipySolver(SolverBase):
    """
    SciPy-based MPC solver using nonlinear optimization.

    The interval inputs are the unknowns and the states follow from the problem's
    one-interval maps. Affine constraints and state bounds apply at every node.

    Configuration options:
        method (str): Optimization method. Default: "SLSQP"
            Options: "SLSQP", "trust-constr", "COBYLA", "COBYQA"
        max_iter (int): Maximum iterations. Default: 1000
        ftol (float): Convergence tolerance of the method. Default: 1e-9
        disp (bool): Display output. Default: False
    """

    supported_features = frozenset({"affine_constraints"})

    def __init__(self, config: dict[str, Any] | None = None):
        """Read the SciPy method, iteration, tolerance and display options.

        Outputs:
            Raises ValueError for a method that is not listed in the class docstring.
            SciPy's other methods ignore constraints.
        """
        super().__init__(config)
        self.method = self.config.get("method", "SLSQP")
        self.max_iter = self.config.get("max_iter", 1000)
        self.ftol = self.config.get("ftol", 1e-9)
        self.disp = self.config.get("disp", False)
        # SciPy reads the name in any letter case.
        if str(self.method).lower() not in (
            "slsqp",
            "trust-constr",
            "cobyla",
            "cobyqa",
        ):
            raise ValueError(f"ScipySolver does not implement method {self.method}")
        self._prediction = None
        self._rows = None

    def setup(self, problem: MPCProblem) -> None:
        """Build the interval maps and the affine and state-bound rows."""
        super().setup(problem)
        self._prediction = AffinePrediction.from_problem(problem)
        lower, upper = bound_arrays(problem.state_bounds, problem.num_states)
        identity = np.eye(problem.num_states)
        self._rows = (
            affine_rows(problem)
            + [(identity[i], -lower[i]) for i in np.flatnonzero(lower > -np.inf)]
            + [(-identity[i], upper[i]) for i in np.flatnonzero(upper < np.inf)]
        )
        self._is_setup = True

    def _inputs(self, z: np.ndarray) -> np.ndarray:
        """Return the decision vector as interval inputs, shape (m, T-1)."""
        return z.reshape(self._problem.num_inputs, self._problem.num_steps - 1)

    def _objective(self, z: np.ndarray) -> float:
        """Quadratic cost over a dynamics-consistent rollout."""
        p = self._problem
        inputs = self._inputs(z)
        state_errors = self._prediction.rollout(inputs) - p.reference_states
        input_errors = inputs - p.reference_inputs
        cost = np.sum(state_errors * (p.state_cost_matrix @ state_errors))
        cost += np.sum(input_errors * (p.input_cost_matrix @ input_errors))
        if p.terminal_cost_matrix is not None:
            terminal_error = state_errors[:, -1]
            cost += terminal_error @ p.terminal_cost_matrix @ terminal_error
        return float(cost)

    def _margins(self, z: np.ndarray) -> np.ndarray:
        """Return normal @ x + offset for every constraint row at every node."""
        states = self._prediction.rollout(self._inputs(z))
        return np.concatenate(
            [normal @ states[: len(normal)] + offset for normal, offset in self._rows]
        )

    def solve(self) -> SolverResult:
        """Solve using SciPy optimization."""
        if not self._is_setup:
            return SolverResult(
                success=False, message="Solver not set up. Call setup() first."
            )

        p = self._problem
        intervals = p.num_steps - 1
        seed = p.extra_params.get("u_0")
        if seed is None or len(seed) != p.num_inputs:
            seed = np.zeros(p.num_inputs)
        lower, upper = bound_arrays(p.input_bounds, p.num_inputs)
        start_time = time.time()

        try:
            result = opt.minimize(
                self._objective,
                np.repeat(np.asarray(seed, dtype=float), intervals),
                method=self.method,
                bounds=opt.Bounds(
                    np.repeat(lower, intervals), np.repeat(upper, intervals)
                ),
                constraints=[{"type": "ineq", "fun": self._margins}]
                if self._rows
                else [],
                tol=self.ftol,
                options={"maxiter": self.max_iter, "disp": self.disp},
            )

            solve_time = time.time() - start_time

            if result.success:
                inputs = self._inputs(result.x)

                return SolverResult(
                    success=True,
                    state_trajectory=self._prediction.rollout(inputs),
                    control_trajectory=inputs,
                    cost=result.fun,
                    solve_time=solve_time,
                    message="Optimization successful",
                    solver_info={
                        "nit": result.get("nit"),
                        "nfev": result.nfev,
                    },
                )
            else:
                return SolverResult(
                    success=False,
                    solve_time=solve_time,
                    message=f"Optimization failed: {result.message}",
                    solver_info={"result": result},
                )

        except Exception as e:  # noqa: BLE001 - a failed solve is a result
            solve_time = time.time() - start_time
            return SolverResult(
                success=False,
                solve_time=solve_time,
                message=f"SciPy solver error: {e!s}",
            )

    def cleanup(self) -> None:
        """Clean up solver state."""
        self._prediction = None
        self._rows = None
        super().cleanup()
