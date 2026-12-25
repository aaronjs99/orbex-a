# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu                                *
# * Contact: aaronjs@ucla.edu                               *
# *                                                         *
# ***********************************************************/

"""casadi_solver.py: CasADi solver backend for MPC optimization.

Note: Requires casadi package. Install with: pip install casadi

Copyright: Aaron John Sabu
"""

import threading
import time
import traceback
from typing import Any

import numpy as np

try:
    import casadi

    CASADI_AVAILABLE = True
except ImportError:
    CASADI_AVAILABLE = False
    casadi = None

from orbexa.common.contracts import MPCProblem, SolverResult
from orbexa.solvers.base import SolverBase
from orbexa.solvers.constraints import affine_rows, bound_arrays
from orbexa.solvers.proposals import AffinePrediction
from orbexa.solvers.tube.casadi_model import CasadiModel
from orbexa.solvers.tube.program import DynamicTubeProgram


class CasadiSolver(SolverBase):
    """
    CasADi-based MPC solver using multiple shooting.

    A problem with a dynamic_tube entry goes to DynamicTubeProgram, which reads its
    own options. For any other problem the shooting equations are the one-interval maps
    of the problem, and affine constraints and bounds apply at every node.

    CasADi expressions share constants without a thread lock. ``solve_problem``
    therefore lets one thread at a time build, solve and release a problem.

    Configuration options:
        nlp_solver (str): NLP solver. Default: "ipopt"
            Options: "ipopt", "sqpmethod"
        max_iter (int): Maximum iterations. Default: 3000
        print_level (int): IPOPT print level (0-12). Default: 0
        linear_solver (str): IPOPT linear solver. Default: "mumps"
            Options: "mumps", "ma27", "ma57", "pardiso"
        warm_start (bool): Use the IPOPT warm start. Default: False
    """

    supported_features = frozenset({"affine_constraints"})
    _one_thread = threading.Lock()

    def __init__(self, config: dict[str, Any] | None = None):
        """Read the solver options from config.

        Outputs:
            Raises ImportError if the casadi package is not installed, and ValueError
            for an nlp_solver that is not listed in the class docstring.
        """
        if not CASADI_AVAILABLE:
            raise ImportError("CasADi not installed. Run: pip install casadi")

        super().__init__(config)
        self.nlp_solver = self.config.get("nlp_solver", "ipopt")
        self.max_iter = self.config.get("max_iter", 3000)
        self.print_level = self.config.get("print_level", 0)
        self.linear_solver = self.config.get("linear_solver", "mumps")
        self.warm_start = self.config.get("warm_start", False)
        if self.nlp_solver not in ("ipopt", "sqpmethod"):
            raise ValueError(
                f"CasadiSolver does not implement nlp_solver {self.nlp_solver}"
            )

        self._opti = None
        self._states = None
        self._controls = None
        self._dynamic_tube = None

    def features(self, problem: MPCProblem) -> frozenset[str]:
        """Return the features of the tube program or those of a plain problem."""
        if problem.extra_params.get("dynamic_tube") is not None:
            return DynamicTubeProgram.supported_features
        return self.supported_features

    def solve_problem(self, problem: MPCProblem) -> SolverResult:
        """Set up, solve and release one problem while no other thread uses CasADi."""
        with self._one_thread:
            try:
                return super().solve_problem(problem)
            except Exception as error:
                # The frames of the error would keep expressions beyond the lock.
                traceback.clear_frames(error.__traceback__)
                raise

    def setup(self, problem: MPCProblem) -> None:
        """Set up the tube program or a CasADi Opti problem."""
        super().setup(problem)
        if problem.extra_params.get("dynamic_tube") is not None:
            self._dynamic_tube = DynamicTubeProgram(problem, self.config, CasadiModel)
            self._is_setup = True
            return
        prediction = AffinePrediction.from_problem(problem)
        num_inputs = problem.num_inputs
        intervals = problem.num_steps - 1

        opti = casadi.Opti()

        # Decision variables
        states = opti.variable(problem.num_states, problem.num_steps)
        controls = opti.variable(num_inputs, intervals)

        seed = problem.extra_params.get("u_0")
        if seed is not None and len(seed) == num_inputs:
            opti.set_initial(
                controls,
                np.repeat(np.asarray(seed, dtype=float)[:, None], intervals, axis=1),
            )

        # Objective: sum of quadratic costs
        state_errors = states - problem.reference_states
        input_errors = controls - problem.reference_inputs
        cost = casadi.dot(
            state_errors, casadi.mtimes(problem.state_cost_matrix, state_errors)
        ) + casadi.dot(
            input_errors, casadi.mtimes(problem.input_cost_matrix, input_errors)
        )
        if problem.terminal_cost_matrix is not None:
            terminal_error = state_errors[:, -1]
            cost += casadi.dot(
                terminal_error,
                casadi.mtimes(problem.terminal_cost_matrix, terminal_error),
            )
        opti.minimize(cost)

        # Dynamics constraints
        for k in range(intervals):
            opti.subject_to(
                states[:, k + 1]
                == casadi.mtimes(prediction.state_matrices[k], states[:, k])
                + casadi.mtimes(prediction.input_matrices[k], controls[:, k])
                + prediction.offsets[k]
            )

        # Initial condition
        opti.subject_to(states[:, 0] == prediction.initial_state)

        # State and input bounds
        for values, bounds in (
            (states, problem.state_bounds),
            (controls, problem.input_bounds),
        ):
            for i, (lower, upper) in enumerate(
                zip(*bound_arrays(bounds, values.shape[0]))
            ):
                if lower > -np.inf:
                    opti.subject_to(values[i, :] >= lower)
                if upper < np.inf:
                    opti.subject_to(values[i, :] <= upper)

        # Affine constraints
        for normal, offset in affine_rows(problem):
            opti.subject_to(
                casadi.mtimes(normal[None, :], states[: len(normal), :]) + offset >= 0
            )

        # Solver options
        opts = {"print_time": 0}
        if self.nlp_solver == "ipopt":
            opts["ipopt.max_iter"] = self.max_iter
            opts["ipopt.print_level"] = self.print_level
            opts["ipopt.linear_solver"] = self.linear_solver
            if self.warm_start:
                opts["ipopt.warm_start_init_point"] = "yes"
        else:
            opts.update(
                max_iter=self.max_iter,
                print_header=False,
                print_iteration=False,
                print_status=False,
                qpsol_options={"printLevel": "none"},
            )

        opti.solver(self.nlp_solver, opts)

        self._opti, self._states, self._controls = opti, states, controls
        self._is_setup = True

    def solve(self) -> SolverResult:
        """Solve the CasADi optimization problem."""
        if not self._is_setup:
            return SolverResult(
                success=False, message="Solver not set up. Call setup() first."
            )

        if self._dynamic_tube is not None:
            return self._dynamic_tube.solve()

        start_time = time.time()

        try:
            sol = self._opti.solve()
            solve_time = time.time() - start_time

            states = np.asarray(sol.value(self._states)).reshape(
                self._problem.num_states, self._problem.num_steps
            )
            inputs = np.asarray(sol.value(self._controls)).reshape(
                self._problem.num_inputs, self._problem.num_steps - 1
            )
            cost = float(sol.value(self._opti.f))

            return SolverResult(
                success=True,
                state_trajectory=states,
                control_trajectory=inputs,
                cost=cost,
                solve_time=solve_time,
                message="Optimization successful",
                solver_info={
                    "solver_stats": sol.stats(),
                },
            )

        except Exception as e:  # noqa: BLE001 - a failed solve is a result
            solve_time = time.time() - start_time
            return SolverResult(
                success=False,
                solve_time=solve_time,
                message=f"CasADi solver failed: {e!s}",
            )

    def cleanup(self) -> None:
        """Clean up CasADi problem."""
        if self._dynamic_tube is not None:
            self._dynamic_tube.cleanup()
            self._dynamic_tube = None
        self._opti = None
        self._states = None
        self._controls = None
        super().cleanup()
