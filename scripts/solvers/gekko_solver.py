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

"""gekko_solver.py: GEKKO solver backend for MPC optimization.

Copyright: Aaron John Sabu
"""

import logging
import time
from typing import Any

import numpy as np
from gekko import GEKKO
from orbexa.common.contracts import MPCProblem, SolverResult
from orbexa.common.solver_options import gekko_memory_exponent
from orbexa.solvers.base import SolverBase
from orbexa.solvers.constraints import (
    affine_rows,
    bound_arrays,
    pairwise_rows,
    target_poses,
)
from orbexa.solvers.proposals import AffinePrediction
from orbexa.solvers.tube.gekko_model import GekkoModel
from orbexa.solvers.tube.program import DynamicTubeProgram

logger = logging.getLogger(__name__)


def _linear(weights, values):
    """Return weights @ values as an expression, skipping zero weights."""
    return sum(float(a) * b for a, b in zip(weights, values) if a != 0)


def _quadratic(weights, errors):
    """Return errors @ weights @ errors as an expression, skipping zero weights."""
    return sum(
        errors[i] * float(weights[i, j]) * errors[j] for i, j in np.argwhere(weights)
    )


class GekkoSolver(SolverBase):
    """
    GEKKO-based MPC solver.

    A problem with a dynamic_tube entry goes to DynamicTubeProgram. Any other problem is
    solved by multiple shooting on its one-interval maps, with the bounds and every
    declared constraint applied at each node.

    Configuration options:
        remote (bool): Use remote GEKKO server. Default: False
        max_iter (int): Maximum solver iterations. Default: 3000
        max_memory (int): Base-ten sparsity-storage exponent (2..10). Default: 4
        solver_type (int): GEKKO solver type (3=IPOPT). Default: 3
        disp (bool): Display solver output. Default: False
    """

    supported_features = frozenset(
        {"affine_constraints", "pairwise_constraints", "target_params"}
    )

    def __init__(self, config: dict[str, Any] | None = None):
        """Read the GEKKO options from config and clear the model state.

        Outputs:
            The max_memory option is validated by gekko_memory_exponent.
        """
        super().__init__(config)
        self.remote = self.config.get("remote", False)
        self.max_iter = self.config.get("max_iter", 3000)
        self.max_memory = gekko_memory_exponent(self.config.get("max_memory", 4))
        self.solver_type = self.config.get("solver_type", 3)
        self.disp = self.config.get("disp", False)
        self._model = None
        self._states = None
        self._inputs = None
        self._dynamic_tube = None

    def features(self, problem: MPCProblem) -> frozenset[str]:
        """Return the features of the tube program or those of a plain problem."""
        if problem.extra_params.get("dynamic_tube") is not None:
            return DynamicTubeProgram.supported_features
        return self.supported_features

    def setup(self, problem: MPCProblem) -> None:
        """
        Set up the GEKKO optimization model.

        Raises ValueError for a feature or target that the selected formulation does
        not implement.
        """
        self.cleanup()
        super().setup(problem)
        if problem.extra_params.get("dynamic_tube") is not None:
            self._dynamic_tube = DynamicTubeProgram(problem, self.config, GekkoModel)
            self._is_setup = True
            return
        logger.debug(
            f"Setting up GEKKO model for {problem.num_states} states, {problem.num_inputs} inputs"
        )
        prediction = AffinePrediction.from_problem(problem)
        intervals = problem.num_steps - 1
        self._model = model = GEKKO(remote=self.remote)

        # --- Variables and bounds ---
        seed = problem.extra_params.get("u_0")
        if seed is None or len(seed) != problem.num_inputs:
            seed = np.zeros(problem.num_inputs)
        self._states = self._variables(
            prediction.initial_state, problem.state_bounds, problem.num_steps
        )
        self._inputs = self._variables(seed, problem.input_bounds, intervals)
        nodes, commands = list(zip(*self._states)), list(zip(*self._inputs))

        # --- Dynamics ---
        for value, initial in zip(nodes[0], prediction.initial_state):
            model.Equation(value == float(initial))
        for k in range(intervals):
            for i, value in enumerate(nodes[k + 1]):
                model.Equation(
                    value
                    == _linear(prediction.state_matrices[k, i], nodes[k])
                    + _linear(prediction.input_matrices[k, i], commands[k])
                    + float(prediction.offsets[k, i])
                )

        # --- Constraints ---
        self._exclude_target(problem, nodes)
        for positions, radii, separation in pairwise_rows(problem):
            for node, position, radius in zip(nodes, positions, radii):
                self._exclude_sphere(node, position, separation + radius)
        for normal, offset in affine_rows(problem):
            for node in nodes:
                model.Equation(
                    sum(float(a) * value for a, value in zip(normal, node)) + offset
                    >= 0
                )

        # --- Objective ---
        state_errors = [
            [value - float(reference) for value, reference in zip(node, column)]
            for node, column in zip(nodes, problem.reference_states.T)
        ]
        for errors in state_errors:
            model.Minimize(_quadratic(problem.state_cost_matrix, errors))
        for command, column in zip(commands, problem.reference_inputs.T):
            errors = [
                value - float(reference) for value, reference in zip(command, column)
            ]
            model.Minimize(_quadratic(problem.input_cost_matrix, errors))
        if problem.terminal_cost_matrix is not None:
            model.Minimize(_quadratic(problem.terminal_cost_matrix, state_errors[-1]))

        # Solver settings
        model.options.IMODE = 3  # Every node and interval has its own variables
        model.options.SOLVER = self.solver_type
        model.options.MAX_ITER = self.max_iter
        model.options.MAX_MEMORY = self.max_memory
        model.options.OTOL = 1e-6
        model.options.RTOL = 1e-6

        self._is_setup = True

    def _variables(self, values, bounds, columns):
        """Return one row of bounded model variables per component.

        Inputs:
            values: Initial iterate of each component, used in every column.
            bounds: Bound mappings of the components, as read by bound_arrays.
            columns: Number of variables per component.
        """
        return [
            [
                self._model.Var(
                    value=float(value),
                    lb=float(lower) if lower > -np.inf else None,
                    ub=float(upper) if upper < np.inf else None,
                )
                for _ in range(columns)
            ]
            for value, lower, upper in zip(values, *bound_arrays(bounds, len(values)))
        ]

    def _exclude_sphere(self, node, center, radius):
        """Keep one node's position at least radius (m) away from center (m)."""
        self._model.Equation(
            sum((node[i] - float(center[i])) ** 2 for i in range(3))
            >= float(radius) ** 2
        )

    def _exclude_target(self, problem, nodes):
        """Keep every node outside the rendezvous sphere or the docking cylinder.

        tube_radius enlarges both shapes. safety_reserve enlarges the cylinder, as in
        the dynamic-tube formulation.
        Outputs:
            Raises ValueError for a composite target, a side corridor or another
            operation, which have no equations here.
        """
        target = problem.extra_params.get("target_params") or {}
        if not target:
            return
        operation, shape = target.get("operation"), target.get("shape")
        corridor = target.get("robust_side_corridor", False)
        sphere = operation == "rendezvous" and shape != "composite"
        cylinder = operation == "docking" and shape == "cylinder"
        if corridor or not (sphere or cylinder):
            raise ValueError(
                "GekkoSolver without dynamic_tube does not implement the target "
                f"(operation {operation}, shape {shape}, side corridor {corridor})"
            )
        center, rotations = target_poses(problem)
        margin = float(target.get("tube_radius", 0.0))
        if sphere:
            radius = float(
                target.get("rendezvous_radius", target.get("target_radius", 0.0))
            )
            for node in nodes:
                self._exclude_sphere(node, center, radius + margin)
            return
        margin += float(target.get("safety_reserve", 0.0))
        radius = float(target["target_radius"]) + margin
        half_length = float(target["target_half_length"]) + margin
        for node, rotation in zip(nodes, rotations):
            position = [node[i] - float(center[i]) for i in range(3)]
            body = [_linear(row, position) for row in rotation.T]
            radial = body[0] ** 2 + body[1] ** 2 - radius**2
            axial = self._model.abs2(body[2]) - half_length
            self._model.Equation(self._model.max2(radial, axial) >= 0)

    def solve(self) -> SolverResult:
        """Solve the GEKKO optimization problem."""
        if not self._is_setup:
            return SolverResult(
                success=False, message="Solver not set up. Call setup() first."
            )

        start_time = time.time()

        if self._dynamic_tube is not None:
            return self._dynamic_tube.solve()

        try:
            self._model.solve(disp=self.disp)
            solve_time = time.time() - start_time

            # Extract results
            states, inputs = (
                np.array([[float(value.value[0]) for value in row] for row in rows])
                for rows in (self._states, self._inputs)
            )
            cost = self._model.options.objfcnval

            return SolverResult(
                success=True,
                state_trajectory=states,
                control_trajectory=inputs,
                cost=cost,
                solve_time=solve_time,
                message="Optimization successful",
                solver_info={
                    "status": self._model.options.APPSTATUS,
                    "iterations": self._model.options.ITERATIONS,
                },
            )
        except Exception as e:  # noqa: BLE001 - a failed solve is a result
            solve_time = time.time() - start_time
            return SolverResult(
                success=False,
                solve_time=solve_time,
                message=f"GEKKO solver failed: {e!s}",
            )

    def cleanup(self) -> None:
        """Clean up GEKKO model."""
        if self._dynamic_tube is not None:
            self._dynamic_tube.cleanup()
            self._dynamic_tube = None
        if self._model:
            self._model.cleanup()
            self._model = None
        self._states = None
        self._inputs = None
        super().cleanup()
