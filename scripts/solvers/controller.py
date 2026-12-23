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

"""controller.py: Build one planning problem and solve it with the chosen backend.

This module implements the Model Predictive Control (MPC) logic for spacecraft
rendezvous and docking.
Coupled robust missions are orchestrated by NonlinearMissionRunner.

Key Design Principles:
- Solver-agnostic: Uses the orbexa.solvers abstraction layer
- No direct solver imports (GEKKO, CasADi, etc.)
- Clean separation between problem formulation and solving

Copyright: Aaron John Sabu
"""

import logging
from typing import Any

import numpy as np
from orbexa.common.contracts import SolverResult
from orbexa.control.mpc.problem import build_mpc_problem
from orbexa.solvers.registry import get_solver

logger = logging.getLogger(__name__)


class MPCController:
    """
    Model Predictive Controller for Spacecraft RPO.

    This controller is solver-agnostic and uses the orbexa.solvers
    abstraction layer to solve MPC problems.
    """

    def __init__(
        self,
        solver_backend: str = "gekko",
        solver_config: dict[str, Any] | None = None,
        proposal_provider=None,
    ):
        """
        Initialize the MPC Controller.

        Args:
            solver_backend: Solver to use ("gekko", "casadi", "scipy")
            solver_config: Solver-specific configuration
            proposal_provider: Optional source of initial guesses for the solver
        """
        self.solver_backend = solver_backend
        self.solver_config = solver_config or {}

        # Get solver instance
        self._solver = get_solver(solver_backend, solver_config)
        if proposal_provider is not None:
            from orbexa.solvers.proposal_seed import ProposalSeededSolver

            self._solver = ProposalSeededSolver(self._solver, proposal_provider)

    def solve_step(
        self,
        *,
        dynamics,
        control_input_0: np.ndarray,
        bounds: tuple[list[dict], list[dict]],
        **problem,
    ) -> SolverResult:
        """Build the problem of one planning update and solve it.

        Args:
            dynamics: AffineDynamics of the prediction model
            control_input_0: Initial control guess (m,)
            bounds: Tuple of (state_bounds, input_bounds)
            **problem: Remaining arguments of ``build_mpc_problem``

        Returns:
            SolverResult with optimized trajectory
        """
        state_bounds, input_bounds = bounds
        return self._solver.solve_problem(
            build_mpc_problem(
                dynamics,
                control_0=control_input_0,
                state_bounds=state_bounds,
                input_bounds=input_bounds,
                **problem,
            )
        )
