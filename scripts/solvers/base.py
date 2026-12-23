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

"""base.py: Abstract base classes and data structures for MPC solvers.

Copyright: Aaron John Sabu
"""

import logging
from abc import ABC, abstractmethod
from typing import Any

import numpy as np
from orbexa.common.contracts import MPCProblem, SolverResult

logger = logging.getLogger(__name__)


class SolverBase(ABC):
    """
    Abstract base class for MPC solvers.

    All solver backends must inherit from this class and implement
    the setup() and solve() methods.
    """

    def __init__(self, config: dict[str, Any] | None = None):
        """
        Initialize solver with configuration.

        Args:
            config: Solver-specific configuration dictionary
        """
        self.config = config or {}
        self._problem: MPCProblem | None = None
        self._is_setup = False

    @property
    def name(self) -> str:
        """Solver backend name."""
        return self.__class__.__name__

    @abstractmethod
    def setup(self, problem: MPCProblem) -> None:
        """
        Set up the optimization problem.

        Args:
            problem: MPC problem definition
        """

    @abstractmethod
    def solve(self) -> SolverResult:
        """
        Solve the optimization problem.

        Returns:
            SolverResult with trajectory and status
        """

    def cleanup(self) -> None:
        """Drop the problem. A backend with its own resources extends this method.

        The problem holds local callbacks, which a mission snapshot cannot pickle.
        """
        self._problem = None
        self._is_setup = False

    def solve_problem(self, problem: MPCProblem) -> SolverResult:
        """
        Convenience method to setup and solve in one call.

        Args:
            problem: MPC problem definition

        Returns:
            SolverResult with trajectory and status
        """
        logger.debug(f"Solving MPC problem with {self.name} solver")
        try:
            self.setup(problem)
            result = self.solve()
        finally:
            self.cleanup()
        if result.success:
            logger.debug(f"{self.name} solver succeeded in {result.solve_time:.4f}s")
        else:
            logger.warning(f"{self.name} solver failed: {result.message}")
        return result

    def _discretize(
        self, A: np.ndarray, B: np.ndarray, anom_step: float
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        Discretize continuous-time system using matrix exponential.

        Args:
            A: Continuous state matrix
            B: Continuous input matrix
            anom_step: Independent variable step (time or anomaly)

        Returns:
            Tuple of (A_d, B_d) discrete matrices
        """
        from scipy import linalg

        n = A.shape[0]
        m = B.shape[1]

        # Build augmented matrix for discretization
        em_upper = np.hstack([A, B]) * anom_step
        em_lower = np.zeros((m, n + m))
        em = np.vstack([em_upper, em_lower])

        # Matrix exponential
        ms = linalg.expm(em)
        A_d = ms[:n, :n]
        B_d = ms[:n, n:]

        return A_d, B_d
