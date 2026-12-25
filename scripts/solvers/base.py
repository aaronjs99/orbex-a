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

"""base.py: Abstract base class of the MPC solvers.

Copyright: Aaron John Sabu
"""

import logging
from abc import ABC, abstractmethod
from typing import Any

from orbexa.common.contracts import MPCProblem, SolverResult
from orbexa.solvers.constraints import declared_features

logger = logging.getLogger(__name__)


class SolverBase(ABC):
    """
    Abstract base class for MPC solvers.

    All solver backends must inherit from this class and implement
    the setup() and solve() methods.

    Attributes:
        supported_features: Names from ``declared_features`` that the backend builds
            into its optimization.
    """

    supported_features: frozenset[str] = frozenset()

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

    def features(self, problem: MPCProblem) -> frozenset[str]:
        """Return the declared features that the backend builds for this problem."""
        return self.supported_features

    @abstractmethod
    def setup(self, problem: MPCProblem) -> None:
        """
        Set up the optimization problem.

        Every backend calls this method before it builds its own model. It refuses a
        problem with a declared feature that the backend would otherwise drop, and
        stores the problem.

        Args:
            problem: MPC problem definition

        Raises:
            ValueError: If the backend does not implement a declared feature
        """
        self._is_setup = False
        unsupported = sorted(declared_features(problem) - self.features(problem))
        if unsupported:
            raise ValueError(f"{self.name} does not implement {', '.join(unsupported)}")
        self._problem = problem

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
