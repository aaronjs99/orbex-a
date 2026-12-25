"""registry.py: Available MPC solver backends and their construction by name.

Copyright: Aaron John Sabu
"""

from typing import Any

from orbexa.solvers.base import SolverBase
from orbexa.solvers.casadi_solver import CASADI_AVAILABLE, CasadiSolver
from orbexa.solvers.gekko_solver import GekkoSolver
from orbexa.solvers.scipy_solver import ScipySolver

SOLVER_REGISTRY = {
    "gekko": GekkoSolver,
    "scipy": ScipySolver,
}
# CasADi is an optional dependency.
if CASADI_AVAILABLE:
    SOLVER_REGISTRY["casadi"] = CasadiSolver


def get_solver(
    backend: str = "gekko", config: dict[str, Any] | None = None
) -> SolverBase:
    """
    Get a solver instance by backend name.

    Args:
        backend: Solver backend name ("gekko", "casadi", "scipy")
        config: Solver-specific configuration dictionary

    Returns:
        Configured solver instance

    Raises:
        ValueError: If backend is not available
    """
    if backend == "casadi" and not CASADI_AVAILABLE:
        raise ValueError("Solver backend 'casadi' needs the casadi extra")
    if backend not in SOLVER_REGISTRY:
        available = list(SOLVER_REGISTRY.keys())
        raise ValueError(f"Unknown solver: {backend}. Available: {available}")
    return SOLVER_REGISTRY[backend](config or {})
