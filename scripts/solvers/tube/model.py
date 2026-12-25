"""model.py: What the tube program needs from a modelling backend.

The program states its variables, constraints and objective through ``TubeModel``.
GEKKO and CasADi implement it, so both solve the same equations with IPOPT.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from abc import ABC, abstractmethod

NATIVE_IPOPT_LOG = "native-ipopt.txt"


class TubeModel(ABC):
    """One nonlinear program under construction and, after ``solve``, its solution.

    Expressions are values of the backend that support arithmetic with floats.

    Attributes:
        name: Name of the backend in messages.
        keep_folders: Keep the working folder of every model after ``cleanup``. The
            ledger of a recorded run sets this on the class.
    """

    name: str
    keep_folders = False

    @property
    @abstractmethod
    def folder(self):
        """Return the working folder of this model as a Path."""

    @abstractmethod
    def variable(self, value, lower=None, upper=None):
        """Return a decision variable with an initial value and optional bounds."""

    @abstractmethod
    def parameter(self, value):
        """Return a fixed value as an expression."""

    @abstractmethod
    def intermediate(self, expression):
        """Return the expression as a handle whose solved value can be read."""

    @abstractmethod
    def equality(self, residual):
        """Constrain an intermediate to zero."""

    @abstractmethod
    def nonnegative(self, residual):
        """Constrain an intermediate to be at least zero."""

    @abstractmethod
    def minimize(self, term):
        """Add a term to the objective."""

    @abstractmethod
    def sqrt(self, expression):
        """Return the square root of an expression."""

    @abstractmethod
    def exp(self, expression):
        """Return the exponential of an expression."""

    @abstractmethod
    def solve(self):
        """Run IPOPT; raise an exception when the backend returns no solution."""

    @abstractmethod
    def value(self, handle):
        """Return the solved value of a handle, or its initial value before a solve."""

    @property
    @abstractmethod
    def converged(self):
        """Return whether IPOPT reported an optimal solution."""

    @property
    @abstractmethod
    def objective(self):
        """Return the objective at the solution."""

    @abstractmethod
    def failure_record(self):
        """Return the backend's own fields for the record of a failed solve."""

    @abstractmethod
    def record(self):
        """Return the backend's status and options for the record of a solve."""

    @abstractmethod
    def cleanup(self):
        """Release the model and, unless ``keep_folders`` is set, its folder."""
