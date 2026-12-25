"""gekko_model.py: The tube program in GEKKO, which runs IPOPT through APMonitor.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from gekko import GEKKO
from orbexa.common.solver_options import gekko_memory_exponent
from orbexa.solvers.tube.model import NATIVE_IPOPT_LOG, TubeModel


class GekkoModel(TubeModel):
    """A GEKKO model with the IPOPT options of the tube program.

    Inputs: ``config`` holds the solver options remote, disp, max_iter, max_memory,
    rtol, otol and scaling.
    """

    name = "GEKKO"

    def __init__(self, config):
        """Create the GEKKO model and set its options.

        Raises ValueError for an invalid max_memory.
        """
        memory = gekko_memory_exponent(config.get("max_memory", 4))
        self.display = config.get("disp", False)
        self.model = model = GEKKO(remote=config.get("remote", False))
        model.options.IMODE = 3
        model.options.SOLVER = 3
        # IPOPT otherwise relaxes bounds on its internal inequality slacks.
        # Projecting those slacks back after the solve can spoil the original
        # nonlinear terminal constraint despite a successful native status.
        # These are hard tube/geometry bounds, so keep them unrelaxed.
        # The adaptive barrier parameter can jump to about 1e12 on the first
        # iterations and throw a nearly feasible seed across a neighbouring
        # chaser, where the pair-spacing row is locally infeasible. The cap
        # changes the path to the optimum, not the problem or its tolerances.
        # Near docking the optimality error levels off at a few 1e-9 on plans that
        # satisfy every constraint to about 1e-11. Without tol, IPOPT reports these
        # as merely acceptable and APMonitor discards them.
        model.solver_options = [
            "bound_relax_factor 0",
            "mu_max 1e3",
            "tol 1e-8",
            "constr_viol_tol 1e-9",
            "output_file " + NATIVE_IPOPT_LOG,
            "file_print_level 5",
        ]
        model.options.MAX_ITER = config.get("max_iter", 3000)
        model.options.MAX_MEMORY = memory
        # Keep the optimizer's feasibility tolerance below the existing 1e-8
        # runtime comparison replay check. This is numerical consistency, not
        # an integration or floating-point enclosure certificate.
        model.options.OTOL = config.get("otol", 1e-9)
        model.options.RTOL = config.get("rtol", 1e-9)
        model.options.SCALING = config.get("scaling", 1)

    @property
    def folder(self):
        """Return the APMonitor working folder."""
        return Path(self.model.path)

    def variable(self, value, lower=None, upper=None):
        """Return a GEKKO variable."""
        return self.model.Var(value=value, lb=lower, ub=upper)

    def parameter(self, value):
        """Return a GEKKO parameter."""
        return self.model.Param(value=value)

    def intermediate(self, expression):
        """Return a GEKKO intermediate."""
        return self.model.Intermediate(expression)

    def equality(self, residual):
        """Constrain an intermediate to zero."""
        self.model.Equation(residual == 0)

    def nonnegative(self, residual):
        """Constrain an intermediate to be at least zero."""
        self.model.Equation(residual >= 0)

    def minimize(self, term):
        """Add a term to the objective."""
        self.model.Minimize(term)

    def sqrt(self, expression):
        """Return the square root of an expression."""
        return self.model.sqrt(expression)

    def exp(self, expression):
        """Return the exponential of an expression."""
        return self.model.exp(expression)

    def solve(self):
        """Run APMonitor; GEKKO raises an exception when it returns no solution."""
        self.model.solve(disp=self.display)

    def value(self, handle):
        """Return the solved value of a handle, or its initial value before a solve."""
        return float(np.ravel(getattr(handle.value, "value", handle.value))[0])

    @property
    def converged(self):
        """Return whether APMonitor reported a successful solution."""
        return self.model.options.APPSTATUS == 1

    @property
    def objective(self):
        """Return the objective at the solution."""
        return float(self.model.options.objfcnval)

    def failure_record(self):
        """Return the iteration count that GEKKO reports."""
        return {"gekko_reported_iterations": self.model.options.ITERATIONS}

    def record(self):
        """Return the status, reported iterations, tolerances and IPOPT options."""
        return {
            "status": self.model.options.APPSTATUS,
            **self.failure_record(),
            "rtol": float(self.model.options.RTOL),
            "otol": float(self.model.options.OTOL),
            "native_solver_options": list(self.model.solver_options),
        }

    def cleanup(self):
        """Delete the APMonitor working folder unless folders are kept."""
        if not self.keep_folders:
            self.model.cleanup()
