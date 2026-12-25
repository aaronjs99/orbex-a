"""casadi_model.py: The tube program in CasADi, which runs IPOPT in this process.

CasADi derives exact first and second derivatives. APMonitor writes, starts and reads a
separate program for every solve instead.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import gzip
import json
import shutil
import tempfile
from pathlib import Path

import numpy as np
from orbexa.solvers.tube.model import NATIVE_IPOPT_LOG, TubeModel

try:
    import casadi
except ImportError:
    casadi = None


def _limits(values):
    """Return limits for a JSON record, with None where there is no limit."""
    return [None if np.isinf(value) else value for value in values]


class CasadiModel(TubeModel):
    """Scalar CasADi expressions with the IPOPT options of the tube program.

    Shared CasADi expressions are not safe across threads, so one thread at a time may
    hold models. ``CasadiSolver`` keeps a lock from the first expression to the last.

    Inputs: ``config`` holds the solver options max_iter, rtol and scaling.
    """

    name = "CasADi"

    def __init__(self, config):
        """Create an empty program and its working folder."""
        # The reasons for these options are given in ``gekko_model.py``.
        self.options = {
            "bound_relax_factor": 0.0,
            "mu_max": 1e3,
            "tol": 1e-8,
            "constr_viol_tol": min(1e-9, float(config.get("rtol", 1e-9))),
            "max_iter": int(config.get("max_iter", 3000)),
        }
        if not config.get("scaling", 1):
            self.options["nlp_scaling_method"] = "none"
        self._folder = Path(tempfile.mkdtemp(prefix="casadi_tube_"))
        self.variables, self.initial, self.bounds = [], [], []
        self.rows, self.row_upper, self.fixed_rows = [], [], []
        self.cost = casadi.SX(0)
        self.handles, self.values = [], {}
        self.status, self._objective = None, float("nan")

    @property
    def folder(self):
        """Return the working folder with the IPOPT log and the retained program."""
        return self._folder

    def variable(self, value, lower=None, upper=None):
        """Return a new symbol with an initial value and bounds."""
        symbol = casadi.SX.sym(f"x{len(self.variables)}")
        self.variables.append(symbol)
        self.initial.append(float(value))
        self.bounds.append(
            (
                -np.inf if lower is None else float(lower),
                np.inf if upper is None else float(upper),
            )
        )
        self.values[id(symbol)] = float(value)
        return symbol

    def parameter(self, value):
        """Return a constant."""
        return casadi.SX(float(value))

    def intermediate(self, expression):
        """Return the expression and keep it for the readback."""
        handle = casadi.SX(expression)
        self.handles.append(handle)
        return handle

    def _constrain(self, residual, upper):
        """Keep a residual between zero and ``upper``.

        A residual of fixed values is no constraint on the variables; ``solve`` checks
        it instead.
        """
        if residual.is_constant():
            self.fixed_rows.append((float(residual), upper))
        else:
            self.rows.append(residual)
            self.row_upper.append(upper)

    def equality(self, residual):
        """Constrain an intermediate to zero."""
        self._constrain(residual, 0.0)

    def nonnegative(self, residual):
        """Constrain an intermediate to be at least zero."""
        self._constrain(residual, np.inf)

    def minimize(self, term):
        """Add a term to the objective."""
        self.cost += term

    def sqrt(self, expression):
        """Return the square root of an expression."""
        return casadi.sqrt(expression)

    def exp(self, expression):
        """Return the exponential of an expression."""
        return casadi.exp(expression)

    def solve(self):
        """Run IPOPT from the initial values and read every handle.

        The program, its data and the solution stay in the working folder. Raises
        RuntimeError when a constraint on fixed values fails or IPOPT does not report an
        optimal solution.
        """
        tolerance = self.options["constr_viol_tol"]
        if any(
            value < -tolerance or value > upper + tolerance
            for value, upper in self.fixed_rows
        ):
            raise RuntimeError("A constraint on fixed values does not hold")
        point, rows = casadi.vertcat(*self.variables), casadi.vertcat(*self.rows)
        solver = casadi.nlpsol(
            "tube",
            "ipopt",
            {"x": point, "f": self.cost, "g": rows},
            {
                "print_time": False,
                "ipopt": {
                    **self.options,
                    "sb": "yes",
                    "print_level": 0,
                    "output_file": str(self._folder / NATIVE_IPOPT_LOG),
                    "file_print_level": 5,
                },
            },
        )
        program = casadi.Function("tube", [point], [self.cost, rows]).serialize()
        (self._folder / "program.casadi.gz").write_bytes(
            gzip.compress(program.encode(), 6, mtime=0)
        )
        lower, upper = map(list, zip(*self.bounds))
        solution = solver(
            x0=self.initial, lbx=lower, ubx=upper, lbg=0.0, ubg=self.row_upper
        )
        self.status = solver.stats()["return_status"]
        optimum = np.asarray(solution["x"]).ravel()
        (self._folder / "solution.json").write_text(
            json.dumps(
                {
                    "status": self.status,
                    "initial": self.initial,
                    "lower": _limits(lower),
                    "upper": _limits(upper),
                    "row_upper": _limits(self.row_upper),
                    "solution": optimum.tolist(),
                }
            ),
            encoding="utf-8",
        )
        if not self.converged:
            raise RuntimeError(f"IPOPT ended with {self.status}")
        self._objective = float(solution["f"])
        read = casadi.Function("read", [point], [casadi.vertcat(*self.handles)])
        for handles, values in (
            (self.variables, optimum),
            (self.handles, np.asarray(read(optimum)).ravel()),
        ):
            self.values.update(zip(map(id, handles), map(float, values)))

    def value(self, handle):
        """Return the solved value of a handle, or its initial value before a solve."""
        return float(handle) if handle.is_constant() else self.values[id(handle)]

    @property
    def converged(self):
        """Return whether IPOPT reported an optimal solution."""
        return self.status == "Solve_Succeeded"

    @property
    def objective(self):
        """Return the objective at the solution."""
        return self._objective

    def failure_record(self):
        """Return the status of IPOPT, None when it did not run."""
        return {"status": self.status}

    def record(self):
        """Return the status, the program size, the CasADi version and the options."""
        return {
            **self.failure_record(),
            "variables": len(self.variables),
            "constraints": len(self.rows),
            "casadi_version": casadi.__version__,
            "native_solver_options": [f"{k} {v}" for k, v in self.options.items()],
        }

    def cleanup(self):
        """Delete the working folder unless folders are kept."""
        if not self.keep_folders:
            shutil.rmtree(self._folder, ignore_errors=True)
