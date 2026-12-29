"""linear.py: Linear programs, solved by HiGHS through SciPy.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from scipy.optimize import linprog


class LinearProgram:
    """Solve a linear program with variables that are zero or positive."""

    def __call__(self, cost, table, limits):
        """Return the variables with the least ``cost``, or None when none are found.

        Inputs: the cost of each variable, and the inequalities ``table @ x <= limits``.
        """
        return linprog(cost, A_ub=table, b_ub=limits, method="highs").x


solve_linear_program = LinearProgram()
