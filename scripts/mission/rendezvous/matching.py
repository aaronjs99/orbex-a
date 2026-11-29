"""matching.py: Chaser-to-patch matching policies and route-burden equity measures.

``total`` minimizes the summed route length. ``equitable`` first minimizes the
longest route any chaser flies, then the summed length among those matchings,
so no chaser carries a burden that another matching could have reduced.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from scipy.optimize import linear_sum_assignment

POLICIES = ("total", "equitable")


class PatchMatching:
    """Match chasers (rows) to patches (columns) of a route-length matrix.

    Inputs: ``policy`` is ``"total"`` or ``"equitable"``. Raises ValueError for
    any other name.
    """

    def __init__(self, policy="total"):
        """Store the policy name."""
        if policy not in POLICIES:
            raise ValueError(f"Patch matching policy must be one of {POLICIES}")
        self.policy = policy

    def __call__(self, costs):
        """Return ``(rows, cols)`` of the selected complete matching.

        Inputs: ``costs`` is an (n, m) array of route lengths in m, with
        ``inf`` marking a pair without a route and ``n <= m``.
        Outputs: index arrays as from ``scipy.optimize.linear_sum_assignment``.
        Raises ValueError when no complete matching exists.
        """
        costs = np.asarray(costs, dtype=float)
        if self.policy == "total":
            return linear_sum_assignment(costs)
        levels = np.unique(costs[np.isfinite(costs)])
        low, high, best = 0, len(levels) - 1, None
        while low <= high:
            middle = (low + high) // 2
            try:
                found = linear_sum_assignment(
                    np.where(costs <= levels[middle], costs, np.inf)
                )
            except ValueError:
                low = middle + 1
            else:
                best, high = found, middle - 1
        if best is None:
            raise ValueError("cost matrix is infeasible")
        return best

    @staticmethod
    def equity(lengths_m) -> dict:
        """Return burden measures of per-chaser route lengths (m).

        Outputs: ``total_m``, ``longest_m``, ``spread_m`` (longest minus
        shortest) and ``jain_index``, which is ``(sum x)^2 / (n sum x^2)`` and
        equals 1 when every chaser flies the same length. Raises ValueError for
        an empty or non-positive list.
        """
        lengths = np.asarray(lengths_m, dtype=float)
        if lengths.ndim != 1 or not len(lengths) or np.any(lengths <= 0):
            raise ValueError("Route lengths must be a nonempty positive list")
        return {
            "total_m": float(lengths.sum()),
            "longest_m": float(lengths.max()),
            "spread_m": float(lengths.max() - lengths.min()),
            "jain_index": float(
                lengths.sum() ** 2 / (len(lengths) * (lengths**2).sum())
            ),
        }
