"""effects.py: Size of the effect of each study factor on the flown approach.

The four arms of a case start from the same truth, noise and prior. A difference
between two arms that share one factor therefore comes from the other factor. The
sources of the tube forcing show how much a factor could change at most.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

PAIRS = (
    ("bandwidth, adaptive", ("adaptive", "dynamic"), ("adaptive", "fixed")),
    ("bandwidth, frozen", ("frozen", "dynamic"), ("frozen", "fixed")),
    ("adaptation, dynamic", ("adaptive", "dynamic"), ("frozen", "dynamic")),
    ("adaptation, fixed", ("adaptive", "fixed"), ("frozen", "fixed")),
)


@dataclass(frozen=True)
class FlownApproach:
    """Simulated chaser positions of one recorded approach.

    Inputs:
        anomaly: reference anomaly (rad) of every saved node.
        time_s: physical time (s) of every saved node.
        positions_m: relative position (m) with axes chaser, node, component.
    """

    anomaly: np.ndarray
    time_s: np.ndarray
    positions_m: np.ndarray

    @classmethod
    def from_record(cls, approach):
        """Return the positions of a saved approach, or None if it has no nodes."""
        times = approach.get("metadata", {}).get("elapsed_time_seconds")
        if not times:
            return None
        flown = approach["actual_trajectories"]
        return cls(
            np.asarray(approach["anom_history"], dtype=float),
            np.asarray(times, dtype=float),
            np.asarray([flown[key] for key in sorted(flown)], dtype=float)[..., :3],
        )

    def difference(self, other):
        """Compare two approaches at the nodes with the same reference anomaly.

        Outputs:
            Physical times (s) of this approach and, for each, the largest distance
            (m) between the two positions of one chaser.
        """
        _, own, others = np.intersect1d(
            self.anomaly, other.anomaly, return_indices=True
        )
        gap = self.positions_m[:, own] - other.positions_m[:, others]
        return self.time_s[own], np.linalg.norm(gap, axis=2).max(axis=0)


@dataclass(frozen=True)
class ForcingBudget:
    """Shares of the bound that drives the tubes, for every node of every plan.

    ``model`` covers all drag values of the current belief and the simplified
    motion of the planner, so exact drag knowledge directly removes at most this share.

    Inputs:
        update: index of the update that made each plan.
        shares: values without unit by source: ``measurement`` for the navigation
            error, ``thruster`` for the declared thrust error, ``model``, and
            ``held command`` for the command that stays constant in a hold. They
            add up to one.
    """

    update: np.ndarray
    shares: dict[str, np.ndarray]

    @classmethod
    def from_record(cls, approach):
        """Return the shares in the saved plans, or None if no plan was saved."""
        plans = [
            (update, plan["stage_forcing"])
            for history in approach.get("tube_profiles", {}).values()
            for update, plan in enumerate(history)
        ]
        if not plans:
            return None
        total, base, hold, measurement = (
            np.concatenate([np.ravel(forcing[name]) for _, forcing in plans])
            for name in (
                "disturbance_bound",
                "base_forcing",
                "hold_forcing",
                "measurement_forcing",
            )
        )
        options = approach["metadata"]["study_options"]
        thruster = float(options["fallback_actuator_error_m_per_rad2"])
        return cls(
            np.concatenate(
                [
                    np.full(np.size(forcing["disturbance_bound"]), update)
                    for update, forcing in plans
                ]
            ),
            {
                "measurement": measurement / total,
                "thruster": thruster / total,
                "held command": (hold - measurement) / total,
                "model": (base - thruster) / total,
            },
        )

    def history(self):
        """Return the updates and, by source, the median share in each update."""
        updates = np.unique(self.update)
        return updates, {
            source: np.array([np.median(share[self.update == u]) for u in updates])
            for source, share in self.shares.items()
        }

    def summary(self):
        """Return the median and the largest share of every source."""
        return {
            source: {"median": float(np.median(share)), "largest": float(share.max())}
            for source, share in self.shares.items()
        }


class FactorEffects:
    """Bandwidth of every arm and the motion that each factor changes."""

    def __init__(self, records):
        """Keep the verified arm records by case, adaptation and bandwidth."""
        self.records = records

    def bandwidth(self, key):
        """Return time (s) and median tube bandwidth (1/rad) of one arm, or None.

        The median covers all chasers and components at one node.
        """
        row = self.records[key]
        history = self._history(row)
        if row["flown"] is None or history is None:
            return None
        return row["flown"].time_s, np.median(history, axis=(0, 2))

    def motion(self, case, first, second):
        """Return time (s) and largest position difference (m) of two arms, or None."""
        flown = [self.records[(case, *arm)]["flown"] for arm in (first, second)]
        return None if None in flown else flown[0].difference(flown[1])

    def summary(self, cases):
        """Return the numbers behind the effect plot for every case.

        Outputs:
            Per arm the median bandwidth (1/rad), the share of its values within
            0.1% of the declared upper bound and the sources of the tube forcing;
            per pair of arms the largest position difference (m) and its time (s).
            Missing records give None.
        """
        return {
            case: {
                "arms": {
                    " / ".join(key[1:]): {
                        "bandwidth": self._saturation(row),
                        "forcing_shares": None
                        if row["forcing"] is None
                        else row["forcing"].summary(),
                    }
                    for key, row in sorted(self.records.items())
                    if key[0] == case
                },
                "pairs": {
                    name: self._largest(self.motion(case, first, second))
                    for name, first, second in PAIRS
                },
            }
            for case in cases
        }

    @staticmethod
    def _history(row):
        """Return bandwidth values with axes chaser, node, component, or None."""
        saved = row["metrics"].get("bandwidth") or {}
        values = [saved[key]["history_per_rad"] for key in sorted(saved)]
        return np.asarray(values, dtype=float) if values and values[0] else None

    @classmethod
    def _saturation(cls, row):
        """Return the median bandwidth and the share at the declared upper bound."""
        history = cls._history(row)
        if history is None:
            return None
        upper = row["study"]["resolved_options"]["bandwidth_bounds_per_rad"][1]
        return {
            "median_per_rad": float(np.median(history)),
            "share_at_upper_bound": float(np.mean(history >= 0.999 * upper)),
        }

    @staticmethod
    def _largest(series):
        """Return the largest difference of a time series and its time, or None."""
        if series is None:
            return None
        time, gap = series
        index = int(np.argmax(gap))
        return {
            "largest_position_difference_m": float(gap[index]),
            "time_s": float(time[index]),
        }
