"""relevance.py: Compare the drag uncertainty of a study with the tubes of a recorded approach.

A tube grows with the bound on everything that pushes a chaser off its plan. Exact
knowledge of the drag removes at most the drag uncertainty from this bound, so the ratio of
the two limits what any drag estimator could change in the tubes.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np


class DragRelevance:
    """Relate the drag uncertainty to the recorded bound that drives the tubes.

    Inputs:
        gap_m_s2: largest acceleration difference of any two drag candidates (m/s^2).
        bias_m_s2: declared constant thruster error per component (m/s^2).
        slowest_rate_s_inv: lower bound on the rate of the reference anomaly (rad/s).
    """

    # A source with a smaller share of the bound changes a tube by less than this share.
    noticeable_share = 0.1

    def __init__(self, gap_m_s2, bias_m_s2, slowest_rate_s_inv):
        """Store the declared bounds."""
        self.gap_m_s2, self.bias_m_s2 = float(gap_m_s2), float(bias_m_s2)
        self.slowest_rate_s_inv = float(slowest_rate_s_inv)

    def __call__(self, approach):
        """Return the comparison for a saved approach.

        Inputs: ``approach`` is the ``result`` of ``mission_data.json``.
        Outputs: a dictionary with the least and median bound of all nodes and components
        of all plans (m/s^2), the largest and median share of the drag uncertainty, and two
        factors on the air density. With the first, the drag uncertainty exceeds the
        thruster bias. With the second, it is ``noticeable_share`` of the median bound
        while all other sources stay the same. Raises ValueError when no plan was saved.
        """
        plans = [
            np.ravel(plan["stage_forcing"]["disturbance_bound"])
            for history in approach.get("tube_profiles", {}).values()
            for plan in history
        ]
        if not plans:
            raise ValueError("The approach has no saved plan")
        bound = np.concatenate(plans) * self.slowest_rate_s_inv**2
        median, least = float(np.median(bound)), float(bound.min())
        share = self.noticeable_share
        return {
            "drag_acceleration_gap_m_s2": self.gap_m_s2,
            "thruster_bias_m_s2": self.bias_m_s2,
            "tube_forcing_m_s2": {"least": least, "median": median},
            "drag_share_of_tube_forcing": {
                "largest": self.gap_m_s2 / least,
                "median": self.gap_m_s2 / median,
            },
            "density_factor_to_exceed_thruster_bias": self.bias_m_s2 / self.gap_m_s2,
            "noticeable_share": share,
            "density_factor_for_noticeable_share": share
            * (median - self.gap_m_s2)
            / ((1 - share) * self.gap_m_s2),
        }
