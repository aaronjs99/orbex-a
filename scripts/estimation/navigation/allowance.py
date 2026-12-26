"""allowance.py: Navigation error that the tubes of a plan allow for.

A plan needs one bound per axis for the difference between the measured and the true
state. The declared bound follows from the sensor model. The learned bound follows from
the errors that navigation reached in the last updates. Neither is trusted in flight:
before each hold the executor compares the observation boxes with the bound of the plan.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import deque

import numpy as np
from orbexa.estimation.navigation.boxes import half_widths


class NavigationAllowance:
    """Navigation error allowed for the next plan (m for three axes, m/rad for three).

    Inputs: ``sensor`` is the StudySensorProfile; ``position_floor_m`` and
    ``velocity_floor_m_per_rad`` are the smallest declared allowances;
    ``learning_updates`` is the number of planned updates whose errors are kept. Zero
    keeps the declared allowance.
    """

    # Ratio of the allowance to the error that it is derived from.
    MARGIN = 1.5

    def __init__(
        self, sensor, position_floor_m, velocity_floor_m_per_rad, learning_updates=0
    ):
        """Start without learned errors."""
        self.sensor = sensor
        self.floors = (position_floor_m, velocity_floor_m_per_rad)
        self.reached = deque(maxlen=learning_updates)

    def __call__(self, estimate, *, span, step, rate_s_inv):
        """Return the allowance and its record.

        Inputs: ``estimate`` is the current NavigationEstimate; ``span`` is the anomaly
        (rad) until the end of the plan, ``step`` the one of an update, and
        ``rate_s_inv`` the rate of the anomaly at the start of the plan.
        Outputs: a six-vector and a dictionary. The largest box of the fleet counts on
        each axis. State change: keeps its half-widths for the later plans.
        """
        reached = np.max(
            np.array(
                [
                    half_widths(box)
                    for box in estimate.relative_state_box_by_agent.values()
                ]
            ),
            axis=0,
        )
        allowance, record = self._declared(
            reached, self._range(estimate, span), step, rate_s_inv
        )
        self.reached.append(reached)
        if self.reached.maxlen and len(self.reached) == self.reached.maxlen:
            learned = self.MARGIN * np.max(self.reached, axis=0) + 1e-7
            record["declared"] = allowance.tolist()
            allowance = np.minimum(allowance, learned)
        return allowance, record

    @staticmethod
    def _range(estimate, span):
        """Return the largest distance (m) from the target until the end of the plan."""
        distance = max(
            np.linalg.norm(
                np.abs(np.asarray(estimate.point_relative_by_agent[key])[:3])
                + half_widths(box)[:3]
            )
            for key, box in estimate.relative_state_box_by_agent.items()
        )
        distance += float(span) * max(
            np.linalg.norm(np.asarray(value)[3:])
            for value in estimate.point_relative_by_agent.values()
        )
        return distance + 0.5 * 100000.0 * float(span) ** 2

    def _declared(self, reached, distance, step, rate_s_inv):
        """Return the allowance of the sensor model and its record.

        The boxes can be narrow for a moment. The declared allowance therefore covers
        the error of a single position fix at ``distance`` (m), carried over the
        longest age of a packet.
        """
        sensor = self.sensor
        radial = (
            sensor.range_noise_m
            + sensor.range_bias_m
            + sensor.range_noise_relative * distance
        )
        product = (
            radial * (1 + sensor.bearing_component_noise)
            + distance * sensor.bearing_component_noise
        )
        age = (
            sensor.maximum_delay_s
            + sensor.acquisition_period_s
            + float(step) / rate_s_inv
        )
        propagated = age * rate_s_inv * max(reached[3:])
        position, velocity = self.floors
        floors = np.r_[np.full(3, position), np.full(3, velocity)]
        floors[:3] = np.maximum(floors[:3], self.MARGIN * product + propagated)
        return np.maximum(floors, self.MARGIN * reached + 1e-7), {
            "predicted_range_m": distance,
            "product_radius_m": product,
            "propagated_position_allowance_m": propagated,
        }
