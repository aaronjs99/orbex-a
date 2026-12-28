"""allowance.py: Navigation error that the tubes of a plan allow for.

A plan needs one bound per axis for the difference between the measured and the true
state. It follows from the sensor model and the geometry of the fleet. It is not trusted
in flight: before each hold the executor compares the observation boxes with the bound of
the plan.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.estimation.navigation.boxes import half_widths
from orbexa.estimation.navigation.triangulation import PeerLink, Sighting, locate


class NavigationAllowance:
    """Navigation error allowed for the next plan (m for three axes, m/rad for three).

    Inputs: ``sensor`` is the StudySensorProfile; ``position_floor_m`` and
    ``velocity_floor_m_per_rad`` are the smallest allowances.
    """

    # Ratio of the allowance to the error that it is derived from.
    MARGIN = 1.5

    def __init__(self, sensor, position_floor_m, velocity_floor_m_per_rad):
        """Store the sensor model and the floors."""
        self.sensor = sensor
        self.floors = (position_floor_m, velocity_floor_m_per_rad)

    def __call__(self, estimate, *, span, step, rate_s_inv):
        """Return the allowance and its record.

        The boxes can be narrow for a moment. The allowance therefore covers the error
        that the measurements of one instant leave, carried over the longest age of a
        packet.

        Inputs: ``estimate`` is the current NavigationEstimate; ``span`` is the anomaly
        (rad) until the end of the plan, ``step`` the one of an update, and
        ``rate_s_inv`` the rate of the anomaly at the start of the plan.
        Outputs: a six-vector and a dictionary. The largest box of the fleet counts on
        each axis.
        """
        sensor, distance = self.sensor, self._range(estimate, span)
        reached = np.max(
            [half_widths(box) for box in estimate.relative_state_box_by_agent.values()],
            axis=0,
        )
        product = (
            self._radial(distance) * (1 + sensor.bearing_component_noise)
            + distance * sensor.bearing_component_noise
        )
        record = {"predicted_range_m": distance, "product_radius_m": product}
        if sensor.peer_links_in_view:
            located = record["located_radius_m"] = self._located(estimate)
            product = min(product, located)
        age = (
            sensor.maximum_delay_s
            + sensor.acquisition_period_s
            + float(step) / rate_s_inv
        )
        propagated = age * rate_s_inv * max(reached[3:])
        record["propagated_position_allowance_m"] = propagated
        position, velocity = self.floors
        floors = np.r_[np.full(3, position), np.full(3, velocity)]
        floors[:3] = np.maximum(floors[:3], self.MARGIN * product + propagated)
        return np.maximum(floors, self.MARGIN * reached + 1e-7), record

    def _radial(self, distance):
        """Return the largest error of a distance measured to the target (m)."""
        return (
            self.sensor.range_noise_m
            + self.sensor.range_bias_m
            + self.sensor.range_noise_relative * distance
        )

    def _located(self, estimate):
        """Return the largest position error (m) that directions and links leave.

        The filter's own calculation runs on the measurements that the sensor model
        expects at the present positions. The length of the vector of half-widths changes
        when the fleet turns during a plan, by up to about 30 % in samples near the
        target. ``MARGIN`` covers this.
        """
        sensor = self.sensor
        points = {
            key: np.asarray(point, dtype=float)[:3]
            for key, point in estimate.point_relative_by_agent.items()
        }
        sightings = {
            key: Sighting.expected(
                point,
                self._radial(np.linalg.norm(point)),
                sensor.bearing_component_noise,
            )
            for key, point in points.items()
        }
        links = [
            PeerLink(
                key,
                peer,
                Sighting.expected(
                    point - points[peer],
                    sensor.peer_range_error_m,
                    sensor.peer_bearing_error,
                ).box(),
            )
            for key, point in points.items()
            for peer in sorted(
                points.keys() - {key},
                key=lambda other: np.linalg.norm(point - points[other]),
            )[: sensor.peer_links_in_view]
        ]
        return max(
            float(
                np.linalg.norm(
                    half_widths(
                        locate(
                            key,
                            lambda agent: (
                                [sightings[agent].box()],
                                sightings[agent].slabs(),
                            ),
                            links,
                        )
                    )
                )
            )
            for key in points
        )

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
