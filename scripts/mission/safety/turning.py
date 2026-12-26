"""turning.py: Predicted turning of the target and references that turn with it.

The prediction only shapes proposed routes. Tracking, geometry, force and fuel are proved
for the exact polynomial pieces, against the proved attitude and not against this one.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from numpy.polynomial.polynomial import polyder, polyval
from orbexa.mission.safety.reference import QuinticProposal, quintic_coefficients
from orbexa.models.dynamics.attitude import body_rate_derivative
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import cross
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation

_AXIS = np.array([0.0, 0.0, 1.0])


def _cross(a, b):
    """Return the cross product of two 3-vectors, faster than NumPy for a single one."""
    return np.array(cross(a, b))


@dataclass(frozen=True)
class TurningPoint:
    """Predicted target attitude at one anomaly.

    ``rotation`` maps body to reference coordinates. ``rate`` and ``rate_slope`` are the
    turning rate against the reference frame and its derivative in body coordinates,
    per radian and per radian squared of anomaly.
    """

    rotation: np.ndarray
    rate: np.ndarray
    rate_slope: np.ndarray

    def to_reference(self, position, velocity, acceleration):
        """Return the reference jet of a body-frame jet (m, m/rad, m/rad^2)."""
        w = self.rate
        return (
            self.rotation @ position,
            self.rotation @ (velocity + _cross(w, position)),
            self.rotation
            @ (
                acceleration
                + 2 * _cross(w, velocity)
                + _cross(self.rate_slope, position)
                + _cross(w, _cross(w, position))
            ),
        )

    def to_body(self, position, velocity, acceleration):
        """Return the body-frame jet of a reference jet (m, m/rad, m/rad^2)."""
        w = self.rate
        position, velocity, acceleration = (
            self.rotation.T @ np.asarray(value, dtype=float)
            for value in (position, velocity, acceleration)
        )
        velocity = velocity - _cross(w, position)
        return (
            position,
            velocity,
            acceleration
            - 2 * _cross(w, velocity)
            - _cross(self.rate_slope, position)
            - _cross(w, _cross(w, position)),
        )


class TargetTurning:
    """Torque-free prediction of the target attitude from a navigation estimate."""

    def __init__(self, setting, estimate):
        """Store the estimated attitude, body rate and inertia and the clock."""
        self.clock = setting.clock
        self.inertia = np.asarray(
            setting.design.geometry.metadata["mass_properties"]["inertia_kg_m2"],
            dtype=float,
        )
        self.start = exact(estimate.exact_event_q)
        box = estimate.target_angular_velocity_box
        rate = [float((low + high) / 2) for low, high in zip(box.lower, box.upper)]
        inertial = Rotation.from_matrix(
            np.asarray(self.clock.point(self.start).rotation, dtype=float)
            @ np.asarray(estimate.target_orientation_matrix, dtype=float)
        )
        self._initial = np.r_[inertial.as_quat(), rate]
        self._rotations = {}

    def _slope(self, q, state):
        """Return the anomaly derivative of the inertial quaternion and body rate."""
        quaternion, rate = state[:4], state[4:]
        derivative = np.r_[
            0.5 * (quaternion[3] * rate + _cross(quaternion[:3], rate)),
            -0.5 * quaternion[:3] @ rate,
            body_rate_derivative(rate, self.inertia, np.zeros(3)),
        ]
        return derivative / float(self.clock.point(q).rate_s_inv)

    def points(self, anomalies):
        """Return the TurningPoint at each increasing anomaly (rad) after the start."""
        q = [float(value) for value in anomalies]
        states = solve_ivp(
            self._slope,
            (float(self.start), q[-1]),
            self._initial,
            method="DOP853",
            t_eval=q,
            rtol=1e-10,
            atol=1e-12,
        ).y.T
        result = []
        for anomaly, state in zip(anomalies, states, strict=True):
            point = self.clock.point(anomaly)
            rotation = (
                np.asarray(point.rotation, dtype=float).T
                @ Rotation.from_quat(state[:4]).as_matrix()
            )
            rate_s = float(point.rate_s_inv)
            spin, axis = state[4:] / rate_s, rotation.T @ _AXIS
            slope = (
                body_rate_derivative(state[4:], self.inertia, np.zeros(3)) / rate_s**2
                - float(point.kappa) * spin
            )
            result.append(
                TurningPoint(rotation, spin - axis, slope + _cross(spin, axis))
            )
        return tuple(result)

    def rotations(self, anomalies):
        """Return the stacked body-to-reference matrices at increasing anomalies (rad).

        Routes of one duration share their anomalies, so each result is kept.
        """
        key = tuple(anomalies)
        if key not in self._rotations:
            self._rotations[key] = np.array(
                [point.rotation for point in self.points(anomalies)]
            )
        return self._rotations[key]


def turning_pieces(anomalies, points, initial, displacement):
    """Return pieces that turn with the target while they move to rest in its frame.

    Inputs: ``anomalies`` are the exact piece boundaries (rad) and ``points`` the
    TurningPoint at each. ``initial`` holds the reference position (m), velocity (m/rad)
    and acceleration (m/rad^2) at the first; ``displacement`` is the way to the final
    point in body coordinates (m).
    Outputs: the pieces and the jet at the last boundary, which the next piece takes.
    """
    elapsed = [float(anomaly - anomalies[0]) for anomaly in anomalies]
    first, rest = points[0].to_body(*initial), np.zeros(3)
    path = np.array(
        quintic_coefficients(elapsed[-1], first, (first[0] + displacement, rest, rest))
    )
    orders = path, polyder(path), polyder(path, 2)
    jets = [
        initial,
        *(
            point.to_reference(*(polyval(time, order) for order in orders))
            for time, point in zip(elapsed[1:], points[1:], strict=True)
        ),
    ]
    return tuple(
        QuinticProposal(first, last, before, after)
        for (first, last), (before, after) in zip(pairwise(anomalies), pairwise(jets))
    ), jets[-1]
