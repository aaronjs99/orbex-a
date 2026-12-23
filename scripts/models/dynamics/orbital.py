# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu, Brett T. Lopez                *
# * Contact: {aaronjs, btlopez}@ucla.edu                    *
# *                                                         *
# ***********************************************************/

"""orbital.py: Continuous elliptical relative dynamics with quadratic drag.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import ClassVar

import numpy as np
from orbexa.models.dynamics.anomaly import orbital_radius_terms


@dataclass(frozen=True)
class OrbitalDragDynamics:
    """Relative dynamics ``x' = A(q) x + B u + d(q)``, version ``physical-lvlh-v1``.

    The six states are ``[p, dp/dq]`` with p in meters and dp/dq in m/rad.
    Axes are x opposite the transverse direction, y radially outward, and z
    along the target's orbital angular momentum. They form a right-handed
    frame; x is not opposite the full velocity on an eccentric orbit.

    Inputs are anomaly accelerations in m/rad^2, so B has a lower identity.
    A physical thruster acceleration in m/s^2 must be divided by (dq/dt)^2
    before applying it here. All geometry therefore acts on physical meters.

    The model uses Carter--Humi's pre-transformation, small-separation and
    small-radial-speed approximation with inverse-radius quadratic drag.
    Alpha/beta are dimensionless target/chaser drag constants, not C_D.
    It is not a full atmosphere or nonlinear two-spacecraft propagator.
    No-drag circular motion reduces to HCW in the stated axis convention.
    A and d are continuous in the unwrapped anomaly q (rad), and discretization is
    the consumer's responsibility. ``mu`` is in m^3/s^2, ``semi_major_axis`` in m and
    ``theta0``, the perigee anomaly, in rad.
    """

    eccentricity: float
    alpha: float
    beta: float
    mu: float
    semi_major_axis: float
    theta0: float = 0.0

    input_matrix: ClassVar[np.ndarray] = np.vstack((np.zeros((3, 3)), np.eye(3)))

    @classmethod
    def from_parameters(cls, parameters: Mapping[str, float]) -> OrbitalDragDynamics:
        """Build the dynamics from a parameter record; other entries are ignored."""
        return cls(
            **{
                name: parameters[name]
                for name in ("eccentricity", "alpha", "beta", "mu", "semi_major_axis")
            },
            theta0=parameters.get("theta0", 0.0),
        )

    def _radius_terms(self, q):
        """Return (R, dR/dq, h) of the target orbit at anomaly q (rad)."""
        return orbital_radius_terms(
            q,
            eccentricity=self.eccentricity,
            alpha=self.alpha,
            mu=self.mu,
            semi_major_axis=self.semi_major_axis,
            theta0=self.theta0,
        )

    def state_matrix(self, q: float) -> np.ndarray:
        """Return the 6x6 matrix A at anomaly q (rad)."""
        radius, radius_prime, h = self._radius_terms(q)
        k = radius_prime / radius
        gamma = self.beta - self.alpha
        curvature = self.mu * radius * np.exp(2.0 * self.alpha * q) / h**2
        damping = 2.0 * k - gamma
        return np.array(
            [
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                [1.0 - curvature, -damping, 0.0, damping, 2.0, 0.0],
                [damping, 1.0 + 2.0 * curvature, 0.0, -2.0, damping, 0.0],
                [0.0, 0.0, -curvature, 0.0, 0.0, damping],
            ]
        )

    def disturbance(self, q: float) -> np.ndarray:
        """Return the six entries of d at anomaly q (rad), from beta - alpha."""
        radius, radius_prime, _ = self._radius_terms(q)
        gamma = self.beta - self.alpha
        return np.array([0.0, 0.0, 0.0, gamma * radius, -gamma * radius_prime, 0.0])
