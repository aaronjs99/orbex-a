# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu                                *
# * Contact: aaronjs@ucla.edu                               *
# *                                                         *
# ***********************************************************/

"""anomaly.py: Orbital radius and its anomaly derivative under quadratic drag.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np


def orbital_radius_terms(
    q,
    *,
    eccentricity,
    alpha,
    mu: float,
    semi_major_axis: float,
    theta0: float = 0.0,
):
    """Return ``(R, dR/dq, h)`` for the inverse-radius quadratic-drag orbit.

    ``q`` is unwrapped orbital angle in radians, ``R`` is meters, and ``h``
    is the angular-momentum integration constant in m^2/s (not its square).
    The instantaneous angular momentum is ``h * exp(-alpha*q)``. ``alpha``
    is dimensionless; this analytical orbit assumes small radial speed.

    NumPy scalars and arrays are supported. Raises ValueError for an invalid
    parameter or where the radius denominator is not strictly positive, because the
    orbit exists only where it is.
    """
    if not np.isfinite(mu) or mu <= 0.0:
        raise ValueError("mu must be positive")
    eccentricity_values = np.asarray(eccentricity, dtype=float)
    if np.any(~np.isfinite(eccentricity_values)) or np.any(
        (eccentricity_values < 0.0) | (eccentricity_values >= 1.0)
    ):
        raise ValueError("elliptical eccentricity must satisfy 0 <= e < 1")
    if not np.isfinite(semi_major_axis) or semi_major_axis <= 0.0:
        raise ValueError("semi_major_axis must be positive")
    h = np.sqrt(mu * semi_major_axis * (1.0 - eccentricity**2))

    exponential = np.exp(2.0 * alpha * q)
    denominator = exponential + eccentricity * np.cos(q - theta0)
    if np.any(~np.isfinite(np.asarray(denominator))) or np.any(
        np.asarray(denominator) <= 0.0
    ):
        raise ValueError("orbital radius denominator must be positive")
    scale = h**2 * (1.0 + 4.0 * alpha**2) / mu
    radius = scale / denominator
    denominator_prime = 2.0 * alpha * exponential - eccentricity * np.sin(q - theta0)
    radius_prime = -scale * denominator_prime / denominator**2
    return radius, radius_prime, h
