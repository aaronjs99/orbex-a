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

"""anomaly.py: Keplerian true-anomaly helpers: orbital radius terms and the anomaly rate dq/dt with its reciprocal.

Copyright: Aaron John Sabu
"""

from typing import Any

import numpy as np


def orbital_radius_terms(
    q,
    *,
    eccentricity=0.0,
    alpha=0.0,
    mu: float = 3.986004418e14,
    semi_major_axis: float | None = None,
    mean_motion: float = 0.001,
    specific_angular_momentum=None,
    theta0: float = 0.0,
    solver=None,
) -> tuple[Any, Any, Any]:
    """Return ``(R, dR/dq, h)`` for the inverse-radius quadratic-drag orbit.

    ``q`` is unwrapped orbital angle in radians, ``R`` is meters, and ``h``
    is the angular-momentum integration constant in m^2/s (not its square).
    The instantaneous angular momentum is ``h * exp(-alpha*q)``. ``alpha``
    is dimensionless; this analytical orbit assumes small radial speed.

    An explicit semi-major axis is authoritative: h is recomputed using the
    current eccentricity, including a symbolic estimated eccentricity. A
    supplied h is used only when no semi-major axis is supplied. Otherwise
    the semi-major axis is inferred from the positive Keplerian mean motion.
    NumPy scalars/arrays and solver-native symbolic expressions are supported.
    The orbit exists only where its radius denominator is strictly positive;
    symbolic callers must enforce that domain in their formulation.
    """
    backend = np if solver is None else solver
    numeric = backend is np
    if not np.isfinite(mu) or mu <= 0.0:
        raise ValueError("mu must be positive")
    if numeric:
        eccentricity_values = np.asarray(eccentricity, dtype=float)
        if np.any(~np.isfinite(eccentricity_values)) or np.any(
            (eccentricity_values < 0.0) | (eccentricity_values >= 1.0)
        ):
            raise ValueError("elliptical eccentricity must satisfy 0 <= e < 1")
    if semi_major_axis is not None:
        if not np.isfinite(semi_major_axis) or semi_major_axis <= 0.0:
            raise ValueError("semi_major_axis must be positive")
        h = backend.sqrt(mu * semi_major_axis * (1.0 - eccentricity**2))
    elif specific_angular_momentum is not None:
        h = specific_angular_momentum
    else:
        if not np.isfinite(mean_motion) or mean_motion <= 0.0:
            raise ValueError("mean_motion must be positive when deriving the orbit")
        orbit_axis = (mu / mean_motion**2) ** (1.0 / 3.0)
        h = backend.sqrt(mu * orbit_axis * (1.0 - eccentricity**2))
    if numeric and (
        np.any(~np.isfinite(np.asarray(h))) or np.any(np.asarray(h) <= 0.0)
    ):
        raise ValueError("specific angular momentum must be positive")

    exponential = backend.exp(2.0 * alpha * q)
    denominator = exponential + eccentricity * backend.cos(q - theta0)
    if numeric and (
        np.any(~np.isfinite(np.asarray(denominator)))
        or np.any(np.asarray(denominator) <= 0.0)
    ):
        raise ValueError("orbital radius denominator must be positive")
    scale = h**2 * (1.0 + 4.0 * alpha**2) / mu
    radius = scale / denominator
    denominator_prime = 2.0 * alpha * exponential - eccentricity * backend.sin(
        q - theta0
    )
    radius_prime = -scale * denominator_prime / denominator**2
    return radius, radius_prime, h


def dq_dt(
    q: float,
    *,
    eccentricity: float = 0.0,
    mean_motion: float = 0.001,
    solver=None,
) -> float:
    """
    Return the true anomaly rate dq/dt in rad/s.

    Args:
        q: True anomaly (radians).
        eccentricity: Orbital eccentricity.
        mean_motion: Mean motion (rad/s).
        solver: Modeling object for symbolic math.
    """
    backend = np if solver is None else solver
    if not np.isfinite(mean_motion) or mean_motion <= 0.0:
        raise ValueError("mean_motion must be positive")
    if backend is np and np.any(
        ~np.isfinite(np.asarray(eccentricity))
        | (np.asarray(eccentricity) < 0.0)
        | (np.asarray(eccentricity) >= 1.0)
    ):
        raise ValueError("elliptical eccentricity must satisfy 0 <= e < 1")
    # Equivalent to differentiating Kepler's equation, without the removable
    # cos(q/2)/cos(E/2) singularity at apogee.
    return (
        mean_motion
        * (1.0 + eccentricity * backend.cos(q)) ** 2
        / (1.0 - eccentricity**2) ** 1.5
    )


def dt_dq(
    q: float,
    *,
    eccentricity: float = 0.0,
    mean_motion: float = 0.001,
    solver=None,
) -> float:
    """Return dt/dq in s/rad, the reciprocal of dq_dt."""
    return 1.0 / dq_dt(
        q,
        eccentricity=eccentricity,
        mean_motion=mean_motion,
        solver=solver,
    )
