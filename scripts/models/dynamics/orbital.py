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

The callbacks are stateless functions of the unwrapped anomaly q; all parameters
are passed as arguments and discretization is left to the consumer.

Copyright: Aaron John Sabu
"""

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

import numpy as np
from orbexa.models.dynamics.anomaly import orbital_radius_terms


@dataclass(frozen=True)
class DynamicsModel:
    """Typed wrapper for dynamics factories that still support tuple consumers."""

    A: Callable
    B: Callable
    Q: np.ndarray
    R: np.ndarray
    d: Callable
    state_bounds: list[dict[str, Any]] | None = None
    input_bounds: list[dict[str, float]] | None = None

    def as_tuple(self) -> tuple[Callable, Callable, np.ndarray, np.ndarray, Callable]:
        """Return (A, B, Q, R, d)."""
        return self.A, self.B, self.Q, self.R, self.d

    def legacy_return(self):
        """Return ((A, B, Q, R, d), (None, None), (state_bounds, input_bounds))."""
        return self.as_tuple(), (None, None), (self.state_bounds, self.input_bounds)


def _backend(kwargs: dict[str, Any]):
    """Return kwargs['solver'] if present, else numpy."""
    return kwargs.get("solver", np)


def _exp(backend, value):
    """Return exp(value) with backend.exp when the backend has one, else numpy.exp."""
    return backend.exp(value) if hasattr(backend, "exp") else np.exp(value)


def orbital_ellp_drag(
    anom_step: float | None = None,
    mean_motion: float = 0.001,
    eccentricity: float = 0.0,
    state_bounds: list[dict[str, Any]] | None = None,
    input_bounds: list[dict[str, float]] | None = None,
    alpha: float = 0.0,
    beta: float = 0.0,
    mu: float = 3.986004418e14,
    semi_major_axis: float | None = None,
    specific_angular_momentum: float | None = None,
    theta0: float = 0.0,
    time_periapsis: float = 0.0,
):
    """Physical LVLH relative dynamics, version ``physical-lvlh-v1``.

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
    ``anom_step`` is retained for API compatibility; callbacks are continuous
    in unwrapped q, and discretization is the consumer's responsibility.
    ``time_periapsis`` (s) comes with the parameter record and is unused.
    """
    if anom_step is None:
        raise ValueError("anom_step is required for orbital_ellp_drag")

    def radius_terms(q, local_kwargs):
        """Return (R, dR/dq, h) at anomaly q from orbital_radius_terms.

        Uses the enclosing orbit and drag parameters and the backend selected by
        local_kwargs.
        """
        return orbital_radius_terms(
            q,
            eccentricity=eccentricity,
            alpha=alpha,
            mu=mu,
            semi_major_axis=semi_major_axis,
            mean_motion=mean_motion,
            specific_angular_momentum=specific_angular_momentum,
            theta0=theta0,
            solver=_backend(local_kwargs),
        )

    def A_func(t, t_p=0.0, *args, **local_kwargs):
        """Return the 6x6 state matrix of the relative dynamics at anomaly q.

        Inputs: q is taken from local_kwargs['q'], else from t; t_p is unused.
        Outputs: an object-dtype numpy array.
        """
        q = local_kwargs.get("q", t)
        radius, radius_prime, h = radius_terms(q, local_kwargs)
        k = radius_prime / radius
        gamma = beta - alpha
        curvature = mu * radius * _exp(_backend(local_kwargs), 2.0 * alpha * q) / h**2
        damping = 2.0 * k - gamma
        values = [
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            [1.0 - curvature, -damping, 0.0, damping, 2.0, 0.0],
            [damping, 1.0 + 2.0 * curvature, 0.0, -2.0, damping, 0.0],
            [0.0, 0.0, -curvature, 0.0, 0.0, damping],
        ]
        return np.array(values, dtype=object)

    def B_func(*args, **local_kwargs):
        """Return the 6x3 input matrix, three zero rows above a 3x3 identity."""
        return np.vstack((np.zeros((3, 3)), np.eye(3)))

    def d_func(t, t_p=0.0, *args, **local_kwargs):
        """Return the 6-element drift term from the drag difference beta - alpha.

        Inputs: q is taken from local_kwargs['q'], else from t; t_p is unused.
        Outputs: an object-dtype numpy array.
        """
        q = local_kwargs.get("q", t)
        radius, radius_prime, _ = radius_terms(q, local_kwargs)
        gamma = beta - alpha
        values = [0.0, 0.0, 0.0, gamma * radius, -gamma * radius_prime, 0.0]
        return np.array(values, dtype=object)

    return DynamicsModel(
        A=A_func,
        B=B_func,
        Q=np.identity(6),
        R=np.identity(3),
        d=d_func,
        state_bounds=state_bounds,
        input_bounds=input_bounds,
    ).legacy_return()
