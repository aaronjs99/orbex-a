"""orbit.py: Two-body orbit quantities of one position and velocity.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.mission.attached.assembly.model import positive
from orbexa.models.dynamics.attitude import finite_vector


def orbital_elements(position_eci_m, velocity_eci_m_s, mu_m3_s2=3.986004418e14):
    """Osculating two-body invariants from an actual Cartesian state."""
    r = finite_vector(position_eci_m, "Orbital position", 3)
    v = finite_vector(velocity_eci_m_s, "Orbital velocity", 3)
    mu = positive(mu_m3_s2, "Gravitational parameter")
    radius = np.linalg.norm(r)
    if radius == 0:
        raise ValueError("Orbital radius cannot be zero")
    h = np.cross(r, v)
    h_norm = np.linalg.norm(h)
    if h_norm == 0:
        raise ValueError("Radial degenerate orbits are unsupported")
    eccentricity_vector = np.cross(v, h) / mu - r / radius
    e = float(np.linalg.norm(eccentricity_vector))
    energy = float(np.dot(v, v) / 2 - mu / radius)
    axis = None if energy == 0 else -mu / (2 * energy)
    p = h_norm**2 / mu
    apogee = p / (1 - e) if energy < 0 and e < 1 else None
    return {
        "specific_energy_j_kg": energy,
        "specific_angular_momentum_m2_s": h_norm,
        "angular_momentum_direction_eci": (h / h_norm).tolist(),
        "eccentricity": e,
        "eccentricity_vector_eci": eccentricity_vector.tolist(),
        "semi_major_axis_m": axis,
        "perigee_radius_m": float(p / (1 + e)),
        "apogee_radius_m": apogee,
        "radius_m": float(radius),
        "radial_velocity_m_s": float(np.dot(r, v) / radius),
    }


def time_to_apoapsis_s(position, velocity, mu):
    """Return the time (s) until the next apoapsis for an inertial state.

    Solves Kepler's equation from the Cartesian state; returns 0.0 for an orbit with
    eccentricity below 1e-8 or when the state is within 1e-9 rad of apoapsis in mean
    anomaly.

    Inputs:
        position: position vector (m) in an inertial frame.
        velocity: velocity vector (m/s) in the same frame.
        mu: gravitational parameter (m^3/s^2).

    Raises ValueError if the orbit is not a bound ellipse.
    """
    elements = orbital_elements(position, velocity, mu)
    a, e = elements["semi_major_axis_m"], elements["eccentricity"]
    if a is None or a <= 0 or e >= 1:
        raise ValueError("Apoapsis maneuver requires a bound elliptic orbit")
    if e < 1e-8:
        return 0.0
    radius = np.linalg.norm(position)
    cosine = np.clip((1 - radius / a) / e, -1, 1)
    sine = np.dot(position, velocity) / (e * np.sqrt(mu * a))
    eccentric_anomaly = np.arctan2(sine, cosine)
    mean_anomaly = eccentric_anomaly - e * np.sin(eccentric_anomaly)
    delta = float((np.pi - mean_anomaly) % (2 * np.pi))
    if 2 * np.pi - delta < 1e-9:
        delta = 0.0
    return delta / np.sqrt(mu / a**3)
