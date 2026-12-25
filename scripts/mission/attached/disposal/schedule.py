"""schedule.py: A numerical sensed-state request schedule; safety admission stays separate.

Copyright: Aaron John Sabu
"""

import math
from dataclasses import dataclass, replace
from numbers import Real

import numpy as np
from orbexa.mission.attached.assembly.model import positive
from orbexa.models.dynamics.attitude import finite_vector


@dataclass(frozen=True)
class ApoapsisBurnWindow:
    """Decide whether a sensed orbit state lies inside the apoapsis request window.

    With half_angle_rad of None the window is always active. minimum_eccentricity is the
    dimensionless threshold below which the orbit is treated as near circular. An orbit
    whose perigee is below entry_radius_m (m) reaches the entry interface before the
    next apoapsis, so the window stays active on it.
    """

    half_angle_rad: float | None = None
    minimum_eccentricity: float = 1e-8
    entry_radius_m: float | None = None

    def __post_init__(self):
        """Validate and normalize the window settings.

        Raises ValueError if half_angle_rad is given and is not a finite real in (0,
        pi], if minimum_eccentricity is not a finite real strictly between 0 and 1, or
        if entry_radius_m is given and is not positive.
        """
        if self.half_angle_rad is not None:
            if isinstance(self.half_angle_rad, (bool, np.bool_)) or not isinstance(
                self.half_angle_rad, Real
            ):
                raise ValueError("Apogee window angle must be a finite real value")
            angle = float(self.half_angle_rad)
            if not math.isfinite(angle) or not 0 < angle <= math.pi:
                raise ValueError("Apogee window half angle must be in (0, pi]")
            object.__setattr__(self, "half_angle_rad", angle)
        if isinstance(self.minimum_eccentricity, (bool, np.bool_)) or not isinstance(
            self.minimum_eccentricity, Real
        ):
            raise ValueError("Circular-orbit threshold must be a finite real value")  # noqa: TRY004 - refused input is a ValueError
        value = float(self.minimum_eccentricity)
        if not math.isfinite(value) or not 0 < value < 1:
            raise ValueError(
                "Circular-orbit threshold must lie strictly between zero and one"
            )
        object.__setattr__(self, "minimum_eccentricity", value)
        if self.entry_radius_m is not None:
            object.__setattr__(
                self,
                "entry_radius_m",
                positive(self.entry_radius_m, "Entry-interface radius"),
            )

    def evaluate(self, position, velocity, mu):
        """Return the window status for a position, velocity and mu.

        Always active without a half angle, and active for a near-circular orbit or an
        orbit whose perigee is below the entry radius. Otherwise active when the cosine
        of the true anomaly is at most -cos(half angle).

        Inputs:
            position: position vector (m) in an inertial frame.
            velocity: velocity vector (m/s) in the same frame.
            mu: gravitational parameter (m^3/s^2).

        Outputs:
            Dict with "active" and "rule", plus eccentricity and cosine values when
                computed.

        Raises ValueError if the vectors are not finite 3-vectors, mu or the radius is
        not positive, or the orbit is unbound or radial (when a half angle is set).
        """
        if self.half_angle_rad is None:
            return {"active": True, "rule": "continuous_requested_burn"}
        r, v = (
            finite_vector(position, "Window position", 3),
            finite_vector(velocity, "Window velocity", 3),
        )
        mu = float(mu)
        radius = float(np.linalg.norm(r))
        if not math.isfinite(mu) or mu <= 0 or radius <= 0:
            raise ValueError(
                "Apogee request window needs a valid radius and gravitational parameter"
            )
        angular_momentum = np.cross(r, v)
        if (
            float(np.dot(v, v) / 2 - mu / radius) >= 0
            or np.linalg.norm(angular_momentum) == 0
        ):
            raise ValueError(
                "An osculating apogee request window requires a bound nonradial orbit"
            )
        eccentricity_vector = np.cross(v, angular_momentum) / mu - r / radius
        eccentricity = float(np.linalg.norm(eccentricity_vector))
        if eccentricity <= self.minimum_eccentricity:
            return {
                "active": True,
                "rule": "no_unique_apogee_for_near_circular_sensed_orbit",
                "eccentricity": eccentricity,
            }
        semilatus = float(np.dot(angular_momentum, angular_momentum)) / mu
        if (
            self.entry_radius_m is not None
            and semilatus / (1 + eccentricity) < self.entry_radius_m
        ):
            return {
                "active": True,
                "rule": "perigee_below_entry_interface",
                "eccentricity": eccentricity,
            }
        cosine = float(
            np.clip(np.dot(r / radius, eccentricity_vector / eccentricity), -1.0, 1.0)
        )
        threshold = -math.cos(self.half_angle_rad)
        return {
            "active": cosine <= threshold,
            "eccentricity": eccentricity,
            "true_anomaly_cosine": cosine,
            "maximum_cosine": threshold,
            "rule": "cos(nu) <= -cos(half_angle) about the sensed osculating apogee",
        }

    def as_dict(self):
        """Return the window settings and a fixed scope string as a dict."""
        return {
            "half_angle_rad": self.half_angle_rad,
            "minimum_eccentricity": self.minimum_eccentricity,
            "entry_radius_m": self.entry_radius_m,
            "scope": "Numerical request schedule from the supplied sensed/planning state; each actual held wrench, load, fuel, state flow and entry event still requires independent admission",
        }


def supported_planning_state(physical, sensed):
    """Use a sensed center while retaining the entire admitted physical set."""
    if physical.time_s != sensed.time_s:
        raise ValueError("Burn planning needs the exact current sensed/physical clock")
    if physical.enclosure is None:
        return sensed
    from orbexa.common.intervals import IntervalBox
    from orbexa.mission.attached.assembly.flow import packed_state

    result = replace(sensed, enclosure=physical.enclosure)
    if not physical.enclosure.box.contains(IntervalBox.point(packed_state(result))):
        raise ValueError(
            "Sensed burn planning center is outside the retained whole-state support"
        )
    return result


def bounded_hold_duration(
    requested_s, remaining_s, *, current_time_s=None, deadline_s=None
):
    """Bound a hold and, when supplied, its rounded point-clock endpoint."""
    from fractions import Fraction

    requested = float(requested_s)
    if not math.isfinite(requested) or requested <= 0:
        raise ValueError("Requested burn hold must be finite and positive")
    remaining = Fraction(remaining_s)
    if remaining <= 0:
        return 0.0
    admitted = min(Fraction(requested), remaining)

    def rounded_down(value):
        """Return float(value), moved one ulp toward zero if it exceeds value."""
        result = float(value)
        return math.nextafter(result, 0.0) if Fraction(result) > value else result

    duration = rounded_down(admitted)
    if (current_time_s is None) != (deadline_s is None):
        raise ValueError(
            "Point-clock checking needs both current time and exact deadline"
        )
    if current_time_s is not None:
        current = float(current_time_s)
        deadline = Fraction(deadline_s)
        if not math.isfinite(current):
            raise ValueError("Point-clock time must be finite")
        if Fraction(current + duration) > deadline:
            endpoint = float(deadline)
            if not math.isfinite(endpoint):
                raise ValueError("Point deadline needs a finite representable endpoint")
            if Fraction(endpoint) > deadline:
                endpoint = math.nextafter(endpoint, -math.inf)
            available = Fraction(endpoint) - Fraction(current)
            if available <= 0:
                return 0.0
            admitted = min(admitted, available)
            duration = rounded_down(admitted)
        if Fraction(current + duration) > deadline:
            raise ValueError("Rounded point-clock endpoint exceeds the burn deadline")
        if duration > 0 and current + duration <= current:
            return 0.0
    if not math.isfinite(duration) or duration < 0 or Fraction(duration) > admitted:
        raise ValueError("Remaining burn hold has no supported finite duration")
    return duration
