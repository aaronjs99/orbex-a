"""returning.py: Smooth return of a displaced fleet to its reference.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.polynomial.polynomial import polyder, polyval
from orbexa.mission.safety.reference import quintic_coefficients


@dataclass(frozen=True)
class FleetReturn:
    """Offsets from a reference that fade to zero with continuous acceleration.

    ``start`` and ``duration`` are in rad of anomaly. ``coefficients`` holds one
    quintic per chaser with the lowest power first and one column per axis (m). With
    ``body_fixed`` the offsets turn with the target; otherwise they keep the axes of the
    reference frame.
    """

    start: float
    duration: float
    coefficients: tuple[np.ndarray, ...]
    body_fixed: bool

    @classmethod
    def plan(cls, start, offsets, *, speed, acceleration, minimum_duration, body_fixed):
        """Return the fade of the given offsets within speed and acceleration limits.

        Inputs: ``offsets`` is a (chasers, 2, 3) array with the position (m) and velocity
        (m/rad) of each chaser relative to its reference. ``speed`` (m/rad) limits the
        return of an offset at rest and ``acceleration`` (m/rad^2) the whole return. The
        fleet shares one duration of at least ``minimum_duration`` (rad).
        """
        position, velocity = np.linalg.norm(offsets, axis=-1).max(axis=0)
        # A unit quintic step has the peak speed 15/8 and acceleration 10/sqrt(3). The
        # return from a unit velocity has a peak acceleration below 4.
        duration = max(
            minimum_duration,
            1.875 * position / speed,
            np.sqrt(10 / np.sqrt(3) * position / acceleration)
            + 4 * velocity / acceleration,
        )
        rest = np.zeros(3)
        return cls(
            float(start),
            float(duration),
            tuple(
                np.array(
                    quintic_coefficients(duration, (*offset, rest), (rest, rest, rest))
                )
                for offset in np.asarray(offsets, dtype=float)
            ),
            body_fixed,
        )

    def kinematics(self, index, anomaly):
        """Return a chaser's offset (m) and its two derivatives per rad of anomaly."""
        elapsed = anomaly - self.start
        if elapsed >= self.duration:
            return np.zeros((3, 3))
        path = self.coefficients[index]
        return np.array(
            [polyval(max(elapsed, 0.0), polyder(path, order)) for order in range(3)]
        )
