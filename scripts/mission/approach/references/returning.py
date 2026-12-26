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

    ``start`` and ``duration`` are in rad of anomaly. ``shared`` is an offset of the whole
    fleet that keeps the axes of the reference-orbit frame. ``turning`` holds one offset
    per chaser that turns with the target. Each is a quintic with the lowest power first
    and one column per axis (m).
    """

    start: float
    duration: float
    shared: np.ndarray
    turning: tuple[np.ndarray, ...]

    @classmethod
    def plan(
        cls,
        start,
        offsets,
        rotation,
        derivative,
        *,
        keep_mean,
        speed,
        acceleration,
        minimum_duration,
    ):
        """Return the fade of the given offsets within speed and acceleration limits.

        The reference points of the fleet turn with the target. Offsets that turn too keep
        the chasers apart while they fade; in fixed axes the chasers would cut across the
        turning cluster. Far from the target, the mean offset can be long and must not
        turn, so ``keep_mean`` leaves it in the axes of the reference-orbit frame.
        Inputs: ``offsets`` is a (chasers, 2, 3) array with the position (m) and velocity
        (m/rad) of each chaser relative to its reference in that frame. ``rotation`` and
        ``derivative`` are the target rotation at ``start`` and its change per rad.
        ``speed`` (m/rad) limits the return of an offset at rest and ``acceleration``
        (m/rad^2) the whole return. The fleet shares one duration of at least
        ``minimum_duration`` (rad).
        """
        offsets = np.asarray(offsets, dtype=float)
        shared = offsets.mean(axis=0) if keep_mean else np.zeros((2, 3))
        own = offsets - shared
        turning = np.stack(
            [own[:, 0] @ rotation, own[:, 1] @ rotation + own[:, 0] @ derivative],
            axis=1,
        )
        position, velocity = np.linalg.norm(turning, axis=-1).max(
            axis=0
        ) + np.linalg.norm(shared, axis=-1)
        # A unit quintic step has the peak speed 15/8 and acceleration 10/sqrt(3). The
        # return from a unit velocity has a peak acceleration below 4.
        duration = max(
            minimum_duration,
            1.875 * position / speed,
            np.sqrt(10 / np.sqrt(3) * position / acceleration)
            + 4 * velocity / acceleration,
        )
        rest = np.zeros(3)
        fades = tuple(
            np.array(
                quintic_coefficients(duration, (*offset, rest), (rest, rest, rest))
            )
            for offset in (shared, *turning)
        )
        return cls(float(start), float(duration), fades[0], fades[1:])

    def kinematics(self, index, anomaly, rotation, derivative, second):
        """Return a chaser's offset (m) and its two derivatives per rad of anomaly.

        Inputs: the target rotation at ``anomaly`` and its two derivatives.
        Outputs: a (3, 3) array in the reference-orbit frame.
        """
        elapsed = anomaly - self.start
        if elapsed >= self.duration:
            return np.zeros((3, 3))
        shared, own = (
            np.array(
                [polyval(max(elapsed, 0.0), polyder(path, order)) for order in range(3)]
            )
            for path in (self.shared, self.turning[index])
        )
        return shared + np.array(
            [
                rotation @ own[0],
                derivative @ own[0] + rotation @ own[1],
                second @ own[0] + 2 * derivative @ own[1] + rotation @ own[2],
            ]
        )
