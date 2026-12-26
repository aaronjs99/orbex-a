"""steady.py: Tube size at constant errors and the bandwidth that makes it smallest.

A higher bandwidth shrinks the part of the tube that thruster and model error cause.
It amplifies the measurement error and the drift during a hold by the same factor, so
one bandwidth is best. The estimate leaves out the coupling of the axes by the
relative motion, which is small beside the sliding gain. It explains tube sizes and
bounds nothing; the mission uses the complete stage bounds of ``sample_hold``.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def decay_rate(bandwidth, sliding_gain, hold):
    """Return the decay rate (1/rad) of the sliding radius with the drift of a hold.

    At zero or below, the drift outgrows the feedback.
    """
    return bandwidth - hold * (
        2 * sliding_gain**2 + 5 * sliding_gain * bandwidth + bandwidth**2
    )


def base_growth(bandwidth, sliding_gain, hold):
    """Return the steady tube forcing that one unit of thruster or model error causes.

    It is above one: the error also acts between two measurements, and the larger tube
    drifts more. The decay rate must be positive.
    """
    direct = 1 + hold * (sliding_gain + bandwidth)
    return direct * bandwidth / decay_rate(bandwidth, sliding_gain, hold)


@dataclass(frozen=True)
class SteadyTube:
    """Sliding radius that a tube reaches at constant errors, one value per axis.

    The position radius is the sliding radius divided by the sliding gain.

    Inputs:
        base: bound of the thruster and model error (m/rad^2).
        fixed_measurement: measurement forcing at zero bandwidth (m/rad^2).
        scaled_measurement: growth of that forcing with the bandwidth (m/rad).
        sliding_gain: gain of the position error (1/rad).
        hold: reference anomaly (rad) during which one command is held.
    """

    base: np.ndarray
    fixed_measurement: np.ndarray
    scaled_measurement: np.ndarray
    sliding_gain: np.ndarray
    hold: float

    def _numerator(self):
        """Return the constant and the linear coefficient of the forcing."""
        error = self.base + self.fixed_measurement
        return (
            error * (1 + self.hold * self.sliding_gain),
            self.scaled_measurement + self.hold * error,
        )

    def radius(self, bandwidth):
        """Return the sliding radius (m/rad) at ``bandwidth`` (1/rad).

        It is infinite where the drift during a hold outgrows the feedback.
        """
        constant, linear = self._numerator()
        decay = decay_rate(bandwidth, self.sliding_gain, self.hold)
        with np.errstate(divide="ignore"):
            return np.where(
                decay > 0,
                (constant + linear * bandwidth) / np.maximum(decay, 0),
                np.inf,
            )

    def best_bandwidth(self):
        """Return the bandwidth (1/rad) with the smallest sliding radius.

        It is the positive root of the derivative of ``radius``.
        """
        constant, linear = self._numerator()
        ratio, gain = constant / linear, self.sliding_gain
        return (
            np.sqrt(
                ratio**2 + ratio * (1 / self.hold - 5 * gain) + 2 * gain**2,
            )
            - ratio
        )
