"""carrier.py: A parallel carrier-centred transfer into rotating proximity references.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from orbexa.mission.rendezvous.routes import _point, _positive


@dataclass(frozen=True)
class CarrierTransferReference:
    """Blend a fixed reference-orbit-frame centre into a small rotating cluster.

    The dispenser offsets and, with the weight of the blend, the close-route centre
    share the target's rotation. The distant
    carrier centre (center_lvlh_m, a historical name) has zero initial velocity in
    that frame; it is never multiplied by the target rotation or angular rate.
    This declares post-release states, rather than simulating launch, ejection or
    a powered carrier trajectory.
    """

    center_lvlh_m: tuple[float, float, float]
    close_center_body_m: tuple[float, float, float]
    duration_rad: float

    def __post_init__(self):
        """Validate the centres and duration and store the centres as float tuples.

        Raises ValueError for a centre that is not a finite three-vector or a duration
        that is not positive and finite.
        """
        for name in ("center_lvlh_m", "close_center_body_m"):
            object.__setattr__(self, name, tuple(_point(getattr(self, name), name)))
        object.__setattr__(
            self,
            "duration_rad",
            _positive(self.duration_rad, "Carrier transfer duration"),
        )

    def kinematics(self, anomaly, offset_body_m, rotation, derivative, second):
        """Return the transfer kinematics of one dispenser point at an anomaly.

        The blend s rises from 0 to 1 over duration_rad as a quintic in anomaly. The
        position is (1 - s) times the fixed centre plus the rotation applied to s times
        the close centre plus the body offset.
        Inputs: anomaly (rad), offset_body_m (m), and rotation, derivative and second,
        the 3x3 rotation and its first and second anomaly derivatives.
        Outputs: the position and velocity stacked, and the velocity and acceleration
        stacked, with derivatives taken with respect to anomaly. Raises ValueError for a
        non-finite anomaly, non-finite or mis-shaped matrices or a non-proper rotation.
        """
        if not np.isfinite(anomaly):
            raise ValueError("Carrier transfer anomaly must be finite")
        offset = _point(offset_body_m, "Dispenser offset")
        matrices = [
            np.asarray(value, dtype=float) for value in (rotation, derivative, second)
        ]
        if any(
            value.shape != (3, 3) or not np.all(np.isfinite(value))
            for value in matrices
        ):
            raise ValueError("Carrier transfer needs finite rotation jets")
        r, dr, ddr = matrices
        if (
            not np.allclose(r.T @ r, np.eye(3), rtol=0, atol=1e-9)
            or abs(np.linalg.det(r) - 1.0) > 1e-9
        ):
            raise ValueError("Carrier transfer requires a proper rotation")
        t = float(np.clip(anomaly / self.duration_rad, 0.0, 1.0))
        s = 10 * t**3 - 15 * t**4 + 6 * t**5
        ds = (30 * t**2 - 60 * t**3 + 30 * t**4) / self.duration_rad
        dds = (60 * t - 180 * t**2 + 120 * t**3) / self.duration_rad**2
        center, close = (
            np.asarray(self.center_lvlh_m),
            np.asarray(self.close_center_body_m),
        )
        local = s * close + offset
        displacement = r @ close - center
        position = (1 - s) * center + r @ local
        velocity = dr @ local + ds * displacement
        acceleration = ddr @ local + 2 * ds * (dr @ close) + dds * displacement
        return np.r_[position, velocity], np.r_[velocity, acceleration]
