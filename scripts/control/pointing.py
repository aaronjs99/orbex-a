"""pointing.py: Bound on the thrust direction error of body-fixed nozzles in one hold.

A chaser delivers its force along nozzles that turn with the bus, while the command is
fixed in the reference frame during a hold. The command is resolved with the measured
attitude, extrapolated to the middle of the hold. The direction error then has two
parts: the error of that attitude and the turn of the bus in half a hold.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass

from orbexa.models.dynamics.reference_frame import exact


@dataclass(frozen=True)
class ThrustPointingBound:
    """Declared limits of a chaser bus from which the direction error follows.

    ``attitude_error_rad`` and ``rate_error_rad_s`` bound the measured attitude (rad)
    and body rate (rad/s) at the start of a hold. ``body_rate_rad_s`` and
    ``angular_acceleration_rad_s2`` bound the norms of the true rate (rad/s) and of its
    derivative (rad/s^2). They are limits that the attitude flight must keep; the
    chaser attitude stage checks them.
    """

    attitude_error_rad: float
    rate_error_rad_s: float
    body_rate_rad_s: float
    angular_acceleration_rad_s2: float

    def __post_init__(self):
        """Store the limits as exact values; raise ValueError unless all are positive."""
        for name in tuple(vars(self)):
            value = exact(getattr(self, name))
            if value <= 0:
                raise ValueError("Thrust pointing limits must be positive")
            object.__setattr__(self, name, value)

    @classmethod
    def from_record(cls, record):
        """Rebuild the limits from a saved mission record; None stays None."""
        if record is None:
            return None
        return cls(**{name: record[name] for name in cls.__dataclass_fields__})

    def allowance_rad(self, hold_s, reference_rate_rad_s):
        """Return an upper bound (rad, exact) on the direction error during one hold.

        The rotation between the assumed and the true bus attitude, seen from the
        reference frame, is at most the attitude error, plus the error of the
        extrapolation over half a hold, plus the turn in half a hold relative to a
        frame that itself turns at ``reference_rate_rad_s``. Rotation angles add at
        most, so the bound holds at every time of the hold.

        Inputs:
            hold_s: longest physical duration of a hold (s).
            reference_rate_rad_s: largest turning rate of the reference frame (rad/s).
        """
        half, reference = exact(hold_s) / 2, exact(reference_rate_rad_s)
        if half <= 0 or reference < 0:
            raise ValueError("A hold needs a positive duration and a nonnegative rate")
        extrapolation = (
            self.rate_error_rad_s * half
            + self.angular_acceleration_rad_s2 * half * half / 2
        )
        return (
            self.attitude_error_rad
            + extrapolation
            + (self.body_rate_rad_s + reference) * half
        )

    def as_dict(self):
        """Return the limits as numbers in rad, rad/s and rad/s^2."""
        return {name: float(value) for name, value in vars(self).items()}
