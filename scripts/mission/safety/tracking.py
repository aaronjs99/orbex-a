"""tracking.py: Tube sizes and feedback gains tried for fallback routes.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property

from orbexa.common.intervals import IntervalBox, _exact
from orbexa.control.fallback.refuge import (
    RefugeTrackingSpec,
    _add,
    feedback_range,
    first_exit_margins,
)
from orbexa.mission.safety.proximity import REFUGE_POSITION_COMPONENT_RADIUS_M


@dataclass(frozen=True)
class TrackingShape:
    """Tube size and gains of one feedback law, equal on every axis.

    ``omega`` is the position half-width (m), ``phi`` the sliding half-width (m/rad),
    ``lambda_gain`` the sliding gain (1/rad), ``beta`` the switching acceleration and
    ``acceleration_bound`` the largest physical acceleration (m/rad^2).
    ``sensing_error_m`` is the smallest position error that the law is proved for. A
    narrow estimate at the start does not show that later errors stay small, and a wide
    tube accepts a larger error at no cost.
    """

    label: str
    omega: str
    phi: float
    lambda_gain: float
    beta: float
    acceleration_bound: float
    sensing_error_m: float = 0.03


FAR_WIDE = TrackingShape(
    "wide", REFUGE_POSITION_COMPONENT_RADIUS_M, 30.0, 200.0, 22000.0, 120000.0, 0.08
)
FAR_MEDIUM = TrackingShape("medium", ".12", 24.0, 200.0, 22000.0, 120000.0, 0.05)

# Neighboring stations on one attachment face are close together, so only a narrow tube
# separates two chasers there. A tube is a box on fixed axes, so it takes the most room
# between two stations when their direction lies diagonal to them. The closest shape
# separates stations 1.5 m apart in every direction, but tracks smaller reference
# accelerations than the narrow one. The shapes are listed from the narrowest tube to the
# widest. The wide shapes accept a larger sensing error. A shape
# that cannot satisfy the inequalities at the present estimate is refused before any
# route is built.
CLOSEST = TrackingShape("closest", ".053", 25.9, 490.0, 42000.0, 120000.0)
NEAR_SHAPES = (
    CLOSEST,
    TrackingShape("narrow", ".06", 21.0, 350.0, 30000.0, 120000.0),
    TrackingShape("sensing-compatible", ".10", 30.0, 300.0, 22000.0, 120000.0),
    TrackingShape(
        "sensing-compatible-high-gain", ".10", 30.0, 300.0, 35000.0, 120000.0
    ),
)


# Smallest velocity error that every law is proved for (m/rad).
VELOCITY_SENSING_ERROR = 6.5


def sensing_budget(shape, half_widths):
    """Return the sensing error budget of a shape from the current half-widths."""
    floors = (shape.sensing_error_m,) * 3 + (VELOCITY_SENSING_ERROR,) * 3
    return tuple(
        max(floor, 1.1 * float(width) + 1e-8)
        for floor, width in zip(floors, half_widths, strict=True)
    )


@dataclass(frozen=True)
class TrackingLaw:
    """One tracking shape with the hold, limits and error budgets of a fleet.

    The vectors hold one exact value per axis: three for each gain and width, six for
    ``sensing_error_abs`` (m, m/rad) and nine for ``reference_error_abs`` (m, m/rad,
    m/rad^2). ``maximum_hold`` is in rad and ``input_limits`` in m/rad^2.
    """

    label: str
    omega: tuple[Fraction, ...]
    phi: tuple[Fraction, ...]
    lambda_gain: tuple[Fraction, ...]
    beta: tuple[Fraction, ...]
    acceleration_bound: tuple[Fraction, ...]
    maximum_hold: Fraction
    input_limits: IntervalBox
    sensing_error_abs: tuple[Fraction, ...]
    actuator_error_abs: tuple[Fraction, ...]
    command_rounding_abs: tuple[Fraction, ...] = (Fraction(1, 10**9),) * 3
    reference_error_abs: tuple[Fraction, ...] = (Fraction(0),) * 9

    @classmethod
    def from_shape(cls, shape, *, setting, sensing_error_abs, maximum_hold):
        """Return the law of a shape under a setting and a sensing error budget."""
        return cls(
            shape.label,
            *(
                (_exact(value),) * 3
                for value in (
                    shape.omega,
                    shape.phi,
                    shape.lambda_gain,
                    shape.beta,
                    shape.acceleration_bound,
                )
            ),
            maximum_hold,
            setting.input_limits,
            tuple(map(_exact, sensing_error_abs)),
            tuple(map(_exact, setting.actuator_error_abs)),
        )

    @cached_property
    def reference_acceleration_limit(self):
        """Return the largest reference acceleration this law can track, per axis.

        It assumes the least forcing any window has, the actuator and rounding errors,
        and a reference that stays constant during a hold. A route above the limit
        (m/rad^2) is therefore refused by the complete proof as well. None means that
        the law cannot hold even a resting reference.
        """
        still = (Fraction(0),) * 3
        forcing = _add(self.actuator_error_abs, self.command_rounding_abs)
        margins = first_exit_margins(self, still, still, forcing)
        limit = tuple(
            min(slack, upper - used, -lower - used)
            for slack, lower, upper, used in zip(
                margins.acceleration,
                self.input_limits.lower,
                self.input_limits.upper,
                _add(feedback_range(self), forcing),
            )
        )
        return None if margins.refusals or min(limit) < 0 else limit

    def tracks(self, acceleration):
        """Return whether this law can track a peak acceleration per axis (m/rad^2)."""
        return all(
            peak <= limit
            for peak, limit in zip(acceleration, self.reference_acceleration_limit)
        )

    def command_range(self, acceleration):
        """Return the commands of this law along a reference acceleration box."""
        padding = _add(
            feedback_range(self), self.actuator_error_abs, self.command_rounding_abs
        )
        return IntervalBox(
            tuple(value - pad for value, pad in zip(acceleration.lower, padding)),
            tuple(value + pad for value, pad in zip(acceleration.upper, padding)),
        )

    def spec(self, start, end, context, resource, propulsion):
        """Return the tracking specification of one window.

        Inputs: ``start`` and ``end`` (rad); the member's ControlContext; the
        CommandResourceBound of the window and the propulsion bounds behind it.
        """
        return RefugeTrackingSpec(
            start,
            end,
            context,
            self.omega,
            self.phi,
            self.lambda_gain,
            self.beta,
            self.maximum_hold,
            self.acceleration_bound,
            self.input_limits,
            self.sensing_error_abs,
            self.actuator_error_abs,
            self.command_rounding_abs,
            self.reference_error_abs,
            resource.fuel_upper_kg / (end - start),
            propulsion.available_fuel_kg,
            resource.proof_reference,
            (
                propulsion.declaration,
                "Mass upper bound and Isp lower bound remain valid throughout the finite route",
                "Unknown proper body rotation uses the outward sqrt(3 sum max|u_i|^2) bound, capped by 3 max|u|, with explicit attitude allocation",
            ),
        )


@dataclass(frozen=True)
class FleetLaws:
    """The tracking law of every chaser on one fallback route."""

    members: Mapping[str, TrackingLaw]

    @classmethod
    def uniform(cls, law, chasers):
        """Return the assignment of one law to all chasers."""
        return cls(dict.fromkeys(chasers, law))

    @classmethod
    def narrowest(cls, laws, peaks):
        """Return the first law for each chaser that tracks its peak acceleration.

        Inputs: ``laws`` from the narrowest tube to the widest; ``peaks`` maps each
        chaser to its peak acceleration per axis (m/rad^2). A chaser that no law can
        track gets the last one, which the screening then excludes.
        """
        return cls(
            {
                key: next((law for law in laws if law.tracks(peak)), laws[-1])
                for key, peak in peaks.items()
            }
        )

    @property
    def label(self):
        """Return the label of a common law, or each label with its chasers."""
        groups = {}
        for key, law in self.members.items():
            groups.setdefault(law.label, []).append(key)
        if len(groups) == 1:
            return next(iter(groups))
        return "; ".join(
            f"{label}: {', '.join(keys)}" for label, keys in groups.items()
        )
