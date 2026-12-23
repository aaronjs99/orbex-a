"""tracking.py: Tube sizes and feedback gains tried for fallback routes.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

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
    """

    label: str
    omega: str
    phi: float
    lambda_gain: float
    beta: float
    acceleration_bound: float


FAR_WIDE = TrackingShape(
    "wide", REFUGE_POSITION_COMPONENT_RADIUS_M, 30.0, 200.0, 22000.0, 120000.0
)
FAR_MEDIUM = TrackingShape("medium", ".12", 24.0, 200.0, 22000.0, 120000.0)

# The first shapes suit a precise estimate close to the target. The last two accept
# the full declared sensing error in a wider tube. A shape that cannot satisfy the
# inequalities at the present estimate is refused before any route is built.
NEAR_SHAPES = (
    TrackingShape("compact-original", ".05", 25.0, 500.0, 10000.0, 100000.0),
    TrackingShape("compact-high-gain", ".05", 25.0, 500.0, 35000.0, 120000.0),
    TrackingShape("compact-cancelled-reference", ".05", 25.0, 500.0, 40000.0, 110000.0),
    TrackingShape("compact-fast-sampling", ".05", 25.0, 500.0, 45000.0, 100000.0),
    TrackingShape(
        "compact-fast-sampling-high-gain", ".05", 25.0, 500.0, 50000.0, 110000.0
    ),
    TrackingShape("sensing-compatible", ".10", 30.0, 300.0, 22000.0, 120000.0),
    TrackingShape(
        "sensing-compatible-high-gain", ".10", 30.0, 300.0, 35000.0, 120000.0
    ),
)


# Smallest sensing error assumed on a route (m, m/rad). A narrow estimate at the start
# does not show that later sensing and observer errors stay below the installed budget.
SENSING_FLOOR = (0.03,) * 3 + (6.5,) * 3


def sensing_budget(half_widths):
    """Return the sensing error budget of a route from the current half-widths."""
    return tuple(
        max(floor, 1.1 * float(width) + 1e-8)
        for floor, width in zip(SENSING_FLOOR, half_widths, strict=True)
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
