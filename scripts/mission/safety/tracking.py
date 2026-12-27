"""tracking.py: Tube sizes and feedback gains tried for fallback routes.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, replace
from fractions import Fraction
from functools import cached_property
from math import sqrt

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


# Factors by which a law may be scaled along a route, and those for its start.
WIDENINGS = tuple(
    map(Fraction, ("5/4", "3/2", "7/4", "2", "5/2", "3", "7/2", "4", "5", "6"))
)
START_WIDENINGS = Fraction(1), *WIDENINGS, *(6 * factor for factor in WIDENINGS)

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

    def scaled(self, factor):
        """Return this law for a tube that is ``factor`` times as wide.

        Positions grow with the factor g and velocities with sqrt(g), the sliding gain
        falls with sqrt(g) and every acceleration stays the same. The first-exit
        inequalities then keep their terms, and those with the hold width shrink. The
        wider region contains this one, because 2 sqrt(g) <= 1 + g. The proof of a plan
        checks both for every window.
        """
        factor = _exact(factor)
        root = Fraction(round(4096 * sqrt(factor)), 4096)
        position, velocity = self.sensing_error_abs[:3], self.sensing_error_abs[3:]
        return replace(
            self,
            omega=tuple(factor * value for value in self.omega),
            phi=tuple(factor / root * value for value in self.phi),
            lambda_gain=tuple(value / root for value in self.lambda_gain),
            sensing_error_abs=(
                *(factor * value for value in position),
                *(root * value for value in velocity),
            ),
        )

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
    """The tracking law of every chaser on one fallback route.

    ``members`` holds the laws at the start of the route. ``growth`` lists anomalies
    (rad) in ascending order, each with the factor by which all tubes are wider from
    there on.
    """

    members: Mapping[str, TrackingLaw]
    growth: tuple[tuple[float, Fraction], ...] = ()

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

    @cached_property
    def _stages(self):
        """Return the laws of every chaser for each factor of the growth."""
        return {
            factor: {key: law.scaled(factor) for key, law in self.members.items()}
            for _, factor in self.growth
        }

    def factor(self, q):
        """Return how many times wider the tubes are at anomaly q than at the start."""
        reached = [factor for start, factor in self.growth if start <= float(q)]
        return reached[-1] if reached else Fraction(1)

    def at(self, q):
        """Return the law of every chaser for a window that starts at anomaly q."""
        return self._stages.get(self.factor(q), self.members)

    def position_errors(self, q):
        """Return the largest position error (m) that each law accepts at anomaly q."""
        return {key: max(law.sensing_error_abs[:3]) for key, law in self.at(q).items()}

    def capped(self, factor):
        """Return these laws without the growth above a factor."""
        return replace(
            self, growth=tuple(row for row in self.growth if row[1] <= factor)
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
