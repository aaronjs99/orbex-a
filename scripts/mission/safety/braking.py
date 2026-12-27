"""braking.py: Exact fleet routes with separate common and relative braking.

These curves propose a finite refuge. They do not certify tracking, force,
fuel, obstacle clearance or entry from an uncertain state; the route proof
must show all of those before admission.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from fractions import Fraction

from orbexa.common.intervals import _exact
from orbexa.control.fallback.polynomial import (
    PolynomialReferencePiece,
    _polynomial_shift,
)
from orbexa.control.fallback.refuge import _vec


def coordinated_braking(
    *,
    initial_states: Mapping[str, Sequence],
    start,
    common_duration,
    relative_duration,
    holding_duration,
    outward_displacement=(0, 0, 0),
    spread=0,
) -> dict[str, tuple[PolynomialReferencePiece, ...]]:
    """Stop velocity differences before stopping the fleet's shared velocity.

    All derivatives use the caller's single declared clock. For initial
    position p_i, velocity v_i, fleet mean v_c and w_i=v_i-v_c, the route is

        p_i(t) = p_i + v_c*b_Tc(t) + w_i*b_Tr(t) + (d + g*(p_i-p_c))*s_Tc(t).

    Here b_T'= (1-t/T)^3 until T and zero afterwards, b_T(T)=T/4,
    and s_T is the quintic zero-velocity/acceleration unit step. p_c is the mean
    position, d the outward displacement and g the spread. The terms with v_c and d
    cancel exactly in every same-time peer difference. After Tr the peers only move
    apart by their share of g, while shared braking continues to Tc.
    A constant holding piece follows; every join is exactly C2. The result holds
    the pieces of every member in order.

    Duration selection is a planning choice, not a force or safety claim.
    No chaser's state, uncertainty radius or physical clearance is modified.
    """
    if not isinstance(initial_states, Mapping) or not initial_states:
        raise ValueError(
            "A nonempty named fleet of six-state initial conditions is required"
        )
    if any(not isinstance(key, str) or not key.strip() for key in initial_states):
        raise ValueError("Fleet members need nonempty distinct string identities")
    states = {
        key: _vec(value, 6, "initial fleet state")
        for key, value in initial_states.items()
    }
    q, common, relative, hold = map(
        _exact, (start, common_duration, relative_duration, holding_duration)
    )
    if not 0 < relative <= common or hold <= 0:
        raise ValueError(
            "Braking requires 0 < relative duration <= common duration and a positive hold"
        )
    displacement = _vec(outward_displacement, 3, "shared outward displacement")
    spread = _exact(spread)
    middle, mean = (
        tuple(
            sum(state[axis + first] for state in states.values()) / len(states)
            for axis in range(3)
        )
        for first in (0, 3)
    )
    common_basis = (
        Fraction(0),
        Fraction(1),
        -3 / (2 * common),
        1 / common**2,
        -1 / (4 * common**3),
        Fraction(0),
    )
    relative_basis = (
        Fraction(0),
        Fraction(1),
        -3 / (2 * relative),
        1 / relative**2,
        -1 / (4 * relative**3),
        Fraction(0),
    )
    step = (
        Fraction(0),
        Fraction(0),
        Fraction(0),
        10 / common**3,
        -15 / common**4,
        6 / common**5,
    )
    result = {}
    for key, state in states.items():
        early, late, terminal = [], [], []
        for position, velocity, place, center, shift in zip(
            state[:3], state[3:], middle, mean, displacement
        ):
            difference = velocity - center
            outward = shift + spread * (position - place)
            shared = tuple(center * b + outward * s for b, s in zip(common_basis, step))
            first = tuple(
                value + difference * b for value, b in zip(shared, relative_basis)
            )
            early.append((first[0] + position, *first[1:]))
            stopped = (shared[0] + position + difference * relative / 4, *shared[1:])
            late.append(_polynomial_shift(stopped, relative))
            terminal.append(
                position + center * common / 4 + difference * relative / 4 + outward
            )
        pieces = [PolynomialReferencePiece(q, q + relative, early)]
        if relative < common:
            pieces.append(PolynomialReferencePiece(q + relative, q + common, late))
        pieces.append(
            PolynomialReferencePiece(
                q + common, q + common + hold, tuple((v,) for v in terminal)
            )
        )
        result[key] = tuple(pieces)
    return result


def eased_braking(
    *,
    initial_states: Mapping[str, Sequence],
    initial_accelerations: Mapping[str, Sequence],
    start,
    transition_duration,
    common_duration,
    relative_duration,
    holding_duration,
    outward_displacement=(0, 0, 0),
    spread=0,
) -> dict[str, tuple[PolynomialReferencePiece, ...]]:
    """Join given accelerations to coordinated braking with constant jerk.

    Inputs: the states and accelerations (m, m/rad, m/rad^2) of the complete fleet at
    ``start``; ``transition_duration`` is the length of the constant-jerk piece (rad)
    and the other arguments are those of coordinated_braking.
    Outputs: the pieces of every member in order. The velocity at the end of the transition is
    solved exactly, because the braking acceleration there depends on it. Raises
    ValueError for another fleet or a duration that is not positive.
    """
    if (
        not isinstance(initial_states, Mapping)
        or not initial_states
        or set(initial_accelerations) != set(initial_states)
    ):
        raise ValueError(
            "Eased braking needs states and accelerations of the same named fleet"
        )
    states = {
        key: _vec(value, 6, "initial fleet state")
        for key, value in initial_states.items()
    }
    accelerations = {
        key: _vec(initial_accelerations[key], 3, "initial fleet acceleration")
        for key in states
    }
    q, width, common, relative = map(
        _exact, (start, transition_duration, common_duration, relative_duration)
    )
    if width <= 0 or not 0 < relative <= common:
        raise ValueError(
            "Eased braking requires a positive transition and 0 < relative <= common"
        )

    def end_velocity(velocity, acceleration, braking):
        """Return the velocity at which a braking law continues the transition."""
        return (velocity + acceleration * width / 2) / (1 + 3 * width / (2 * braking))

    count = len(states)
    mean_velocity, mean_acceleration = (
        tuple(sum(row[axis] for row in rows) / count for axis in range(3))
        for rows in ([state[3:] for state in states.values()], accelerations.values())
    )
    transitions, endings = {}, {}
    for key, state in states.items():
        rows, positions, velocities = [], [], []
        for p, v, a, vc, ac in zip(
            state[:3], state[3:], accelerations[key], mean_velocity, mean_acceleration
        ):
            shared = end_velocity(vc, ac, common)
            own = end_velocity(v - vc, a - ac, relative)
            jerk = (-3 * shared / common - 3 * own / relative - a) / width
            rows.append((p, v, a / 2, jerk / 6))
            positions.append(p + v * width + a * width**2 / 2 + jerk * width**3 / 6)
            velocities.append(shared + own)
        transitions[key] = PolynomialReferencePiece(q, q + width, rows)
        endings[key] = (*positions, *velocities)
    braking = coordinated_braking(
        initial_states=endings,
        start=q + width,
        common_duration=common,
        relative_duration=relative,
        holding_duration=holding_duration,
        outward_displacement=outward_displacement,
        spread=spread,
    )
    return {key: (transitions[key], *pieces) for key, pieces in braking.items()}
