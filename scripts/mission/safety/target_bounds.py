"""target_bounds.py: Validated moving-goal errors about an observation-driven numerical preview.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from fractions import Fraction

from orbexa.common.intervals import (
    _ARB_LOCK,
    _Arithmetic,
    _sqrt_upper,
)
from orbexa.common.serialization import file_digest
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import cross, matvec, z
from orbexa.proofs.attitude import AttitudeFlowCertificate

_SOURCE_SHA256 = file_digest(__file__)


def exact_norm_upper(values):
    """Outward Euclidean norm of a vector of exact declarations."""
    return _sqrt_upper(sum(exact(value) ** 2 for value in values))


def _norm_box(box):
    """Return an outward Euclidean norm of the largest absolute component of a box."""
    return exact_norm_upper(
        max(abs(lo), abs(hi)) for lo, hi in zip(box.lower, box.upper)
    )


class _GoalErrors:
    """Bound the physical docking goals minus those of the preview at one anomaly.

    The physical rotation R and body rate w differ from the preview values N and n by at
    most ``gamma`` (operator norm) and ``rate_error`` (rad/s). The goal velocity uses
    R w x p = N n x p + (R - N)(n x p) + R (w - n) x p, so that no matrix which is not a
    rotation multiplies the rate error.
    """

    def __init__(self, preview, clock, q, arithmetic):
        """Store the preview at the exact anomaly ``q`` (rad) and its clock rate.

        Raises ValueError when the clock rate dq/dt is not proved positive.
        """
        ar = self.arithmetic = arithmetic
        self.preview, self.q = preview, q
        self.rotation = tuple(
            tuple(map(exact, row)) for row in preview.rotation_matrix_at(float(q))
        )
        self.body_rate = tuple(map(exact, preview.body_angular_velocity_at(float(q))))
        self._clock_rate = clock.evaluate(ar.scalar(q), ar)[1]
        self.clock_rate_lower = ar.box((self._clock_rate,)).lower[0]
        if self.clock_rate_lower <= 0:
            raise ValueError("The clock rate at a docking goal is not proved positive")

    def __call__(self, point, gamma, rate_error):
        """Return four upper bounds for the docking point ``point`` (m, body frame).

        Outputs: the position error (m), the velocity error (m/rad) and the parts of
        both that the binary64 evaluation of the preview's docking state causes.
        """
        ar = self.arithmetic
        rotation = tuple(tuple(map(ar.scalar, row)) for row in self.rotation)
        arm = tuple(map(ar.scalar, point))
        position = matvec(rotation, arm)
        tangent = matvec(rotation, cross(tuple(map(ar.scalar, self.body_rate)), arm))
        velocity = tuple(a / self._clock_rate - b for a, b in zip(tangent, z(position)))
        defect = ar.box(
            tuple(
                value - ar.scalar(center)
                for value, center in zip(
                    position + velocity,
                    self.preview.docking_state(point, float(self.q)),
                )
            )
        )
        position_defect = _norm_box(defect.slice(0, 3))
        velocity_defect = _norm_box(defect.slice(3, 6))
        length = exact_norm_upper(point)
        turning = gamma * exact_norm_upper(self.body_rate) + rate_error
        return (
            gamma * length + position_defect,
            (gamma + turning / self.clock_rate_lower) * length + velocity_defect,
            position_defect,
            velocity_defect,
        )


def observed_point_goal_bounds(
    estimate, preview, clock, chasers, *, precision_bits=128
):
    """Bind a same-event pose/rate support to the defined preview goal.

    The physical rotation is proper. Its operator error is bounded about the
    raw navigation matrix; the preview may project that matrix to SO(3).
    Center projection and floating point evaluation defects are retained.
    This pointwise result does not replace a swept attitude certificate.
    """
    import flint

    if (
        estimate.status != "VALID"
        or estimate.clock_fingerprint != clock.fingerprint
        or preview.current_q != exact(estimate.exact_event_q)
    ):
        raise ValueError("Terminal goal bound requires a same-event observed preview")
    q = exact(estimate.exact_event_q)
    observed = tuple(
        tuple(map(exact, row)) for row in estimate.target_orientation_matrix
    )
    with _ARB_LOCK, flint.ctx.workprec(precision_bits):
        errors = _GoalErrors(preview, clock, q, _Arithmetic(flint))
        gamma = exact(estimate.target_orientation_operator_error) + exact_norm_upper(
            observed[i][j] - errors.rotation[i][j] for i in range(3) for j in range(3)
        )
        rate_error = exact_norm_upper(
            max(abs(lo - center), abs(hi - center))
            for lo, hi, center in zip(
                estimate.target_angular_velocity_box.lower,
                estimate.target_angular_velocity_box.upper,
                errors.body_rate,
            )
        )
        goals = {
            chaser.chaser_id: dict(
                zip(
                    (
                        "position_error_norm_upper",
                        "velocity_error_norm_upper",
                        "numerical_position_defect",
                        "numerical_velocity_defect",
                    ),
                    errors(chaser.docking_point_body, gamma, rate_error),
                )
            )
            for chaser in chasers
        }
    return {
        "exact_q": str(q),
        "rotation_operator_error_upper": gamma,
        "rate_error_norm_upper": rate_error,
        "numerical_preview_rotation": errors.rotation,
        "numerical_preview_body_rate": errors.body_rate,
        "clock_rate_lower": errors.clock_rate_lower,
        "goals": goals,
        "clock_fingerprint": clock.fingerprint,
        "method": "observed-proper-rotation-point-goal-bound-v1",
    }


def preview_error_bounds(
    attitude, preview, clock, chasers, query_anomalies, *, precision_bits=128
):
    """Bound the physical docking goals minus those of the preview at given anomalies.

    The physical attitude stays within the proved angle a of the nominal attitude of
    ``attitude``, which is 2 sin(a / 2) in the operator norm. The distance between the
    nominal attitude and the numerical preview is added, so the accuracy of the preview
    is never assumed.
    Inputs: ``query_anomalies`` (rad) lie inside the proved flow. ``chasers`` supply
    ``chaser_id`` and ``docking_point_body`` (m).
    Outputs: a dictionary with the largest rotation (operator norm), position (m) and
    velocity (m/rad) error, one record per anomaly and the identities of the sources.
    Raises ValueError for an unproved flow, a flow with another clock, no anomaly or an
    anomaly outside the flow.
    """
    import flint

    if (
        not isinstance(attitude, AttitudeFlowCertificate)
        or not attitude.proven
        or attitude.context["clock_fingerprint"] != clock.fingerprint
    ):
        raise ValueError("A proved same-clock physical attitude forecast is required")
    queries = tuple(map(exact, query_anomalies))
    if not queries:
        raise ValueError("Moving-goal prediction requires at least one checked event")
    records = []
    largest = [Fraction(0)] * 3
    with _ARB_LOCK, flint.ctx.workprec(precision_bits):
        ar = _Arithmetic(flint)
        for q in queries:
            errors = _GoalErrors(preview, clock, q, ar)
            segment = attitude.segment_at(q)
            difference = ar.box(
                tuple(
                    value - ar.scalar(center)
                    for row, centers in zip(
                        segment.nominal_rotation(q, q, ar), errors.rotation
                    )
                    for value, center in zip(row, centers)
                )
            )
            # Two rotations are at most 2 apart. The sine rises only up to an angle of pi,
            # and the proved angle can be larger.
            turned = Fraction(2)
            if segment.angle < 3:
                turned = ar.box((2 * ar.sin(ar.scalar(segment.angle) / 2),)).upper[0]
            gamma = turned + _norm_box(difference)
            rate = ar.box(
                tuple(
                    value + ar.arb(0, ar.scalar(error))
                    for value, error in zip(
                        segment.nominal_rate(q, q, ar), segment.rate_error
                    )
                )
            )
            rate_error = exact_norm_upper(
                max(abs(lo - center), abs(hi - center))
                for lo, hi, center in zip(rate.lower, rate.upper, errors.body_rate)
            )
            goals = {}
            largest[0] = max(largest[0], gamma)
            for chaser in chasers:
                values = errors(chaser.docking_point_body, gamma, rate_error)
                largest[1:] = map(max, largest[1:], values)
                goals[chaser.chaser_id] = dict(
                    zip(
                        (
                            "position_norm_upper",
                            "velocity_norm_upper",
                            "numerical_position_defect",
                            "numerical_velocity_defect",
                        ),
                        map(str, values),
                    )
                )
            records.append(
                {
                    "exact_q": str(q),
                    "rotation_operator_error_upper": str(gamma),
                    "body_rate": rate.as_dict(),
                    "rate_error_norm_upper": str(rate_error),
                    "clock_rate_lower": str(errors.clock_rate_lower),
                    "numerical_preview_rotation": tuple(
                        tuple(map(str, row)) for row in errors.rotation
                    ),
                    "numerical_preview_body_rate": tuple(map(str, errors.body_rate)),
                    "goals": goals,
                }
            )
    return {
        "rotation_operator_error_upper": largest[0],
        "position_error_norm_upper": largest[1],
        "velocity_error_norm_upper": largest[2],
        "records": records,
        "attitude_flow_fingerprint": attitude.fingerprint,
        "clock_fingerprint": clock.fingerprint,
        "target_flow_fingerprint": attitude.context["target_flow_fingerprint"],
        "backend_source_sha256": _SOURCE_SHA256,
        "method": "nominal-attitude-error-angle-preview-bounds-v1",
    }
