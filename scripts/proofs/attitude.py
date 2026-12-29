"""attitude.py: Enclose the target attitude around a polynomial nominal motion.

The nominal quaternion and body rate are Taylor polynomials of the declared motion. The
proof bounds the difference between the physical and the nominal body rate, and the angle
of the rotation between the two attitudes. This angle grows at most as fast as the body
rates differ. Its bound therefore does not widen with the turning itself, as a box around
the quaternion components does.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property

from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _Arithmetic,
    _ProofUnresolved,
)
from orbexa.common.serialization import CanonicalRecord, file_digest
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import cross, matvec, radial, transpose
from orbexa.proofs.nonlinear import FRAME, TargetEphemerisCertificate, _target_box
from orbexa.proofs.reachability import (
    EnclosureStatus,
    ReachabilityConfig,
    SegmentIndex,
)

_SOURCE_SHA256 = file_digest(__file__)
MODEL = "nominal-attitude-error-angle-v1"
# Terms of the nominal polynomials. A piece of 0.001 rad needs no more at the rates of
# a tumbling spacecraft: the rest is below the rounding of the coefficients.
_TERMS = 9


def _matrix(quaternion):
    """Return |p|^2 times the rotation matrix of a scalar-last quaternion p.

    The components may be numbers, balls or polynomials.
    """
    x, y, z, w = quaternion
    xx, yy, zz, ww = x * x, y * y, z * z, w * w
    xy, xz, yz, xw, yw, zw = x * y, x * z, y * z, x * w, y * w, z * w
    return (
        (ww + xx - yy - zz, 2 * (xy - zw), 2 * (xz + yw)),
        (2 * (xy + zw), ww - xx + yy - zz, 2 * (yz - xw)),
        (2 * (xz - yw), 2 * (yz + xw), ww - xx - yy + zz),
    )


def _inertia(value):
    """Validate an exact inertia declaration and return it with its exact inverse.

    Inputs: ``value`` is a 3x3 nested sequence convertible by ``exact`` (kg m^2).
    Outputs: ``(matrix, inverse)`` as 3x3 tuples of Fractions.
    Raises ValueError unless the matrix is 3x3, symmetric and exactly positive
    definite (a > 0, a*d - b^2 > 0 and determinant > 0).
    """
    matrix = tuple(tuple(map(exact, row)) for row in value)
    if len(matrix) != 3 or any(len(row) != 3 for row in matrix):
        raise ValueError("Inertia must be a three by three exact declaration")
    if any(matrix[i][j] != matrix[j][i] for i in range(3) for j in range(3)):
        raise ValueError("Inertia must be symmetric")
    a, b, c = matrix[0]
    _, d, e = matrix[1]
    _, _, f = matrix[2]
    determinant = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d)
    if a <= 0 or a * d - b * b <= 0 or determinant <= 0:
        raise ValueError("Inertia must be exactly positive definite")
    inverse = (
        (d * f - e * e, c * e - b * f, b * e - c * d),
        (c * e - b * f, a * f - c * c, b * c - a * e),
        (b * e - c * d, b * c - a * e, a * d - b * b),
    )
    return matrix, tuple(tuple(x / determinant for x in row) for row in inverse)


def _outward(ball):
    """Return an exact binary64 number that is at least the upper end of a ball."""
    return Fraction(math.nextafter(float(ball.upper()), math.inf))


def _norm(balls):
    """Return an upper bound, as an exact ball, of the length of a vector of balls."""
    return sum(value.abs_upper() ** 2 for value in balls).sqrt().upper()


def _operator_norm(matrix):
    """Return an upper bound, as an exact ball, of the operator norm of a 3x3 matrix.

    The largest eigenvalue of the Gram matrix is at most its largest absolute row sum.
    """
    columns = tuple(zip(*matrix))
    gram = tuple(
        tuple(sum(a * b for a, b in zip(left, right)) for right in columns)
        for left in columns
    )
    return max(sum(v.abs_upper() for v in row).upper() for row in gram).sqrt().upper()


def _spread(polynomial, half):
    """Return an upper bound of |polynomial(t)| for |t| <= half from its coefficients."""
    bound = 0 * half
    for coefficient in reversed(polynomial.coeffs()):
        bound = coefficient.abs_upper() + half * bound
    return bound.upper()


@dataclass(frozen=True)
class AttitudeSegment:
    """One piece of the nominal attitude and the proved distance from it.

    ``quaternion`` (scalar last, body to reference frame, nearly unit) and ``body_rate``
    (rad/s) hold the coefficients of polynomials in q - ``middle``, lowest power first.
    Over the whole piece, ``angle`` bounds the rotation angle between the physical and
    the nominal attitude (rad) and ``rate_error`` bounds each component of the
    physical minus the nominal body rate (rad/s).
    """

    anomaly: tuple
    quaternion: tuple
    body_rate: tuple
    angle: Fraction
    rate_error: tuple

    @property
    def middle(self):
        """Return the anomaly (rad) about which the polynomials are expanded."""
        return (self.anomaly[0] + self.anomaly[1]) / 2

    def _about(self, coefficients, start, end, arithmetic):
        """Return polynomials about the middle of [start, end], and its half width."""
        poly = arithmetic.arb_poly
        shift = poly([arithmetic.scalar((start + end) / 2 - self.middle), 1])
        return (
            tuple(
                poly(list(map(arithmetic.scalar, row)))(shift) for row in coefficients
            ),
            arithmetic.scalar((end - start) / 2),
        )

    def nominal_rotation(self, start, end, arithmetic):
        """Return balls that enclose the nominal body-to-reference rotation.

        Inputs: ``start`` and ``end`` are anomalies (rad) inside the piece.
        """
        quaternion, half = self._about(self.quaternion, start, end, arithmetic)
        offset = arithmetic.arb(0, half)
        norm = sum(value * value for value in quaternion)(offset)
        return tuple(
            tuple(value(offset) / norm for value in row) for row in _matrix(quaternion)
        )

    def nominal_rate(self, start, end, arithmetic):
        """Return balls that enclose the nominal body rate (rad/s) over [start, end]."""
        rate, half = self._about(self.body_rate, start, end, arithmetic)
        return tuple(value(arithmetic.arb(0, half)) for value in rate)

    def as_dict(self):
        """Return the piece as a dictionary with exact numbers as strings."""
        return {
            "anomaly": tuple(map(str, self.anomaly)),
            "quaternion": tuple(tuple(map(str, row)) for row in self.quaternion),
            "body_rate": tuple(tuple(map(str, row)) for row in self.body_rate),
            "angle": str(self.angle),
            "rate_error": tuple(map(str, self.rate_error)),
        }


@dataclass(frozen=True)
class TargetPose:
    """Attitude and body rate of the target at one time, each with a bound.

    The physical body-to-reference rotation differs from the 3x3 matrix ``rotation`` by at
    most ``error`` in the operator norm. The box ``body_rate`` contains the body rate
    (rad/s).
    """

    rotation: tuple
    error: Fraction
    body_rate: IntervalBox


@dataclass(frozen=True)
class AttitudeFlowCertificate(CanonicalRecord):
    """Outcome of an attitude enclosure over one exact-width target flow.

    ``observed_rotation`` (3x3, body to reference frame) and ``observed_error`` (operator
    norm) are the attitude support at the start, and ``initial_body_rate`` is the
    body-rate box there (rad/s). When proven, ``segments`` cover the flow without gaps, or
    its first part if a partial proof was asked for, and ``angular_acceleration`` bounds
    the length of dw/dt over them (rad/s^2).
    ``context`` records the model, fingerprints, inertia and assumptions of the claim.
    It must not change after construction, because the fingerprint is computed once.
    """

    status: EnclosureStatus
    reason: str
    observed_rotation: tuple
    observed_error: Fraction
    initial_body_rate: IntervalBox
    segments: tuple
    angular_acceleration: Fraction | None
    context: dict

    @property
    def proven(self):
        """Return True when ``status`` is ``EnclosureStatus.PROVEN``."""
        return self.status == EnclosureStatus.PROVEN

    @cached_property
    def segments_meeting(self):
        """Return the callable (lower, upper) that selects segments by anomaly."""
        return SegmentIndex(self.segments)

    def segment_at(self, query):
        """Return the segment that contains an anomaly (rad), the earlier one of two.

        Raises ValueError outside the proved flow.
        """
        found = self.segments_meeting(query, query) if self.proven else ()
        if not found:
            raise ValueError("The proved attitude does not cover the requested anomaly")
        return found[0]

    def body_rate_at(self, query):
        """Return the box that contains the body rate (rad/s) at an anomaly (rad).

        Raises ValueError outside the proved flow.
        """
        import flint

        segment = self.segment_at(query)
        with _ARB_LOCK, flint.ctx.workprec(128):
            ar = _Arithmetic(flint)
            nominal = ar.box(segment.nominal_rate(query, query, ar))
        return IntervalBox(
            tuple(lo - e for lo, e in zip(nominal.lower, segment.rate_error)),
            tuple(hi + e for hi, e in zip(nominal.upper, segment.rate_error)),
        )

    def pose_at(self, query):
        """Return the TargetPose at an anomaly (rad).

        Raises ValueError outside the proved flow.
        """
        import flint

        segment = self.segment_at(query)
        with _ARB_LOCK, flint.ctx.workprec(128):
            ar = _Arithmetic(flint)
            nominal = segment.nominal_rotation(query, query, ar)
            rotation = tuple(
                tuple(Fraction(float(value.mid())) for value in row) for row in nominal
            )
            rounding = _norm(
                tuple(
                    value - ar.scalar(center)
                    for row, centers in zip(nominal, rotation)
                    for value, center in zip(row, centers)
                )
            )
            # Two rotations by an angle a apart differ by at most a in the operator norm.
            error = _outward(ar.scalar(segment.angle) + rounding)
        return TargetPose(rotation, error, self.body_rate_at(query))

    def nominal_box(self, start, end, arithmetic):
        """Return the nominal rotation over [start, end] and the largest error angle.

        Outputs: an IntervalBox with the nine entries of the nominal body-to-reference
        rotation, and the largest angle (rad) between it and the physical one. Raises
        ValueError when the proved flow does not cover the window (rad).
        """
        segments = self.segments_meeting(start, end) if self.proven else ()
        if (
            not segments
            or start < segments[0].anomaly[0]
            or end > segments[-1].anomaly[1]
        ):
            raise ValueError("The proved attitude does not cover the requested window")
        result = None
        for segment in segments:
            rotation = segment.nominal_rotation(
                max(start, segment.anomaly[0]), min(end, segment.anomaly[1]), arithmetic
            )
            box = arithmetic.box([value for row in rotation for value in row])
            box = IntervalBox(
                tuple(max(Fraction(-1), value) for value in box.lower),
                tuple(min(Fraction(1), value) for value in box.upper),
            )
            result = box if result is None else result.hull(box)
        return result, max(segment.angle for segment in segments)

    def as_dict(self):
        """Return the certificate as a dictionary with exact numbers as strings."""
        return {
            "status": self.status.value,
            "reason": self.reason,
            "observed_rotation": tuple(
                tuple(map(str, row)) for row in self.observed_rotation
            ),
            "observed_error": str(self.observed_error),
            "initial_body_rate": self.initial_body_rate.as_dict(),
            "segments": tuple(segment.as_dict() for segment in self.segments),
            "angular_acceleration": None
            if self.angular_acceleration is None
            else str(self.angular_acceleration),
            "context": self.context,
        }


class _EulerTerms:
    """Torque-free Euler's equation as dw/dt = A(w) w / 2, with A linear in w (rad/s).

    The derivatives at w and w + d differ by exactly A(w + d / 2) d. ``growth`` bounds
    |A(u) v| / (|u| |v|).
    """

    def __init__(self, inertia, inverse, arithmetic):
        """Collect the coefficients of A from the exact inertia and its inverse."""
        # gyroscopic[a][b][c] is the factor of w[b] w[c] in component a of w x J w.
        gyroscopic = [[[Fraction(0)] * 3 for _ in range(3)] for _ in range(3)]
        for a in range(3):
            b, c = (a + 1) % 3, (a + 2) % 3
            gyroscopic[a][b] = list(inertia[c])
            gyroscopic[a][c] = [-value for value in inertia[b]]
        rows = [
            [
                [
                    -sum(
                        inverse[i][a] * (gyroscopic[a][j][k] + gyroscopic[a][k][j])
                        for a in range(3)
                    )
                    for k in range(3)
                ]
                for j in range(3)
            ]
            for i in range(3)
        ]
        self._terms = tuple(
            tuple(
                tuple((k, arithmetic.scalar(v)) for k, v in enumerate(row) if v)
                for row in matrix
            )
            for matrix in rows
        )
        self.growth = _norm(
            tuple(
                _operator_norm(tuple(tuple(map(arithmetic.scalar, row)) for row in m))
                for m in rows
            )
        )

    def matrix(self, rate):
        """Return the 3x3 matrix A of a body rate given as balls or polynomials."""
        zero = 0 * rate[0]
        return tuple(
            tuple(sum((c * rate[k] for k, c in terms), zero) for terms in row)
            for row in self._terms
        )

    def __call__(self, rate):
        """Return the torque-free angular acceleration (rad/s^2) of a body rate."""
        return tuple(0.5 * value for value in matvec(self.matrix(rate), rate))


class _GravityGradient:
    """Body-frame angular acceleration by the central spherical gravity gradient."""

    def __init__(self, target_flow, inertia, inverse, model, clock, arithmetic):
        """Store the target flow, model and clock and the inertia terms as balls."""
        self.target_flow, self.model, self.clock = target_flow, model, clock
        self.arithmetic = arithmetic
        self._inertia, self._inverse = (
            tuple(tuple(map(arithmetic.scalar, row)) for row in rows)
            for rows in (inertia, inverse)
        )

    def field(self, start, end):
        """Return the radial direction in the reference frame, and 3 mu / r^3 (1/s^2).

        Both enclose the target over the anomalies [start, end] (rad). Raises ValueError
        when the target leaves the model domain or its flow does not cover them.
        """
        ar, interval = self.arithmetic, (start, end)
        position = ar.vector(
            _target_box(self.target_flow, interval, shared_start=True)
        )[:3]
        radius = radial(position, self.model, ar)
        frame = self.clock.rotation(ar.interval(interval), ar)
        return (
            tuple(value / radius for value in matvec(transpose(frame), position)),
            3 * ar.interval(self.model.mu_m3_s2) / radius**3,
        )

    def __call__(self, field, rotation, angle):
        """Return the acceleration (rad/s^2) near a nominal rotation.

        Inputs: ``field`` from ``field``, the nominal body-to-reference rotation, and the
        largest angle (rad) between it and the physical one, as an exact ball.
        """
        direction, strength = field
        body = tuple(
            value + self.arithmetic.arb(0, angle)
            for value in matvec(transpose(rotation), direction)
        )
        torque = cross(body, matvec(self._inertia, body))
        return tuple(strength * value for value in matvec(self._inverse, torque))


class _RateError:
    """Bounds on the physical minus the nominal motion, advanced piece by piece.

    The body-rate error is d = P (d0 + e). P is a polynomial approximation of the
    transition matrix of the linearised equation, and d0 lies in the box given at the
    start. ``rest`` bounds |e| (rad/s). It grows by what the linear equation leaves out
    and not by the size of P. The turn caused by P d0 is convex in d0, so its largest
    value occurs at a corner, and each corner keeps its own sum in ``turns``. ``shared``
    holds the initial angle and every other turn (rad).
    """

    def __init__(self, radii, angle, euler, arithmetic, config):
        """Start from the half widths of the body-rate box (rad/s) and the angle (rad)."""
        ar = self.arithmetic = arithmetic
        self.euler, self.config = euler, config
        self.radii = tuple(map(ar.scalar, radii))
        first, second, third = self.radii
        # Opposite corners turn by the same angle.
        self.corners = tuple(
            (first, i * second, j * third) for i in (1, -1) for j in (1, -1)
        )
        self.reach = _norm(self.radii)
        self.transition = tuple(
            tuple(ar.scalar(int(i == j)) for j in range(3)) for i in range(3)
        )
        self.turns = [ar.arb(0)] * len(self.corners)
        self.rest, self.shared = ar.arb(0), angle

    @property
    def angle(self):
        """Return the bound on the angle between the two attitudes (rad)."""
        return (max(self.turns) + self.shared).upper()

    def advance(self, rate, seconds, half, jumps, defects, disturbance):
        """Move the bounds to the end of a piece.

        Inputs: ``rate`` and ``seconds`` are the polynomials of the nominal body rate and
        of dt/dq about the middle of the piece, and ``half`` its half width (rad).
        ``jumps`` holds the distances between the nominal attitudes (rad) and body rates
        (rad/s) of this and the previous piece where they meet, ``defects`` the
        residuals of the nominal attitude (rad per rad) and body rate (rad/s per rad),
        and ``disturbance`` the function that bounds the acceleration left out of the
        nominal motion (rad/s^2) for a given angle.
        Outputs: the bounds of the three rate-error components (rad/s) and of the
        acceleration caused by the error (rad/s^2), both over the whole piece.
        Raises _ProofUnresolved when the bounds do not close.
        """
        ar, width = self.arithmetic, 2 * half
        offset, limit = ar.arb(0, half), _spread(seconds, half)
        linear = tuple(
            tuple(seconds * value for value in row) for row in self.euler.matrix(rate)
        )
        transition, mismatch = self._propagate(linear, half)
        inverse = self._inverse(transition, half)
        spans = tuple(
            tuple(value(offset).abs_upper() for value in row) for row in transition
        )
        change = _operator_norm(
            tuple(
                tuple(before - after(-half) for before, after in zip(*rows))
                for rows in zip(self.transition, transition)
            )
        )
        begun = self.rest + inverse * (change * (self.reach + self.rest) + jumps[1])
        linear_error = tuple(
            sum(value * radius for value, radius in zip(row, self.radii)).upper()
            for row in spans
        )
        size = _norm(linear_error)
        gain = _operator_norm(
            tuple(tuple(value(offset) for value in row) for row in transition)
        )
        turns = []
        for corner, turned in zip(self.corners, self.turns):
            square = sum(
                value * value for value in matvec(transition, corner)
            ).integral()
            mean = (width * (square(half) - square(-half))).abs_upper().sqrt()
            turns.append((turned + limit * mean).upper())
        # The remaining terms depend on the bounds that they produce. The bounds hold on
        # the whole piece once a candidate maps strictly inside itself, because the
        # physical motion is continuous and starts inside.
        inflation = 1 + ar.scalar(self.config.inflation_fraction)
        padding = ar.scalar(self.config.absolute_padding)
        begun, base = begun.upper(), (self.shared + jumps[0]).upper()
        rest, angle = begun, (max(turns) + base).upper()
        for _ in range(self.config.max_picard_iterations):
            rest, angle = (
                (rest * inflation + padding).upper(),
                (angle * inflation + padding).upper(),
            )
            excess = (
                self.euler.growth * (size + gain * rest) ** 2 / 2 + disturbance(angle)
            ).upper()
            reached = (
                begun
                + width
                * inverse
                * (mismatch * (self.reach + rest) + limit * excess + defects[1])
            ).upper()
            shared = (base + width * (limit * gain * rest + defects[0])).upper()
            if reached < rest and (max(turns) + shared).upper() < angle:
                break
            rest, angle = reached, (max(turns) + shared).upper()
        else:
            raise _ProofUnresolved("Attitude error bounds do not close on a piece")
        self.transition = tuple(
            tuple(value(half) for value in row) for row in transition
        )
        self.turns, self.rest, self.shared = turns, reached, shared
        matrix = self.euler.matrix(tuple(value(offset) for value in rate))
        return (
            tuple(
                (value + _norm(row) * rest).upper()
                for value, row in zip(linear_error, spans)
            ),
            (_operator_norm(matrix) * (size + gain * rest) + excess).upper(),
        )

    def _propagate(self, linear, half):
        """Return P over a piece, with exact coefficients, and a bound of its residual.

        ``linear`` is the polynomial matrix L of the equation dP/dq = L P.
        """
        ar = self.arithmetic
        short = tuple(tuple(value.truncate(_TERMS) for value in row) for row in linear)
        value = tuple(tuple(ar.arb_poly([v]) for v in row) for row in self.transition)
        for power in range(1, _TERMS):
            integrals = tuple(
                tuple(entry.truncate(power).integral() for entry in row)
                for row in self._product(short, value)
            )
            value = tuple(
                tuple(entry + (start - entry(-half)) for entry, start in zip(*rows))
                for rows in zip(integrals, self.transition)
            )
        value = tuple(
            tuple(
                ar.arb_poly([float(v.mid()) for v in entry.coeffs()]) for entry in row
            )
            for row in value
        )
        residual = tuple(
            tuple(_spread(a - b.derivative(), half) for a, b in zip(*rows))
            for rows in zip(self._product(linear, value), value)
        )
        return value, _operator_norm(residual)

    def _inverse(self, transition, half):
        """Return a bound of the norm of the inverse of P over a piece."""
        import numpy as np

        ar = self.arithmetic
        middle = np.array([[float(v[0].mid()) for v in row] for row in transition])
        approximate = tuple(
            tuple(ar.scalar(float(v)) for v in row) for row in np.linalg.inv(middle)
        )
        rest = _operator_norm(
            tuple(
                tuple(_spread(v - int(i == j), half) for j, v in enumerate(row))
                for i, row in enumerate(self._product(approximate, transition))
            )
        )
        if not rest < 1:
            raise _ProofUnresolved("The attitude transition is not proved invertible")
        return (_operator_norm(approximate) / (1 - rest)).upper()

    @staticmethod
    def _product(left, right):
        """Return the product of two 3x3 matrices of balls or polynomials."""
        return tuple(
            tuple(sum(row[k] * right[k][j] for k in range(3)) for j in range(3))
            for row in left
        )


class AttitudeFlowEncloser:
    """Enclose the target attitude and body rate along a proved target ephemeris."""

    def __init__(self, config=None):
        """Store the numerical settings.

        Inputs: ``config`` is a ``ReachabilityConfig``. Its ``max_step`` is the widest
        piece (rad), and its Picard settings steer the closing of the error bounds.
        """
        self.config = config or ReachabilityConfig()

    def enclose(
        self,
        rotation_reference,
        operator_error,
        body_rate_box,
        target_flow,
        inertia,
        model,
        clock,
        *,
        partial=False,
    ):
        """Return an ``AttitudeFlowCertificate`` from an attitude and rate support.

        Inputs: ``rotation_reference`` is a 3x3 body-to-reference matrix that need not be
        exactly orthogonal. The physical rotation differs from it by at most
        ``operator_error`` in the operator norm. ``body_rate_box`` contains the body rate
        (rad/s), both at the start of ``target_flow``, a proven
        ``TargetEphemerisCertificate`` with exact start and width whose fingerprints
        match ``model`` and ``clock``. ``inertia`` is a 3x3 exact matrix (kg m^2).
        Outputs: PROVEN when every piece closes, UNAVAILABLE without python-flint and
        UNRESOLVED otherwise. With ``partial`` the flow may end before the piece that does
        not close, so its segments may cover only the first part of ``target_flow``. Wrong
        dimensions, a negative error or an invalid inertia raise ValueError.
        """
        observed = tuple(tuple(map(exact, row)) for row in rotation_reference)
        error = exact(operator_error)
        if (
            len(observed) != 3
            or any(len(row) != 3 for row in observed)
            or body_rate_box.dimension != 3
            or error < 0
        ):
            raise ValueError(
                "Attitude enclosure needs a 3x3 rotation, a nonnegative error and three body rates"
            )
        matrix, inverse = _inertia(inertia)
        context = {
            "model": MODEL,
            "frame": FRAME,
            "source_sha256": _SOURCE_SHA256,
            "plant_fingerprint": model.fingerprint,
            "target_model_fingerprint": model.target_fingerprint,
            "clock_fingerprint": clock.fingerprint,
            "target_flow_fingerprint": target_flow.fingerprint,
            "inertia": tuple(tuple(map(str, row)) for row in matrix),
            "quaternion_order": "xyzw",
            "start_q": tuple(map(str, target_flow.start_anomaly)),
            "width_q": tuple(map(str, target_flow.hold_width)),
            "assumptions": [
                "The physical attitude is a proper rotation inside the observed support",
                "Constant inertia and central spherical gravity-gradient torque only",
            ],
        }

        def outcome(status, reason, segments=(), acceleration=None):
            """Return the certificate of this request with ``status`` and ``reason``."""
            return AttitudeFlowCertificate(
                status,
                reason,
                observed,
                error,
                body_rate_box,
                segments,
                acceleration,
                context,
            )

        try:
            import flint
        except ImportError as failure:
            return outcome(EnclosureStatus.UNAVAILABLE, str(failure))
        try:
            if (
                not target_flow.proven
                or not isinstance(target_flow, TargetEphemerisCertificate)
                or target_flow.model_bounds.get("target_model_fingerprint")
                != model.target_fingerprint
                or target_flow.model_bounds.get("clock_fingerprint")
                != clock.fingerprint
                or target_flow.hold_width[0] != target_flow.hold_width[1]
                or target_flow.start_anomaly[0] != target_flow.start_anomaly[1]
            ):
                raise ValueError(
                    "Attitude requires a same-model target flow with exact start and width"
                )
            with _ARB_LOCK, flint.ctx.workprec(self.config.precision_bits):
                segments, acceleration = self._pieces(
                    observed,
                    error,
                    body_rate_box,
                    target_flow,
                    (matrix, inverse),
                    model,
                    clock,
                    _Arithmetic(flint),
                    partial,
                )
        except (ValueError, ArithmeticError, _ProofUnresolved) as failure:
            return outcome(EnclosureStatus.UNRESOLVED, str(failure))
        reason = (
            "The rate and angle errors close on every piece of the nominal attitude"
        )
        if partial:
            reason += f" up to the anomaly {float(segments[-1].anomaly[1])}"
        return outcome(EnclosureStatus.PROVEN, reason, segments, acceleration)

    def _pieces(
        self, observed, error, rate_box, target_flow, inertia, model, clock, ar, partial
    ):
        """Return the proved segments and the bound on the angular acceleration.

        Raises ValueError or _ProofUnresolved when a piece cannot be proved, or with
        ``partial`` when the first one cannot.
        """
        import numpy as np
        from scipy.spatial.transform import Rotation

        q0, total = target_flow.start_anomaly[0], target_flow.hold_width[0]
        quaternion = Rotation.from_matrix(np.asarray(observed, dtype=float)).as_quat()
        center = tuple(
            Fraction(float((lo + hi) / 2))
            for lo, hi in zip(rate_box.lower, rate_box.upper)
        )
        state = tuple(map(ar.scalar, (*quaternion, *center)))
        euler = _EulerTerms(*inertia, ar)
        gravity = _GravityGradient(target_flow, *inertia, model, clock, ar)
        # The nominal rotation is proper, and the observed one is only close to one.
        norm = sum(ar.square(value) for value in state[:4])
        support = ar.scalar(error) + _norm(
            tuple(
                value / norm - ar.scalar(observed[i][j])
                for i, row in enumerate(_matrix(state[:4]))
                for j, value in enumerate(row)
            )
        )
        if not support < 2:
            raise ValueError("The observed attitude allows every rotation")
        # Two rotations by an angle a apart differ by 2 sin(a / 2) in the operator norm.
        bounds = _RateError(
            tuple(
                max(hi - c, c - lo)
                for lo, hi, c in zip(rate_box.lower, rate_box.upper, center)
            ),
            (2 * (support / 2).asin()).upper(),
            euler,
            ar,
            self.config,
        )
        ratio = total / self.config.max_step
        count = max(1, math.ceil(ratio))
        if count > self.config.max_substeps:
            raise _ProofUnresolved("Attitude enclosure exhausted max_substeps")
        push, segments, largest = (ar.arb(0),) * 3, [], ar.arb(0)
        cuts = [q0 + total * index / count for index in range(count + 1)]
        for start, end in itertools.pairwise(cuts):
            half = ar.scalar((end - start) / 2)
            offset = ar.arb(0, half)
            seconds = self._seconds(clock, start, end, ar)
            field = gravity.field(start, end)
            # The nominal gravity gradient is constant on a piece. It is taken at the
            # middle, which a short expansion with the last value reaches well enough.
            guess = self._nominal(state, push, seconds, half, euler, 4, ar)
            middle = _matrix(tuple(value[0] for value in guess[:4]))
            push = tuple(value.mid() for value in gravity(field, middle, ar.arb(0)))
            nominal = tuple(
                ar.arb_poly([float(value.mid()) for value in row.coeffs()])
                for row in self._nominal(state, push, seconds, half, euler, _TERMS, ar)
            )
            attitude, rate = nominal[:4], nominal[4:]
            begin = tuple(value(-half) for value in nominal)
            residual = tuple(
                _spread(value.derivative() - slope, half)
                for value, slope in zip(
                    nominal, self._slope(attitude, rate, push, seconds, euler)
                )
            )
            size = sum(value * value for value in attitude)(offset)
            if not size > 0:
                raise _ProofUnresolved("The nominal quaternion may vanish")
            rotation = tuple(
                tuple(value(offset) / size for value in row)
                for row in _matrix(attitude)
            )

            def outside(angle, field=field, rotation=rotation, push=push):
                """Return the gravity-gradient acceleration not in the nominal motion."""
                return _norm(
                    tuple(a - b for a, b in zip(gravity(field, rotation, angle), push))
                )

            try:
                errors, excess = bounds.advance(
                    rate,
                    seconds,
                    half,
                    (
                        self._turn(state[:4], begin[:4]),
                        _norm(tuple(a - b for a, b in zip(state[4:], begin[4:]))),
                    ),
                    (
                        (2 * _norm(residual[:4]) / size.sqrt()).upper(),
                        _norm(residual[4:]),
                    ),
                    outside,
                )
            except _ProofUnresolved:
                if partial and segments:
                    break
                raise
            nominal_acceleration = tuple(
                a(offset) + b for a, b in zip(euler(rate), push)
            )
            largest = max(largest, (_norm(nominal_acceleration) + excess).upper())
            segments.append(
                AttitudeSegment(
                    (start, end),
                    tuple(
                        tuple(Fraction(float(value)) for value in row.coeffs())
                        for row in attitude
                    ),
                    tuple(
                        tuple(Fraction(float(value)) for value in row.coeffs())
                        for row in rate
                    ),
                    _outward(bounds.angle),
                    tuple(map(_outward, errors)),
                )
            )
            state = tuple(value(half) for value in nominal)
        return tuple(segments), _outward(largest)

    @staticmethod
    def _seconds(clock, start, end, ar):
        """Return dt/dq (s/rad) over [start, end] as a polynomial about its middle.

        The last coefficient encloses that of the Taylor series about every point of the
        interval, so the polynomial with this ball encloses the function.
        """
        point = clock.duration_series(ar.scalar((start + end) / 2), _TERMS, ar)
        interval = clock.duration_series(ar.interval((start, end)), _TERMS, ar)
        return ar.arb_poly([*point[:-1], interval[-1]])

    @staticmethod
    def _slope(attitude, rate, push, seconds, euler):
        """Return the derivatives per rad of the quaternion and the body rate.

        ``push`` is the constant angular acceleration of the piece (rad/s^2). The
        reference frame turns by one rad per rad about its third axis.
        """
        x, y, z, w = attitude
        a, b, c = (seconds * value for value in rate)
        return (
            0.5 * (w * a + y * c - z * b + y),
            0.5 * (w * b + z * a - x * c - x),
            0.5 * (w * c + x * b - y * a - w),
            0.5 * (z - x * a - y * b - z * c),
            *(seconds * (value + g) for value, g in zip(euler(rate), push)),
        )

    def _nominal(self, state, push, seconds, half, euler, terms, ar):
        """Return Taylor polynomials of the motion that starts at ``state``.

        Each Picard step adds one correct power about the middle of the piece.
        """
        nominal = tuple(ar.arb_poly([value]) for value in state)
        for power in range(1, terms):
            integrals = tuple(
                slope.truncate(power).integral()
                for slope in self._slope(nominal[:4], nominal[4:], push, seconds, euler)
            )
            nominal = tuple(
                value + (start - value(-half)) for value, start in zip(integrals, state)
            )
        return nominal

    @staticmethod
    def _turn(first, second):
        """Return an upper bound of the angle (rad) between two nearby quaternions."""
        sizes = tuple(
            sum(value * value for value in quaternion).sqrt()
            for quaternion in (first, second)
        )
        distance = _norm(
            tuple(a / sizes[0] - b / sizes[1] for a, b in zip(first, second))
        )
        return (4 * (distance / 2).asin()).upper()
