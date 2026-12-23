"""reachability.py: Validated continuous held-input flow certificates.

This module encloses the *continuous ODE*, not an RK4 map.  Its optional
``python-flint`` dependency supplies Arb ball arithmetic; no binary64
transcendental evaluation participates in a proof.  See
``docs/continuous-safety.md`` for the theorem, units and conditional scope.

Only ``PROVEN`` flows permit execution. An unresolved enclosure or a missing
dependency never does.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field
from enum import Enum
from fractions import Fraction
from functools import cached_property
from numbers import Integral
from typing import Any

from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _ArbArithmetic,
    _exact,
    _pair,
    _ProofUnresolved,
)
from orbexa.common.serialization import CanonicalRecord, file_digest

FRAME = "physical-lvlh-v1"
METHOD = "arb-picard-continuous-v1"
SOURCE_SHA256 = file_digest(__file__)


@dataclass(frozen=True)
class OrbitalModelBounds:
    """Full parameter domain for the maintained analytical orbital model.

    The semi-major axis is fixed and authoritative: h(e)^2=mu*a*(1-e^2).
    Drag constants are dimensionless; phase and anomaly use radians.
    """

    eccentricity: tuple[Any, Any] = (0, 0)
    alpha: tuple[Any, Any] = (0, 0)
    beta: tuple[Any, Any] = (0, 0)
    semi_major_axis: Any = 7_000_000
    mu: Any = "398600441800000"
    theta0: tuple[Any, Any] = (0, 0)

    def __post_init__(self):
        """Normalise bounds to exact rationals and validate the parameter domain.

        Inputs: eccentricity, alpha, beta and theta0 are (lower, upper) pairs; the
        semi-major axis (m) and mu (m^3/s^2) must be positive.
        Outputs: replaces the fields with exact values on the frozen instance.
        Raises ValueError if a scalar is not positive, eccentricity is not within
        [0, 1) or a drag lower bound is negative.
        """
        for name in ("eccentricity", "alpha", "beta", "theta0"):
            object.__setattr__(self, name, _pair(getattr(self, name), name))
        for name in ("semi_major_axis", "mu"):
            value = _exact(getattr(self, name))
            if value <= 0:
                raise ValueError(f"{name} must be positive")
            object.__setattr__(self, name, value)
        if not 0 <= self.eccentricity[0] <= self.eccentricity[1] < 1:
            raise ValueError("Elliptical eccentricity bounds must lie in [0,1)")
        if self.alpha[0] < 0 or self.beta[0] < 0:
            raise ValueError("Drag constants must be nonnegative")

    def as_dict(self) -> dict:
        """Return every field as strings (tuples as tuples of strings)."""
        return {
            name: (tuple(map(str, value)) if isinstance(value, tuple) else str(value))
            for name, value in vars(self).items()
        }


@dataclass(frozen=True)
class HeldInputRequest:
    """A single six-state hold with declared clock and measurement boxes.

    Initial state is [p,dp/dq] (m, m/rad). Input and additional disturbance
    are anomaly accelerations (m/rad^2). ``start_anomaly`` encloses the true
    start clock; ``hold_width`` encloses the actual nonnegative duration in
    anomaly, including delay/jitter. A variable stop time is enclosed too.
    """

    initial_state: IntervalBox
    held_input: IntervalBox
    start_anomaly: tuple[Any, Any]
    hold_width: tuple[Any, Any]
    acceleration_disturbance: IntervalBox = field(
        default_factory=lambda: IntervalBox.point((0, 0, 0))
    )

    def __post_init__(self):
        """Validate dimensions and normalise the clock boxes to exact pairs.

        Raises ValueError unless the state, input and disturbance boxes have
        dimensions 6, 3 and 3, or if the hold width has a negative lower bound.
        """
        if (
            self.initial_state.dimension != 6
            or self.held_input.dimension != 3
            or self.acceleration_disturbance.dimension != 3
        ):
            raise ValueError("Orbital state/input/disturbance dimensions are 6/3/3")
        object.__setattr__(
            self, "start_anomaly", _pair(self.start_anomaly, "start_anomaly")
        )
        hold = _pair(self.hold_width, "hold_width")
        if hold[0] < 0:
            raise ValueError("Hold widths must be nonnegative")
        object.__setattr__(self, "hold_width", hold)

    def as_dict(self) -> dict:
        """Return the request boxes and clock bounds as strings and nested dicts."""
        return {
            "initial_state": self.initial_state.as_dict(),
            "held_input": self.held_input.as_dict(),
            "acceleration_disturbance": self.acceleration_disturbance.as_dict(),
            "start_anomaly": tuple(map(str, self.start_anomaly)),
            "hold_width": tuple(map(str, self.hold_width)),
        }


@dataclass(frozen=True)
class ReachabilityConfig:
    """Integration budget and Picard inflation settings for the flow encloser.

    Steps are in anomaly (rad). ``precision_bits`` is the Arb working precision;
    ``max_substeps`` and ``max_picard_iterations`` bound the work per hold and
    per substep attempt. ``inflation_fraction`` and ``absolute_padding`` widen
    each Picard candidate box.
    """

    precision_bits: int = 128
    max_step: Any = "0.002"
    min_step: Any = "1e-12"
    max_substeps: int = 4096
    max_picard_iterations: int = 16
    inflation_fraction: Any = "1/8"
    absolute_padding: Any = "1e-24"

    def __post_init__(self):
        """Validate the configuration and convert step and padding values to exact.

        Raises ValueError if an integer setting is not a positive integer, if
        precision_bits is below 64, if a rational setting is not positive or if
        min_step exceeds max_step.
        """
        for name in ("precision_bits", "max_substeps", "max_picard_iterations"):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, Integral) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if self.precision_bits < 64:
            raise ValueError("Use at least 64 working precision bits")
        for name in ("max_step", "min_step", "inflation_fraction", "absolute_padding"):
            value = _exact(getattr(self, name))
            if value <= 0:
                raise ValueError(f"{name} must be positive")
            object.__setattr__(self, name, value)
        if self.min_step > self.max_step:
            raise ValueError("min_step must not exceed max_step")


class EnclosureStatus(str, Enum):
    """Outcome of a flow enclosure: proved, unresolved or backend unavailable."""

    PROVEN = "PROVEN"
    UNRESOLVED = "UNRESOLVED"
    UNAVAILABLE = "UNAVAILABLE"


@dataclass(frozen=True)
class SweptSegment:
    """Enclosure of one integration substep of a held-input flow.

    ``offset`` and ``anomaly`` are the substep interval in anomaly (rad) relative
    to the hold start and as absolute bounds. The boxes are six-state enclosures
    at the substep start, over the whole substep, at its end, and of the Picard
    image and derivative used for the self-inclusion check. ``anomaly_rate`` is
    the enclosure of dq/dt when available.
    """

    offset: tuple[Fraction, Fraction]
    anomaly: tuple[Fraction, Fraction]
    initial_state: IntervalBox
    swept_state: IntervalBox
    endpoint: IntervalBox
    picard_image: IntervalBox
    derivative: IntervalBox
    picard_iterations: int
    anomaly_rate: IntervalBox | None = None

    def as_dict(self) -> dict:
        """Return the segment as strings and nested dicts of its boxes."""
        return {
            "offset": tuple(map(str, self.offset)),
            "anomaly": tuple(map(str, self.anomaly)),
            "initial_state": self.initial_state.as_dict(),
            "swept_state": self.swept_state.as_dict(),
            "endpoint": self.endpoint.as_dict(),
            "picard_image": self.picard_image.as_dict(),
            "derivative": self.derivative.as_dict(),
            "picard_iterations": self.picard_iterations,
            "anomaly_rate": self.anomaly_rate.as_dict() if self.anomaly_rate else None,
        }


class SegmentIndex:
    """Find the segments of one flow that meet an anomaly interval (rad)."""

    def __init__(self, segments):
        """Store the segments and the two ends of their anomaly ranges.

        Raises ValueError unless both ends increase from each segment to the next.
        """
        self.segments = segments
        self._starts, self._ends = (
            [segment.anomaly[side] for segment in segments] for side in (0, 1)
        )
        if any(
            later <= earlier
            for ends in (self._starts, self._ends)
            for earlier, later in itertools.pairwise(ends)
        ):
            raise ValueError("Flow segments do not advance in anomaly")

    def __call__(self, lower, upper):
        """Return the segments whose anomaly range meets [lower, upper], in order."""
        return self.segments[
            bisect_left(self._ends, lower) : bisect_right(self._starts, upper)
        ]


@dataclass(frozen=True)
class FlowCertificate(CanonicalRecord):
    """Result of enclosing a held-input flow, with its request and backend metadata.

    Only a PROVEN status carries an endpoint and swept state. Boxes are
    six-state [p, dp/dq] (m, m/rad); ``swept_physical_velocity`` is in m/s and
    ``elapsed_seconds`` encloses the physical duration in s; its lower end may be 0.
    The ``model_bounds`` and ``request`` records must not change after construction,
    because the fingerprint is computed once.
    """

    status: EnclosureStatus
    reason: str
    start_anomaly: tuple[Fraction, Fraction]
    hold_width: tuple[Fraction, Fraction]
    initial_state: IntervalBox
    endpoint: IntervalBox | None = None
    swept_state: IntervalBox | None = None
    segments: tuple[SweptSegment, ...] = ()
    precision_bits: int = 0
    backend_version: str = ""
    frame: str = FRAME
    model: str = ""
    model_bounds: dict = field(default_factory=dict)
    request: dict = field(default_factory=dict)
    swept_physical_velocity: IntervalBox | None = None
    elapsed_seconds: IntervalBox | None = None
    method: str = METHOD

    @property
    def proven(self) -> bool:
        """Return True when the status is PROVEN."""
        return self.status == EnclosureStatus.PROVEN

    @cached_property
    def segments_meeting(self) -> SegmentIndex:
        """Return the callable (lower, upper) that selects segments by anomaly."""
        return SegmentIndex(self.segments)

    def check_structure(self):
        """Check that the segments enclose the whole hold without gaps.

        Raises ValueError or TypeError for a missing or wrongly sized box, a negative
        hold, a gap in time, or a segment whose boxes break the state chain.
        """
        for box in (self.initial_state, self.endpoint, self.swept_state):
            if not isinstance(box, IntervalBox) or box.dimension != 6:
                raise ValueError(
                    "A proved flow requires six-state initial, endpoint and swept boxes"
                )
        start, hold = (
            _pair(self.start_anomaly, "flow start"),
            _pair(self.hold_width, "flow hold"),
        )
        if hold[0] < 0:
            raise ValueError("A proved flow cannot have a negative hold")
        if not self.segments:
            if (
                hold[1] != 0
                or self.endpoint != self.initial_state
                or self.swept_state != self.initial_state
            ):
                raise ValueError(
                    "Only an exact zero-width flow can omit continuous segments"
                )
            return
        offset, previous = Fraction(0), self.initial_state
        for segment in self.segments:
            if not isinstance(segment, SweptSegment):
                raise TypeError("Continuous coverage requires SweptSegment records")
            lo, hi = _pair(segment.offset, "segment offset")
            if lo != offset or hi <= lo:
                raise ValueError(
                    "Continuous segments must partition the complete hold without gaps"
                )
            qlo, qhi = _pair(segment.anomaly, "segment anomaly")
            if qlo > start[0] + lo or qhi < start[1] + hi:
                raise ValueError(
                    "Segment anomaly does not cover its declared clock and offset"
                )
            for box in (
                segment.initial_state,
                segment.swept_state,
                segment.endpoint,
                segment.picard_image,
                segment.derivative,
            ):
                if not isinstance(box, IntervalBox) or box.dimension != 6:
                    raise ValueError(
                        "Continuous segment boxes must all have six states"
                    )
            if (
                not segment.initial_state.contains(previous)
                or not segment.swept_state.contains(segment.initial_state)
                or not segment.swept_state.contains(segment.endpoint)
                or not self.swept_state.contains(segment.swept_state)
            ):
                raise ValueError(
                    "Continuous segment boxes do not enclose their complete state chain"
                )
            offset, previous = hi, segment.endpoint
        if offset != hold[1] or not self.swept_state.contains(self.endpoint):
            raise ValueError(
                "Continuous segments do not cover the complete hold and final successor"
            )

    def as_dict(self, *, include_segments: bool = True) -> dict:
        """Return the certificate as strings and nested dicts, optionally with segments.

        Inputs: include_segments adds the per-substep records under "segments".
        """
        result = {
            "status": self.status.value,
            "reason": self.reason,
            "method": self.method,
            "precision_bits": self.precision_bits,
            "backend_version": self.backend_version,
            "frame": self.frame,
            "model": self.model,
            "model_bounds": self.model_bounds,
            "request": self.request,
            "start_anomaly": tuple(map(str, self.start_anomaly)),
            "hold_width": tuple(map(str, self.hold_width)),
            "initial_state": self.initial_state.as_dict(),
            "endpoint": self.endpoint.as_dict() if self.endpoint else None,
            "swept_state": self.swept_state.as_dict() if self.swept_state else None,
            "swept_physical_velocity": self.swept_physical_velocity.as_dict()
            if self.swept_physical_velocity
            else None,
            "elapsed_seconds": self.elapsed_seconds.as_dict()
            if self.elapsed_seconds
            else None,
            "substeps": len(self.segments),
        }
        if include_segments:
            result["segments"] = tuple(segment.as_dict() for segment in self.segments)
        return result


def _orbital_coefficients(q, parameters: OrbitalModelBounds, ar):
    """Shared Arb coefficients of the supported analytical orbital model.

    Input and additional acceleration are deliberately separate from this
    state matrix, affine drift and physical anomaly rate.
    """
    e, alpha, beta, phase = (
        ar.interval(getattr(parameters, name))
        for name in ("eccentricity", "alpha", "beta", "theta0")
    )
    mu, axis = ar.scalar(parameters.mu), ar.scalar(parameters.semi_major_axis)
    h2 = mu * axis * (1 - e * e)
    exponential = (2 * alpha * q).exp()
    denominator = exponential + e * (q - phase).cos()
    if not denominator > 0 or not h2 > 0:
        raise _ProofUnresolved("Orbital denominator or h(e)^2 is not proved positive")
    scale = 1 + 4 * alpha * alpha
    radius = h2 * scale / (mu * denominator)
    k = (e * (q - phase).sin() - 2 * alpha * exponential) / denominator
    curvature = scale * exponential / denominator
    gamma, damping = beta - alpha, 2 * k - (beta - alpha)
    zero, one = ar.arb(0), ar.arb(1)
    matrix = (
        (zero, zero, zero, one, zero, zero),
        (zero, zero, zero, zero, one, zero),
        (zero, zero, zero, zero, zero, one),
        (1 - curvature, -damping, zero, damping, 2 * one, zero),
        (damping, 1 + 2 * curvature, zero, -2 * one, damping, zero),
        (zero, zero, -curvature, zero, zero, damping),
    )
    drift = (gamma * radius, -gamma * radius * k, zero)
    rate = h2.sqrt() * (-alpha * q).exp() / (radius * radius)
    if not rate > 0:
        raise _ProofUnresolved("dq/dt is not proved positive")
    return matrix, (zero, zero, zero) + drift, rate


class ValidatedFlowEncloser:
    """Finite-budget interval Picard integration with strict self-containment.

    Arb is imported only at the proof boundary. A missing library returns
    UNAVAILABLE. Domain failure, substep exhaustion and failed self-inclusion
    return UNRESOLVED. Unexpected programming errors propagate to the caller.
    """

    def __init__(self, config: ReachabilityConfig | None = None):
        """Store the configuration, defaulting to ReachabilityConfig()."""
        self.config = config or ReachabilityConfig()

    def enclose_orbital(
        self, request: HeldInputRequest, parameters: OrbitalModelBounds
    ) -> FlowCertificate:
        """Enclose the held-input flow of the analytical orbital model.

        Builds the affine coefficients with the held input and disturbance added to
        the acceleration rows, then delegates to ``_enclose``.
        Outputs: a FlowCertificate (PROVEN, UNRESOLVED or UNAVAILABLE).
        """

        def coefficients(q, ar):
            """Return (matrix, forcing, rate) over anomaly interval ``q`` (Arb ``ar``).

            The forcing is the model drift plus the held input and disturbance in the
            last three rows.
            """
            matrix, affine, rate = _orbital_coefficients(q, parameters, ar)
            control, disturbance = (
                ar.vector(request.held_input),
                ar.vector(request.acceleration_disturbance),
            )
            forcing = affine[:3] + tuple(
                d + u + w for d, u, w in zip(affine[3:], control, disturbance)
            )
            return matrix, forcing, rate

        return self._enclose(
            request.initial_state,
            request.start_anomaly,
            request.hold_width,
            coefficients,
            FRAME,
            "physical-lvlh-v1",
            parameters.as_dict(),
            request.as_dict(),
        )

    def _enclose(
        self, initial, start, hold, coefficients, frame, model, bounds, request
    ):
        """Run the Arb integration for an affine system and wrap the outcome.

        Inputs: initial box, start and hold anomaly pairs (rad), a ``coefficients``
        callable (q, ar) -> (matrix, forcing, rate), and frame, model, bounds and
        request metadata recorded in the certificate.
        Outputs: UNAVAILABLE if python-flint cannot be imported; UNRESOLVED if the
        integration raises _ProofUnresolved; otherwise the PROVEN certificate. The
        Arb lock and working precision are held during integration.
        """
        common = {
            "start_anomaly": start,
            "hold_width": hold,
            "initial_state": initial,
            "precision_bits": self.config.precision_bits,
            "frame": frame,
            "model": model,
            "model_bounds": bounds,
            "request": request,
        }
        try:
            import flint
        except ImportError as error:
            return FlowCertificate(
                EnclosureStatus.UNAVAILABLE,
                f"python-flint is required: {error}",
                **common,
            )
        common["backend_version"] = getattr(flint, "__version__", "unknown")
        with _ARB_LOCK, flint.ctx.workprec(self.config.precision_bits):
            ar = _ArbArithmetic(flint)
            try:
                return self._integrate(initial, start, hold, coefficients, ar, common)
            except _ProofUnresolved as error:
                return FlowCertificate(EnclosureStatus.UNRESOLVED, str(error), **common)

    def _integrate(self, initial, start, hold, coefficients, ar, common):
        """Partition the hold into substeps and enclose each by Picard self-inclusion.

        Each substep halves its width until the Picard check succeeds, and raises
        _ProofUnresolved if the width falls below min_step, max_substeps is
        exhausted or coefficients are not finite. Accumulates the swept hull, the
        endpoint (hulled over stop offsets when the hold width is uncertain), the
        physical velocity hull and an upper bound on elapsed seconds. A zero-width
        hold returns the initial box unchanged.
        """
        config, final_time = self.config, hold[1]
        if final_time == 0:
            return FlowCertificate(
                EnclosureStatus.PROVEN,
                "Zero-width hold: exact initial box",
                endpoint=initial,
                swept_state=initial,
                **common,
            )
        current, offset, proposed = (
            ar.vector(initial),
            Fraction(0),
            min(config.max_step, final_time),
        )
        segments, swept, terminal = [], None, None
        velocity, elapsed_upper = None, ar.arb(0)
        while offset < final_time:
            if len(segments) >= config.max_substeps:
                raise _ProofUnresolved("Continuous enclosure exhausted max_substeps")
            # Partition the remaining *exact* rational duration evenly. Repeated
            # decimal max_step subtraction from a binary float hold can leave a
            # tiny final tail below min_step, even for a zero vector field.
            remaining = final_time - offset
            ratio = remaining / proposed
            pieces = (ratio.numerator + ratio.denominator - 1) // ratio.denominator
            width = remaining / pieces
            while True:
                if width < config.min_step:
                    raise _ProofUnresolved(
                        "Continuous enclosure needs a substep below min_step"
                    )
                q_bounds = start[0] + offset, start[1] + offset + width
                q = ar.interval(q_bounds)
                try:
                    matrix, forcing, rate = coefficients(q, ar)
                    if not all(v.is_finite() for row in matrix for v in row) or not all(
                        v.is_finite() for v in forcing
                    ):
                        raise _ProofUnresolved("Nonfinite affine coefficient enclosure")
                    witness = self._picard(current, matrix, forcing, width, ar)
                except _ProofUnresolved:
                    witness = None
                if witness is not None:
                    break
                width /= 2
            candidate, image, derivative, endpoint, iterations = witness
            initial_box, candidate_box = ar.box(current), ar.box(candidate)
            endpoint_box = ar.box(endpoint)
            segment = SweptSegment(
                (offset, offset + width),
                q_bounds,
                initial_box,
                candidate_box,
                endpoint_box,
                ar.box(image),
                ar.box(derivative),
                iterations,
                ar.box((rate,)) if rate is not None else None,
            )
            segments.append(segment)
            swept = candidate_box if swept is None else swept.hull(candidate_box)
            # An uncertain stop time may be anywhere in [hold[0],hold[1]].
            if hold[0] != hold[1] and offset + width >= hold[0]:
                stop_offsets = ar.interval((max(Fraction(0), hold[0] - offset), width))
                stop_box = ar.box(
                    tuple(x + stop_offsets * f for x, f in zip(current, derivative))
                )
                terminal = stop_box if terminal is None else terminal.hull(stop_box)
            if rate is not None:
                physical_velocity = ar.box(tuple(v * rate for v in candidate[3:6]))
                velocity = (
                    physical_velocity
                    if velocity is None
                    else velocity.hull(physical_velocity)
                )
                elapsed_upper += ar.scalar(width) / rate
            current, offset = endpoint, offset + width
            proposed = min(config.max_step, 2 * width)
        if hold[0] == hold[1]:
            terminal = endpoint_box
        elapsed = (
            None
            if velocity is None
            else IntervalBox((0,), (ar.exact_point(elapsed_upper.upper()),))
        )
        return FlowCertificate(
            EnclosureStatus.PROVEN,
            "Every substep satisfies strict interval Picard self-inclusion",
            endpoint=terminal,
            swept_state=swept,
            segments=tuple(segments),
            swept_physical_velocity=velocity,
            elapsed_seconds=elapsed,
            **common,
        )

    def _picard(self, initial, matrix, forcing, width, ar):
        """Find an interval Picard candidate that strictly contains its image.

        Returns (candidate, image, derivative, endpoint, iteration) for the affine
        system x' = matrix*x + forcing over a substep of ``width``, or None if the
        image is not finite or strict self-inclusion is not reached within
        max_picard_iterations inflations.
        """
        h, offsets = ar.scalar(width), ar.interval((Fraction(0), width))

        def derivative(state):
            """Return matrix*state + forcing for an interval state tuple."""
            return tuple(
                sum((a * x for a, x in zip(row, state)), b)
                for row, b in zip(matrix, forcing)
            )

        first = derivative(initial)
        candidate = ar.inflate(
            tuple(x.union(x + offsets * f) for x, f in zip(initial, first)), self.config
        )
        for iteration in range(1, self.config.max_picard_iterations + 1):
            drift = derivative(candidate)
            image = tuple(x + offsets * f for x, f in zip(initial, drift))
            if not all(v.is_finite() for v in image):
                return None
            if all(y.contains_interior(p) for y, p in zip(candidate, image)):
                endpoint = tuple(x + h * f for x, f in zip(initial, drift))
                return candidate, image, drift, endpoint, iteration
            candidate = ar.inflate(
                tuple(y.union(p) for y, p in zip(candidate, image)), self.config
            )
        return None
