"""plan.py: Complete finite feedback plans and their remaining resources.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property
from typing import Any

from orbexa.common.immutability import WriteOnce
from orbexa.common.intervals import _exact
from orbexa.control.fallback.common import _pairs, _same_plant
from orbexa.control.fallback.geometry import (
    FleetGeometryCertificate,
    FleetGeometryOracle,
)
from orbexa.control.fallback.refuge import RefugeController, exact_record, fingerprint

FLEET_FALLBACK_METHOD = "exact-finite-fleet-feedback-fallback-v1"


@dataclass(frozen=True)
class FleetFeedbackSegment:
    """Hold one clock segment of executable feedback controllers for a named fleet."""

    controllers: Any

    def __post_init__(self):
        """Validate and normalize the named controllers of this segment.

        Raises TypeError unless every value is a RefugeController whose certificate is
        admissible. Raises ValueError unless all controllers share the same exact
        start and end of their certificate spec.
        """
        values = _pairs(self.controllers, "feedback controllers")
        if any(
            not isinstance(c, RefugeController) or not c.certificate.admissible
            for _, c in values
        ):
            raise TypeError(
                "Every fleet segment needs executable recertified feedback controllers"
            )
        object.__setattr__(self, "controllers", values)
        first = values[0][1].certificate.spec
        if any(
            c.certificate.spec.start != first.start
            or c.certificate.spec.end != first.end
            for _, c in values
        ):
            raise ValueError("Fleet controllers must share this segment's exact scope")

    @property
    def start(self):
        """Return the exact segment start shared by its controllers."""
        return self.controllers[0][1].certificate.spec.start

    @property
    def end(self):
        """Return the exact segment end shared by its controllers."""
        return self.controllers[0][1].certificate.spec.end

    @property
    def ids(self):
        """Return the fleet member identities in controller order."""
        return tuple(key for key, _ in self.controllers)

    @property
    def certificate_ids(self):
        """Return each controller certificate fingerprint in controller order."""
        return tuple(c.certificate.fingerprint for _, c in self.controllers)

    @cached_property
    def fuel_rates(self):
        """Return each member's upper bound on the fuel per unit of q (kg/rad)."""
        return {
            key: c.certificate.spec.fuel_rate_upper_per_q for key, c in self.controllers
        }

    @cached_property
    def fuel(self):
        """Return each member's upper bound on the fuel of the whole segment (kg)."""
        duration = self.end - self.start
        return {key: duration * rate for key, rate in self.fuel_rates.items()}


@dataclass(frozen=True)
class FleetFallbackCertificate:
    """Record the composed proof and refusal reasons of a finite fallback route."""

    start: Fraction
    end: Fraction
    controller_ids: tuple[tuple[str, ...], ...]
    geometry: tuple[FleetGeometryCertificate, ...]
    required_fuel: tuple[tuple[str, Fraction], ...]
    terminal_holding_start: Fraction
    terminal_reference_ids: tuple[tuple[str, str], ...]
    reasons: tuple[str, ...]
    source_plan_id: str | None = None
    method: str = FLEET_FALLBACK_METHOD

    @cached_property
    def admissible(self):
        """Return True if the method matches, no reasons exist and geometry passes."""
        return (
            self.method == FLEET_FALLBACK_METHOD
            and not self.reasons
            and all(p.admissible for p in self.geometry)
        )

    @cached_property
    def fingerprint(self):
        # Composition binds every complete immutable geometry proof without
        # serializing thousands of exact swept records again for each suffix.
        # The original proofs remain available in as_dict for full evidence.
        """Return the cached digest of the route fields and geometry proof digests."""
        return fingerprint(
            {
                "start": self.start,
                "end": self.end,
                "controller_ids": self.controller_ids,
                "geometry_ids": tuple(proof.fingerprint for proof in self.geometry),
                "required_fuel": self.required_fuel,
                "terminal_holding_start": self.terminal_holding_start,
                "terminal_reference_ids": self.terminal_reference_ids,
                "reasons": self.reasons,
                "source_plan_id": self.source_plan_id,
                "method": self.method,
            }
        )

    def as_dict(self):
        """Return the exact record with identity and a proven or refused status."""
        return dict(
            status="CONDITIONAL_PROVEN" if self.admissible else "REFUSED",
            identity=self.fingerprint,
            **exact_record(self),
        )


class FleetFallbackPlan(WriteOnce):
    """Complete finite feedback route followed by a proved holding interval.

    Segment references describe one continuous C2 route per member. Boundary
    changes in tube/gains need exact inclusion of the previous (e,s) set. A
    different route needs a replacement plan and whole-endpoint admission.
    The plan, its oracle, controllers and reference routes are written once, so the
    certificate proved at construction describes them until they are discarded.
    """

    def __init__(
        self,
        segments: Sequence[FleetFeedbackSegment],
        geometry: FleetGeometryOracle,
        proofs: Sequence[FleetGeometryCertificate] | None = None,
    ):
        """Compose segments and a geometry oracle into a certified fallback plan.

        Inputs:
            segments: nonempty sequence of FleetFeedbackSegment with identical fleet
                identity and order, ordered in the clock variable q.
            geometry: FleetGeometryOracle whose ids match the segments.
            proofs: the certificates this oracle already returned for the segments,
                in order. None asks the oracle for each of them here.

        Raises TypeError for an empty or untyped route or a wrong oracle type, and
        ValueError for a changed fleet order, a geometry context mismatch or a proof
        about another segment. Route gaps, identity changes, tube non-containment,
        reference jet mismatches, geometry refusals, a non-constant terminal reference,
        an insufficient terminal scope and fuel excess are recorded as reasons in
        self.certificate.
        """
        self.segments = tuple(segments)
        if not self.segments or not isinstance(geometry, FleetGeometryOracle):
            raise TypeError(
                "A nonempty finite feedback route and shared geometry oracle are required"
            )
        if any(not isinstance(s, FleetFeedbackSegment) for s in self.segments):
            raise TypeError("Every route segment must be typed")
        self.geometry_oracle = geometry
        self._start = self.segments[0].start
        ids, reasons = self.segments[0].ids, []
        if geometry.ids != ids:
            raise ValueError("Feedback and geometry fleet order must agree")
        if proofs is None:
            proofs = tuple(
                geometry.feedback_regions(dict(s.controllers), s.start, s.end)
                for s in self.segments
            )
        previous = None
        for segment, proof in zip(self.segments, proofs, strict=True):
            if segment.ids != ids:
                raise ValueError("Feedback fleet identity/order changed")
            for _, controller in segment.controllers:
                ctx = controller.certificate.spec.context
                if (
                    ctx.geometry_id != geometry.geometry_id
                    or ctx.target_model_id != geometry.target_model_id
                    or ctx.frame != geometry.frame
                    or ctx.clock_id != geometry.clock_id
                ):
                    raise ValueError("Feedback and whole-fleet geometry context differ")
            if previous is not None:
                if previous.end != segment.start:
                    reasons.append("Fallback route has a clock gap or overlap")
                for (key, old), (_, new) in zip(
                    previous.controllers, segment.controllers
                ):
                    a, b = old.certificate.spec, new.certificate.spec
                    if (
                        not _same_plant(a.context, b.context)
                        or a.context.reference_id != b.context.reference_id
                    ):
                        reasons.append(
                            f"{key}: route model/sensor/reference identity changed"
                        )
                    if any(o > n for o, n in zip(a.omega, b.omega)) or any(
                        p + abs(ln - lo) * o > pn
                        for p, ln, lo, o, pn in zip(
                            a.phi, b.lambda_gain, a.lambda_gain, a.omega, b.phi
                        )
                    ):
                        reasons.append(
                            f"{key}: next feedback region does not contain the previous invariant tube"
                        )
                    if old.reference_at(segment.start) != new.reference_at(
                        segment.start
                    ):
                        reasons.append(
                            f"{key}: reference jets differ at a feedback boundary"
                        )
            if not geometry.declares(
                proof, dict(segment.controllers), segment.start, segment.end
            ):
                raise ValueError("A geometry proof belongs to another route segment")
            reasons.extend(proof.reasons)
            previous = segment
        last = self.segments[-1]
        for key, c in last.controllers:
            if not c.certificate.reference_bounds.is_constant:
                reasons.append(
                    f"{key}: fallback has no constant-reference terminal holding region"
                )
            if last.end - last.start < c.certificate.spec.maximum_hold:
                reasons.append(
                    f"{key}: terminal holding scope does not cover one complete declared hold"
                )
        required = self.remaining_fuel(self._start)
        for key, value in required.items():
            reserves = [
                dict(s.controllers)[key].certificate.spec.available_fuel
                for s in self.segments
            ]
            if value > min(reserves):
                reasons.append(
                    f"{key}: route and terminal holding exceed the fuel reserve"
                )
        self.certificate = FleetFallbackCertificate(
            self._start,
            last.end,
            tuple(s.certificate_ids for s in self.segments),
            tuple(proofs),
            tuple(required.items()),
            last.start,
            tuple(
                (key, c.certificate.spec.context.reference_id)
                for key, c in last.controllers
            ),
            tuple(reasons),
        )

    @property
    def ids(self):
        """Return the fleet member identities of the route."""
        return self.segments[0].ids

    @property
    def fingerprint(self):
        """Return the certificate digest, the identity of the admitted plan."""
        return self.certificate.fingerprint

    def segment_at(self, q, hold_width=0):
        """Return the segment containing clock q whose scope holds the whole hold.

        Inputs:
            q: clock value, exact. hold_width: nonnegative hold length in q.

        A zero hold at the final end selects the last segment. Raises ValueError for
        a negative hold, a q outside every segment, a hold crossing the segment end,
        or a hold above a controller's maximum_hold.
        """
        q, h = _exact(q), _exact(hold_width)
        if h < 0:
            raise ValueError("Negative fallback hold")
        selected = next((s for s in self.segments if s.start <= q < s.end), None)
        if selected is None and h == 0 and q == self.segments[-1].end:
            selected = self.segments[-1]
        if (
            selected is None
            or q + h > selected.end
            or any(h > c.certificate.spec.maximum_hold for _, c in selected.controllers)
        ):
            raise ValueError(
                "Complete hold must fit one installed finite feedback segment"
            )
        return selected

    def contains(self, state_boxes, q, hold_width=0):
        """Return True if every member's state box lies in its controller's region.

        Returns False if the certificate is not admissible or the keys differ from
        the fleet ids. Otherwise checks the segment selected by
        segment_at(q, hold_width), which may raise ValueError.
        """
        if not self.certificate.admissible or set(state_boxes) != set(self.ids):
            return False
        segment = self.segment_at(q, hold_width)
        return all(
            c.contains(state_boxes[key], q, hold_width)
            for key, c in segment.controllers
        )

    def remaining_fuel(self, q):
        """Return per-member fuel upper bounds needed from clock q to the route end.

        Sums the overlap length of each segment with [q, end] times the controller
        fuel_rate_upper_per_q. Raises ValueError if q is outside the route (or the
        suffix view start).
        """
        q = _exact(q)
        if not self._start <= q <= self.segments[-1].end:
            raise ValueError("Fuel query is outside the finite fallback route")
        for segment, later in zip(self.segments, self._fuel_after):
            if segment.end > q:
                width = segment.end - max(q, segment.start)
                return {
                    key: later[key] + width * segment.fuel_rates[key]
                    for key in self.ids
                }
        return dict.fromkeys(self.ids, Fraction(0))

    @cached_property
    def _fuel_after(self):
        """Return per segment the fuel bound of each member after its end (kg)."""
        sums = [dict.fromkeys(self.ids, Fraction(0))]
        for segment in reversed(self.segments[1:]):
            sums.append({key: sums[-1][key] + segment.fuel[key] for key in self.ids})
        return tuple(reversed(sums))

    def suffix(self, start):
        """Restrict a proved route's clock domain without rebuilding bounds.

        Retains the original global reference/drift/geometry proofs on a
        superset of the new scope. No reference, tube or plant changes. Fresh
        whole-endpoint admission is still mandatory before switching to it.
        """
        start = _exact(start)
        if (
            not self.certificate.admissible
            or not self.certificate.start <= start < self.certificate.end
        ):
            raise ValueError(
                "A suffix needs an admitted nonempty remaining finite domain"
            )
        selected = tuple(
            (s, p)
            for s, p in zip(self.segments, self.certificate.geometry)
            if s.end > start
        )
        value = object.__new__(FleetFallbackPlan)
        value.segments = tuple(s for s, _ in selected)
        value.geometry_oracle = self.geometry_oracle
        value._start = start
        value.certificate = FleetFallbackCertificate(
            start=start,
            end=self.certificate.end,
            controller_ids=tuple(s.certificate_ids for s, _ in selected),
            geometry=tuple(p for _, p in selected),
            required_fuel=tuple(self.remaining_fuel(start).items()),
            terminal_holding_start=max(start, self.certificate.terminal_holding_start),
            terminal_reference_ids=self.certificate.terminal_reference_ids,
            reasons=(),
            source_plan_id=self.fingerprint,
        )
        return value
