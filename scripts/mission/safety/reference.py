"""reference.py: Exact C2 polynomial routes and Bernstein reference enclosures.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
from functools import cached_property

from orbexa.common.immutability import WriteOnce
from orbexa.common.intervals import _exact
from orbexa.control.fallback.polynomial import (
    PolynomialReferencePiece,
    PolynomialReferenceSource,
)
from orbexa.control.fallback.refuge import (
    ReferenceBounds,
    ReferenceJet,
    _absbox,
    _identity,
    _scope,
    _vec,
    exact_record,
    fingerprint,
)


class C2RefugeReference(WriteOnce):
    """Exact continuous polynomial route with a final constant holding piece."""

    def __init__(self, pieces, *, frame, clock_id, reference_id=None):
        """Store a finite route of pieces joined at exact common C2 jets.

        Inputs: pieces, PolynomialReferencePiece items; frame and clock_id identities;
            reference_id, which defaults to a fingerprint of the pieces, frame and
            clock. Raises ValueError if pieces are empty or of another type, if
            neighboring pieces do not meet with equal jets of orders 0 to 2, or if an
            identity is invalid.
        """
        self.pieces = tuple(pieces)
        if not self.pieces or any(
            not isinstance(piece, PolynomialReferencePiece) for piece in self.pieces
        ):
            raise ValueError("A finite polynomial route is required")
        for old, new in itertools.pairwise(self.pieces):
            if old.end != new.start or old.jets(old.end) != new.jets(new.start):
                raise ValueError("Reference pieces must join at exact common C2 jets")
        self.frame, self.clock_id = (
            _identity(frame, "reference frame"),
            _identity(clock_id, "clock identity"),
        )
        self.reference_id = reference_id or fingerprint(
            {"pieces": exact_record(self.pieces), "frame": frame, "clock_id": clock_id}
        )
        _identity(self.reference_id, "reference identity")

    @classmethod
    def retreat(
        cls,
        *,
        start,
        retreat_end,
        hold_end,
        initial_state,
        refuge_position,
        initial_acceleration=(0, 0, 0),
        frame,
        clock_id,
        reference_id=None,
    ):
        """Build a quintic retreat piece followed by a constant hold at the refuge.

        The quintic starts from initial_state (position then velocity in the frame) and
        initial_acceleration at start, and reaches refuge_position at retreat_end with
        zero velocity and zero acceleration. The constant piece holds that position
        until hold_end. Raises ValueError for an invalid scope or vector size.
        """
        start, retreat_end = _scope(start, retreat_end)
        _, hold_end = _scope(retreat_end, hold_end)
        x, goal = (
            _vec(initial_state, 6, "reference initial state"),
            _vec(refuge_position, 3, "refuge position"),
        )
        acceleration = _vec(initial_acceleration, 3, "initial reference acceleration")
        duration, rows = retreat_end - start, []
        for p, v, a, g in zip(x[:3], x[3:], acceleration, goal):
            c0, c1, c2 = p, v, a / 2
            dp, dv, da = (
                g - c0 - c1 * duration - c2 * duration**2,
                -c1 - 2 * c2 * duration,
                -2 * c2,
            )
            rows.append(
                (
                    c0,
                    c1,
                    c2,
                    10 * dp / duration**3 - 4 * dv / duration**2 + da / (2 * duration),
                    -15 * dp / duration**4 + 7 * dv / duration**3 - da / duration**2,
                    6 * dp / duration**5
                    - 3 * dv / duration**4
                    + da / (2 * duration**3),
                )
            )
        return cls(
            (
                PolynomialReferencePiece(start, retreat_end, rows),
                PolynomialReferencePiece(
                    retreat_end, hold_end, tuple((g,) for g in goal)
                ),
            ),
            frame=frame,
            clock_id=clock_id,
            reference_id=reference_id,
        )

    @cached_property
    def _source(self):
        """Return the analytic source record of the route, built once."""
        return PolynomialReferenceSource(
            self.pieces, self.reference_id, self.frame, self.clock_id
        )

    def polynomial_source(self):
        """Return the immutable PolynomialReferenceSource of this route."""
        return self._source

    def sample(self, q):
        """Return the exact ReferenceJet of the route at q.

        The piece containing q is used (the last piece at its end). Raises ValueError if
        q is outside the route.
        """
        q = _exact(q)
        piece = next((p for p in self.pieces if p.start <= q < p.end), None)
        if piece is None and q == self.pieces[-1].end:
            piece = self.pieces[-1]
        if piece is None:
            raise ValueError("Reference sample exceeds its finite route")
        return ReferenceJet(
            q, *piece.jets(q), self.reference_id, self.frame, self.clock_id
        )

    def bounds(self, start, end):
        """Return ReferenceBounds enclosing the route over [start, end].

        Orders 0 to 2 give position, velocity and acceleration boxes; order 3 gives the
        absolute one-sided jerk bound. Each is the hull of the Bernstein enclosures of
        the overlapping pieces. Raises ValueError if the query leaves the route.
        """
        start, end = _scope(start, end)
        if start < self.pieces[0].start or end > self.pieces[-1].end:
            raise ValueError("Reference bound query exceeds its finite route")
        ranges = []
        for order in range(4):
            value = None
            for piece in self.pieces:
                lower, upper = max(start, piece.start), min(end, piece.end)
                if lower < upper:
                    local = piece.enclose(lower, upper, order)
                    value = local if value is None else value.hull(local)
            ranges.append(value)
        return ReferenceBounds(
            start,
            end,
            *ranges[:3],
            _absbox(ranges[3]),
            self.reference_id,
            self.frame,
            self.clock_id,
            self._source.proof_reference,
            (
                "Exact rational polynomial coefficients and exact C2 boundary identities",
                "Bernstein convex hull encloses every position, velocity, acceleration and one-sided jerk value",
            ),
            proof_kind="analytic-global",
        )

    def windows(self, maximum_width, maximum_windows=10000):
        """Split every piece into equal windows no wider than maximum_width.

        Returns a tuple of (start, end) pairs. Raises ValueError if maximum_width is not
        positive or the window count would exceed maximum_windows.
        """
        width = _exact(maximum_width)
        if width <= 0:
            raise ValueError("Positive finite reference bound width is required")
        output = []
        for piece in self.pieces:
            ratio = (piece.end - piece.start) / width
            count = max(
                1, (ratio.numerator + ratio.denominator - 1) // ratio.denominator
            )
            if len(output) + count > maximum_windows:
                raise ValueError("Finite reference-window budget exhausted")
            step = (piece.end - piece.start) / count
            output.extend(
                (piece.start + i * step, piece.start + (i + 1) * step)
                for i in range(count)
            )
        return tuple(output)
