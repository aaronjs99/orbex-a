"""reference.py: Exact C2 polynomial routes and Bernstein reference enclosures.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
from functools import cached_property

import numpy as np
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


def quintic_coefficients(duration, initial, final):
    """Return the coefficients of a quintic between two jets, lowest power first.

    Inputs: ``initial`` and ``final`` hold a position, velocity and acceleration. They
    may be exact numbers or arrays with one entry per axis; the result has their type.
    """
    (p0, v0, a0), (p1, v1, a1) = initial, final
    c2 = a0 / 2
    dp = p1 - p0 - v0 * duration - c2 * duration**2
    dv = v1 - v0 - a0 * duration
    da = a1 - a0
    return (
        p0,
        v0,
        c2,
        10 * dp / duration**3 - 4 * dv / duration**2 + da / (2 * duration),
        -15 * dp / duration**4 + 7 * dv / duration**3 - da / duration**2,
        6 * dp / duration**5 - 3 * dv / duration**4 + da / (2 * duration**3),
    )


def quintic_piece(start, end, initial, final):
    """Return the exact quintic piece between two reference jets.

    Inputs: ``start`` and ``end`` in rad of anomaly; ``initial`` and ``final`` hold a
    position (m), a velocity (m/rad) and an acceleration (m/rad^2), three values each.
    Outputs: PolynomialReferencePiece that takes both jets exactly. Raises ValueError
    unless start < end.
    """
    start, end = _scope(start, end)
    jets = zip(*(_vec(value, 3, "reference jet") for value in (*initial, *final)))
    rows = [quintic_coefficients(end - start, jet[:3], jet[3:]) for jet in jets]
    return PolynomialReferencePiece(start, end, rows)


def retreat_pieces(start, retreat_end, hold_end, initial, goal):
    """Return a quintic retreat to rest and the constant hold that follows it.

    Inputs: three anomalies (rad) in increasing order; ``initial`` holds the position
    (m), velocity (m/rad) and acceleration (m/rad^2) at ``start`` and ``goal`` the
    position (m) held from ``retreat_end`` to ``hold_end``.
    """
    goal, rest = _vec(goal, 3, "refuge position"), (0, 0, 0)
    return (
        quintic_piece(start, retreat_end, initial, (goal, rest, rest)),
        PolynomialReferencePiece(
            retreat_end, hold_end, tuple((value,) for value in goal)
        ),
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
        # The checks of one hold ask for the jet at its start several times.
        self._latest = {}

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
        known = self._latest.get(q)
        if known is not None:
            return known
        piece = next((p for p in self.pieces if p.start <= q < p.end), None)
        if piece is None and q == self.pieces[-1].end:
            piece = self.pieces[-1]
        if piece is None:
            raise ValueError("Reference sample exceeds its finite route")
        jet = ReferenceJet(
            q, *piece.jets(q), self.reference_id, self.frame, self.clock_id
        )
        self._latest.clear()
        self._latest[q] = jet
        return jet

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

    @property
    def boundaries(self):
        """Return the exact anomalies at which the pieces start and the route ends."""
        return (*(piece.start for piece in self.pieces), self.pieces[-1].end)

    def samples(self, per_piece=33):
        """Return sampled positions (m) and accelerations (m/rad^2) of the route.

        Inputs: ``per_piece`` equally spaced samples on every piece, ends included.
        Outputs: two floating-point arrays with one row per sample. They choose between
        proposals; they are no bound and enter no proof.
        """
        fraction = np.linspace(0.0, 1.0, per_piece)[:, None] ** np.arange(6)
        positions, accelerations = [], []
        for piece in self.pieces:
            width = piece.end - piece.start
            scaled = np.zeros((6, 3))
            for axis, row in enumerate(piece.coefficients):
                for power, value in enumerate(row):
                    scaled[power, axis] = float(value * width**power)
            powers = np.arange(6)
            curvature = (powers * (powers - 1))[2:, None] * scaled[2:]
            positions.append(fraction @ scaled)
            accelerations.append(fraction[:, :4] @ curvature / float(width) ** 2)
        return np.concatenate(positions), np.concatenate(accelerations)
