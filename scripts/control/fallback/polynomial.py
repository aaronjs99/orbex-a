"""polynomial.py: Exact shared-clock polynomial references and independent peer bounds.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass
from fractions import Fraction
from functools import cache, cached_property
from math import comb, lcm, perm
from typing import Any

from orbexa.common.intervals import IntervalBox, _exact, _over_common_denominator
from orbexa.control.fallback.refuge import _identity, _scope, fingerprint

POLYNOMIAL_PEER_METHOD = "exact-same-time-polynomial-reference-peer-v1"


def _derivative(coefficients, order):
    """Return the coefficients of the order-th derivative of a polynomial.

    Coefficients are ascending powers. Order zero returns the input, and a polynomial
    differentiated past its degree yields (Fraction(0),).
    """
    if order == 0:
        return coefficients
    return tuple(
        value * perm(i, order) for i, value in enumerate(coefficients) if i >= order
    ) or (Fraction(0),)


def _integer_value(values, scale, point, clock):
    """Return the exact value of a polynomial at point / clock from integers only.

    Inputs: ``values`` over ``scale`` are the ascending coefficients. Horner's rule in
    integers needs one reduction for the result.
    """
    total, power = values[-1], 1
    for value in reversed(values[:-1]):
        power *= clock
        total = total * point + value * power
    return Fraction(total, scale * power)


def _polynomial_shift(coefficients, offset):
    """Return the coefficients of the polynomial re-expanded about the point offset.

    Coefficients are ascending powers; the result p(offset + x) has the same length.
    """
    if offset == 0:
        return coefficients
    return tuple(
        sum(
            coefficients[i] * comb(i, j) * offset ** (i - j)
            for i in range(j, len(coefficients))
        )
        for j in range(len(coefficients))
    )


@cache
def _bernstein_rows(degree):
    """Return integer rows and their denominator from power to Bernstein coefficients.

    Row ``k`` holds ``C(k, j) / C(degree, j)`` for ``j <= k``, times the denominator.
    """
    scale = lcm(*(comb(degree, j) for j in range(degree + 1)))
    return tuple(
        tuple(comb(k, j) * (scale // comb(degree, j)) for j in range(k + 1))
        for k in range(degree + 1)
    ), scale


def _polynomial_range(coefficients, lower, upper):
    """Exact Bernstein convex hull, after retaining the common time variable."""
    # Shared fleet motion can cancel every nonconstant coefficient exactly.
    # Its interval is then a point; no basis shift or degree elevation remains.
    if coefficients and not any(coefficients[1:]):
        return coefficients[0], coefficients[0]
    return _integer_range(
        *_over_common_denominator(coefficients),
        *_over_common_denominator((lower, upper - lower)),
    )


def _integer_range(values, scale, window, clock):
    """Return the Bernstein hull of a polynomial from integers only.

    Inputs: ``values`` over ``scale`` are the ascending coefficients, and ``window``
    over ``clock`` the lower end and the width of the queried interval. Integer
    products need one reduction per returned bound.
    """
    degree, (start, width) = len(values) - 1, window
    starts, widths, clocks = [1], [1], [1]
    for _ in range(degree):
        starts.append(starts[-1] * start)
        widths.append(widths[-1] * width)
        clocks.append(clocks[-1] * clock)
    # p((start + width*s) / clock) times scale * clock**degree, in powers of s.
    terms = tuple(value * power for value, power in zip(values, reversed(clocks)))
    power = tuple(
        widths[j]
        * sum(comb(i, j) * terms[i] * starts[i - j] for i in range(j, degree + 1))
        for j in range(degree + 1)
    )
    rows, bernstein_scale = _bernstein_rows(degree)
    hull = tuple(sum(a * b for a, b in zip(row, power)) for row in rows)
    scale *= clocks[-1] * bernstein_scale
    return Fraction(min(hull), scale), Fraction(max(hull), scale)


@dataclass(frozen=True)
class PolynomialReferencePiece:
    """Three axis polynomials of the position on one finite reference-clock interval.

    Coefficients are ascending powers of (q - start), at most six per axis; start, end
    and q are unwrapped-anomaly reference-clock values.
    """

    start: Any
    end: Any
    coefficients: Any

    def __post_init__(self):
        """Convert the scope and coefficients to exact values and validate them.

        Raises ValueError unless there are three nonempty rows of at most six
        coefficients.
        """
        start, end = _scope(self.start, self.end)
        rows = tuple(tuple(map(_exact, row)) for row in self.coefficients)
        if len(rows) != 3 or any(not row or len(row) > 6 for row in rows):
            raise ValueError("Three polynomials of degree at most five are required")
        object.__setattr__(self, "start", start)
        object.__setattr__(self, "end", end)
        object.__setattr__(self, "coefficients", rows)

    @cached_property
    def unit_coefficients(self):
        """Return the axis polynomials in powers of (q - start) / (end - start).

        The piece width cancels from the coefficients and a query on the piece's own
        clock grid is a short fraction, so exact values and ranges stay cheap.
        """
        width = self.end - self.start
        return tuple(
            tuple(value * width**i for i, value in enumerate(row))
            for row in self.coefficients
        )

    @cached_property
    def _derivative_rows(self):
        """Return integer rows of each axis for the derivative orders 0 to 3.

        Every row is a pair of numerators and denominator in powers of the unit time.
        """
        width = self.end - self.start
        return tuple(
            tuple(
                _over_common_denominator(
                    [value / width**order for value in _derivative(row, order)]
                )
                for row in self.unit_coefficients
            )
            for order in range(4)
        )

    def jets(self, q):
        """Return the exact value, first and second derivative of each axis at clock q.

        Raises ValueError if q lies outside [start, end].
        """
        q = _exact(q)
        if not self.start <= q <= self.end:
            raise ValueError("Polynomial query exceeds its finite piece")
        unit = (q - self.start) / (self.end - self.start)
        return tuple(
            tuple(
                _integer_value(values, scale, unit.numerator, unit.denominator)
                for values, scale in rows
            )
            for rows in self._derivative_rows[:3]
        )

    def enclose(self, start, end, order):
        """Return an IntervalBox enclosing the order-th derivative of each axis.

        The range over [start, end] is bounded exactly by the Bernstein convex hull.
        The order is 0 to 3. Raises ValueError unless
        self.start <= start <= end <= self.end.
        """
        if not self.start <= start <= end <= self.end:
            raise ValueError("Polynomial range exceeds its finite piece")
        width = self.end - self.start
        window, clock = _over_common_denominator(
            ((start - self.start) / width, (end - start) / width)
        )
        pairs = tuple(
            _integer_range(values, scale, window, clock)
            for values, scale in self._derivative_rows[order]
        )
        return IntervalBox(tuple(lo for lo, _ in pairs), tuple(hi for _, hi in pairs))


@dataclass(frozen=True)
class PolynomialReferenceSource:
    """Full immutable analytic source for one existing C2 reference provider.

    The coefficient digest must also match the controller's original analytic
    reference-bound proof. This source never asserts a relation between errors.
    """

    pieces: Any
    reference_id: str
    frame: str
    clock_id: str

    def __post_init__(self):
        """Validate that the pieces form one gap-free C2 reference and identities.

        Raises TypeError for empty or non-PolynomialReferencePiece pieces, ValueError
        if adjacent pieces do not meet or their value, first and second derivatives
        differ at the joint, or if an identity is blank.
        """
        pieces = tuple(self.pieces)
        if not pieces or any(
            type(piece) is not PolynomialReferencePiece for piece in pieces
        ):
            raise TypeError(
                "Complete typed exact polynomial reference pieces are required"
            )
        for old, new in itertools.pairwise(pieces):
            if old.end != new.start or old.jets(old.end) != new.jets(new.start):
                raise ValueError(
                    "Polynomial peer sources must cover one gap-free C2 reference"
                )
        object.__setattr__(self, "pieces", pieces)
        for name in ("reference_id", "frame", "clock_id"):
            _identity(getattr(self, name), name)

    @cached_property
    def coefficient_fingerprint(self):
        """Return the cached digest of the polynomial pieces."""
        return fingerprint(self.pieces)

    @cached_property
    def fingerprint(self):
        """Return the cached digest of the whole source including identities."""
        return fingerprint(self)

    @property
    def proof_reference(self):
        """Return the proof reference string bound to the coefficient digest."""
        return "exact-quintic-Bernstein:" + self.coefficient_fingerprint

    def difference_bounds(self, other, start, end):
        """Return an IntervalBox enclosing self minus other over the clock window.

        Inputs:
            other: PolynomialReferenceSource in the same frame and clock.
            start, end: exact clock window.

        Splits the window at all piece boundaries, bounds each axis difference by
        the Bernstein range, and returns the hull of the sub-window boxes. Raises
        ValueError if the type, frame or clock differs, either source does not cover
        the window, or a sub-window piece is missing.
        """
        start, end = _scope(start, end)
        if (
            type(other) is not PolynomialReferenceSource
            or self.frame != other.frame
            or self.clock_id != other.clock_id
            or any(
                source.pieces[0].start > start or source.pieces[-1].end < end
                for source in (self, other)
            )
        ):
            raise ValueError(
                "Same-frame/clock polynomial sources must cover the entire peer window"
            )
        cuts = sorted(
            {
                start,
                end,
                *(
                    v
                    for source in (self, other)
                    for piece in source.pieces
                    for v in (piece.start, piece.end)
                    if start < v < end
                ),
            }
        )
        result = None
        for lower, upper in itertools.pairwise(cuts):
            left = next(
                (
                    piece
                    for piece in self.pieces
                    if piece.start <= lower < upper <= piece.end
                ),
                None,
            )
            right = next(
                (
                    piece
                    for piece in other.pieces
                    if piece.start <= lower < upper <= piece.end
                ),
                None,
            )
            if left is None or right is None:
                raise ValueError("Incomplete polynomial peer source window")
            ranges = []
            # Pieces on one common scope cancel shared translation in their unit
            # basis before the only shift. The Bernstein numbers are those of
            # shifting both polynomials separately.
            common = (left.start, left.end) == (right.start, right.end)
            width = left.end - left.start
            rows = (
                zip(left.unit_coefficients, right.unit_coefficients)
                if common
                else zip(left.coefficients, right.coefficients)
            )
            for first, second in rows:
                if common:
                    a, b = first, second
                    local_lower, local_upper = (
                        (lower - left.start) / width,
                        (upper - left.start) / width,
                    )
                else:
                    a, b = (
                        _polynomial_shift(first, lower - left.start),
                        _polynomial_shift(second, lower - right.start),
                    )
                    local_lower, local_upper = Fraction(0), upper - lower
                coefficients = tuple(
                    (a[i] if i < len(a) else 0) - (b[i] if i < len(b) else 0)
                    for i in range(max(len(a), len(b)))
                )
                ranges.append(_polynomial_range(coefficients, local_lower, local_upper))
            box = IntervalBox(tuple(v[0] for v in ranges), tuple(v[1] for v in ranges))
            result = box if result is None else result.hull(box)
        return result


@dataclass(frozen=True)
class PolynomialPeerBounds:
    """Hold the exact reference difference and relative position box of two peers."""

    first_id: str
    second_id: str
    start: Fraction
    end: Fraction
    first_controller_id: str
    second_controller_id: str
    first_reference_id: str
    second_reference_id: str
    first_source_id: str
    second_source_id: str
    first_omega: tuple
    second_omega: tuple
    reference_difference: IntervalBox
    relative_position: IntervalBox
    frame: str
    clock_id: str
    method: str = POLYNOMIAL_PEER_METHOD

    def __post_init__(self):
        """Validate scope, identities, error radii and the relative position box.

        Raises ValueError unless the two ids differ, both omega vectors have three
        nonnegative entries, both boxes are three-dimensional, the method matches,
        and relative_position equals reference_difference widened by the sum of the
        two omega values.
        """
        start, end = _scope(self.start, self.end)
        object.__setattr__(self, "start", start)
        object.__setattr__(self, "end", end)
        for name in (
            "first_id",
            "second_id",
            "first_controller_id",
            "second_controller_id",
            "first_reference_id",
            "second_reference_id",
            "first_source_id",
            "second_source_id",
            "frame",
            "clock_id",
        ):
            _identity(getattr(self, name), name)
        first, second = (
            tuple(map(_exact, self.first_omega)),
            tuple(map(_exact, self.second_omega)),
        )
        if (
            self.first_id == self.second_id
            or len(first) != 3
            or len(second) != 3
            or any(value < 0 for value in first + second)
            or any(
                not isinstance(box, IntervalBox) or box.dimension != 3
                for box in (self.reference_difference, self.relative_position)
            )
            or self.method != POLYNOMIAL_PEER_METHOD
        ):
            raise ValueError(
                "Complete exact independent peer error/reference bounds are required"
            )
        radius = tuple(a + b for a, b in zip(first, second))
        expected = IntervalBox(
            tuple(v - r for v, r in zip(self.reference_difference.lower, radius)),
            tuple(v + r for v, r in zip(self.reference_difference.upper, radius)),
        )
        if self.relative_position != expected:
            raise ValueError(
                "Peer error expansion differs from the independent Omega sum"
            )
        object.__setattr__(self, "first_omega", first)
        object.__setattr__(self, "second_omega", second)
