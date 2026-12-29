"""intervals.py: exact rational interval boxes and Arb ball arithmetic.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property
from numbers import Integral
from threading import RLock
from typing import Any

from orbexa.common.serialization import file_digest

_ARB_LOCK = RLock()
SOURCE_SHA256 = file_digest(__file__)


def _exact(value: Any) -> Fraction:
    """Interpret floats as their exact binary rational, strings as rationals."""
    if type(value) is Fraction:
        return value
    if isinstance(value, bool):
        raise ValueError("Boolean values are not numerical bounds")  # noqa: TRY004 - refused input is a ValueError
    if isinstance(value, Fraction):
        return value
    if isinstance(value, Integral):
        return Fraction(int(value))
    if isinstance(value, str):
        return Fraction(value)
    # as_integer_ratio also supports NumPy binary floating scalars without
    # silently converting them to a possibly narrower Python float first.
    if hasattr(value, "as_integer_ratio"):
        numerator, denominator = value.as_integer_ratio()
        return Fraction(int(numerator), int(denominator))
    raise TypeError("Use finite binary floats, integers, Fraction, or rational strings")


def _less(left: Fraction, right: Fraction) -> bool:
    """Return ``left < right`` without the type checks of the Fraction operators."""
    a, b = left.as_integer_ratio()
    c, d = right.as_integer_ratio()
    return a * d < c * b


def _coprime(numerator: int, denominator: int) -> Fraction:
    """Return the Fraction of two integers that are already in lowest terms.

    Inputs: ``denominator`` is positive. The constructor of Fraction would search for a
    common factor again.
    """
    value = object.__new__(Fraction)
    value._numerator, value._denominator = numerator, denominator
    return value


def _over_common_denominator(values: Sequence[Fraction]) -> tuple[list[int], int]:
    """Return integer numerators of exact rationals and their least common denominator.

    Sums and products of the numerators stay integers, so a long exact expression
    needs one reduction at its end instead of one per operation.
    """
    denominator = math.lcm(*(value.denominator for value in values))
    return [
        value.numerator * (denominator // value.denominator) for value in values
    ], denominator


def _sqrt_upper(value: Any) -> Fraction:
    """Return a rational upper bound of the square root of a nonnegative value.

    The root is rounded up on a grid of 1e-15. Raises ValueError for a negative
    value.
    """
    value = _exact(value)
    if value < 0:
        raise ValueError("Nonnegative square root required")
    scale = 10**15
    root = math.isqrt(value.numerator * scale * scale // value.denominator)
    if root * root * value.denominator < value.numerator * scale * scale:
        root += 1
    return Fraction(root, scale)


def _pair(values: Sequence[Any], name: str) -> tuple[Fraction, Fraction]:
    """Return ``(lower, upper)`` as exact Fractions from two bounds.

    Inputs: ``values`` holds the two bounds and ``name`` labels error messages.
    Raises ValueError unless there are exactly two bounds with lower <= upper.
    """
    if len(values) != 2:
        raise ValueError(f"{name} needs lower and upper bounds")
    lo, hi = map(_exact, values)
    if lo > hi:
        raise ValueError(f"{name} lower bound exceeds upper bound")
    return lo, hi


def _float_outward(value: Fraction, upward: bool) -> float:
    """Export only: check the rounded float against the exact rational."""
    try:
        rounded = float(value)
    except OverflowError:
        rounded = math.inf if value > 0 else -math.inf
    if math.isinf(rounded):
        if (rounded > 0) == upward:
            return rounded
        return math.nextafter(rounded, -math.inf if upward is False else math.inf)
    numerator, denominator = rounded.as_integer_ratio()
    excess = numerator * value.denominator - value.numerator * denominator
    if excess < 0 if upward else excess > 0:
        rounded = math.nextafter(rounded, math.inf if upward else -math.inf)
    return rounded


@dataclass(frozen=True)
class IntervalBox:
    """Closed componentwise box with exact rational endpoints.

    ``float_bounds`` are outward exports; proof decisions use rational bounds
    or Arb predicates directly.  No caller must recover bounds from a printed
    midpoint, decimal display, or a midpoint-only conversion.
    """

    lower: tuple[Any, ...]
    upper: tuple[Any, ...]

    def __post_init__(self):
        """Store the endpoints as exact Fractions.

        Raises ValueError unless the endpoints are nonempty, equally sized and
        ordered componentwise.
        """
        lo, hi = tuple(map(_exact, self.lower)), tuple(map(_exact, self.upper))
        if not lo or len(lo) != len(hi) or any(map(_less, hi, lo)):
            raise ValueError("A box requires equally sized nonempty ordered endpoints")
        object.__setattr__(self, "lower", lo)
        object.__setattr__(self, "upper", hi)

    @classmethod
    def _ordered(cls, lower, upper) -> IntervalBox:
        """Return the box of two tuples of Fractions that are known to be ordered."""
        box = object.__new__(cls)
        object.__setattr__(box, "lower", lower)
        object.__setattr__(box, "upper", upper)
        return box

    @classmethod
    def point(cls, values: Iterable[Any]) -> IntervalBox:
        """Return the degenerate box whose lower and upper endpoints are ``values``."""
        values = tuple(values)
        return cls(values, values)

    @classmethod
    def from_center_radius(cls, center, radius) -> IntervalBox:
        """Return the box from ``center - radius`` to ``center + radius``, exactly.

        Raises ValueError when the dimensions differ or any radius is negative.
        """
        center, radius = tuple(map(_exact, center)), tuple(map(_exact, radius))
        if len(center) != len(radius) or any(r < 0 for r in radius):
            raise ValueError("Center and nonnegative radius dimensions must agree")
        return cls(
            tuple(c - r for c, r in zip(center, radius)),
            tuple(c + r for c, r in zip(center, radius)),
        )

    @property
    def dimension(self) -> int:
        """Number of components."""
        return len(self.lower)

    def contains(self, other: IntervalBox) -> bool:
        """Return True when ``other`` has this dimension and lies inside this box."""
        return self.dimension == other.dimension and not (
            any(map(_less, other.lower, self.lower))
            or any(map(_less, self.upper, other.upper))
        )

    def widened(self, share) -> IntervalBox:
        """Return the box whose half-widths are larger by the exact fraction ``share``."""
        margin = [share * (b - a) / 2 for a, b in zip(self.lower, self.upper)]
        return IntervalBox(
            tuple(a - m for a, m in zip(self.lower, margin)),
            tuple(b + m for b, m in zip(self.upper, margin)),
        )

    def hull(self, other: IntervalBox) -> IntervalBox:
        """Return the smallest box containing this box and ``other``.

        Raises ValueError when the dimensions differ.
        """
        if self.dimension != other.dimension:
            raise ValueError("Cannot hull different box dimensions")
        return self._ordered(
            tuple(b if _less(b, a) else a for a, b in zip(self.lower, other.lower)),
            tuple(b if _less(a, b) else a for a, b in zip(self.upper, other.upper)),
        )

    def grown_past(self, image: IntervalBox, margin: Fraction) -> IntervalBox:
        """Return this box with each side that ``image`` reaches moved outside it.

        Such a side moves by 3/2 of the excess plus ``margin``. A side already
        strictly outside ``image`` stays: moving it would push stiff coupled
        components out again on every Picard attempt.
        """
        return IntervalBox(
            tuple(
                lo if lo < c else lo - Fraction(3, 2) * (lo - c) - margin
                for lo, c in zip(self.lower, image.lower)
            ),
            tuple(
                hi if d < hi else hi + Fraction(3, 2) * (d - hi) + margin
                for hi, d in zip(self.upper, image.upper)
            ),
        )

    def slice(self, start: int, end: int) -> IntervalBox:
        """Return the sub-box of components ``start`` up to ``end``."""
        return IntervalBox(self.lower[start:end], self.upper[start:end])

    def float_bounds(self) -> tuple[tuple[float, ...], tuple[float, ...]]:
        """Return float ``(lower, upper)`` tuples, rounded outward."""
        return (
            tuple(_float_outward(v, False) for v in self.lower),
            tuple(_float_outward(v, True) for v in self.upper),
        )

    @cached_property
    def _export(self) -> dict:
        """Return the cached values of ``as_dict``."""
        lower, upper = self.float_bounds()
        return {
            "lower": lower,
            "upper": upper,
            "exact_lower": tuple(map(str, self.lower)),
            "exact_upper": tuple(map(str, self.upper)),
        }

    def as_dict(self) -> dict:
        """Return a new dict of the box.

        Keys ``lower`` and ``upper`` hold outward float bounds, ``exact_lower`` and
        ``exact_upper`` rational strings.
        """
        return dict(self._export)


class _ProofUnresolved(Exception):
    """Raised when Arb cannot return a finite enclosure, so a proof stays unresolved."""


class _ArbArithmetic:
    """Conversions between exact rationals, Arb balls and interval boxes."""

    def __init__(self, flint):
        """Keep the ball, matrix and polynomial types of the supplied python-flint."""
        self.arb, self.arb_mat = flint.arb, flint.arb_mat
        self.arb_poly = flint.arb_poly

    def scalar(self, value):
        """Return the Arb ball for an exact value as numerator over denominator."""
        value = _exact(value)
        return self.arb(value.numerator) / self.arb(value.denominator)

    def interval(self, bounds):
        """Return an Arb ball covering ``(lo, hi)``, one ball when they are equal."""
        lo, hi = bounds
        return self.scalar(lo).union(self.scalar(hi)) if lo != hi else self.scalar(lo)

    def vector(self, box):
        """Return a tuple of Arb balls, one per component of ``box``."""
        return tuple(self.interval(bounds) for bounds in zip(box.lower, box.upper))

    @staticmethod
    def exact_ratio(ball):
        """Return numerator and denominator of the exact value of an Arb ball.

        The value is ``mantissa * 2**exponent``. Its mantissa is odd or zero, so the
        ratio is in lowest terms.
        """
        mantissa, exponent = map(int, ball.man_exp())
        return (
            (mantissa << exponent, 1) if exponent >= 0 else (mantissa, 1 << -exponent)
        )

    def exact_point(self, ball):
        """Return the exact rational value of an Arb ball."""
        return _coprime(*self.exact_ratio(ball))

    def box(self, balls):
        """Return the exact IntervalBox whose endpoints are the ball bounds.

        Raises _ProofUnresolved when any ball is nonfinite.
        """
        if not all(ball.is_finite() for ball in balls):
            raise _ProofUnresolved("Arb returned a nonfinite enclosure")
        return IntervalBox._ordered(
            tuple(self.exact_point(v.lower()) for v in balls),
            tuple(self.exact_point(v.upper()) for v in balls),
        )

    def inflate(self, balls, config):
        """Widen each ball radius by ``radius * inflation_fraction + padding``.

        Inputs: ``config`` supplies ``inflation_fraction`` and ``absolute_padding``.
        The added radius is rounded up.
        Outputs: a tuple of balls.
        """
        fraction, padding = (
            self.scalar(config.inflation_fraction),
            self.scalar(config.absolute_padding),
        )
        return tuple(
            v + self.arb(0, (v.rad() * fraction + padding).upper()) for v in balls
        )

    def square(self, value):
        """Return a ball enclosing the square of a ball.

        If the input contains 0, the result encloses [0, u] and its rounded radius
        can put the low end slightly below 0.
        """
        # flint 0.8's generic power uses log for negative balls, even **2.
        if not value.is_finite():
            raise _ProofUnresolved("Arb returned a nonfinite enclosure")
        lower, upper = value.lower(), value.upper()
        if lower == upper:
            return lower * lower
        near, far = (lower, upper) if abs(lower) < abs(upper) else (upper, lower)
        low = self.arb(0) if lower <= 0 <= upper else near * near
        return low.union(far * far)


class _Arithmetic(_ArbArithmetic):
    """Arb arithmetic with the elementary functions used by the flow proofs."""

    sqrt = staticmethod(lambda value: value.sqrt())
    exp = staticmethod(lambda value: value.exp())
    expm1 = staticmethod(lambda value: value.expm1())
    sin = staticmethod(lambda value: value.sin())
    cos = staticmethod(lambda value: value.cos())
