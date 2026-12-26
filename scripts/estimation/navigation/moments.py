"""moments.py: Exact moments of the certified acceleration over the retained holds.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
from fractions import Fraction

from orbexa.common.intervals import IntervalBox


class AccelerationMoments:
    """Integrate the acceleration bounds of one chaser over its last holds.

    The running sums hold the integrals of a(s) and of s*a(s) over the unwrapped anomaly
    s, for the lower and the upper bound of each acceleration component. The integral of
    (s - q0)*a(s) is a difference of two sums, so a query costs the same for every
    interval. All values are exact.
    """

    def __init__(self, maximum_holds):
        """Start without a hold and keep at most ``maximum_holds`` of them."""
        self._counts = deque(maxlen=maximum_holds)
        self._first = 0
        self._starts, self._ends, self._bounds = [], [], []
        self._sums = [((Fraction(0),) * 3,) * 4]

    def append(self, start, segments):
        """Add one hold and forget the oldest one when the number is reached.

        Inputs: ``start`` is the anomaly at which the last hold ended (rad);
        ``segments`` are the swept segments of the flow over the hold. Components 3 to 5
        of a segment derivative bound the acceleration.
        """
        if len(self._counts) == self._counts.maxlen:
            self._first += self._counts[0]
        self._counts.append(len(segments))
        for segment in segments:
            lo, hi = (start + offset for offset in segment.offset)
            bounds = segment.derivative.lower[3:], segment.derivative.upper[3:]
            self._starts.append(lo)
            self._ends.append(hi)
            self._bounds.append(bounds)
            self._sums.append(self._advanced(self._sums[-1], bounds, lo, hi))
        if self._first >= len(self._starts) - self._first:
            for values in self._starts, self._ends, self._bounds, self._sums:
                del values[: self._first]
            self._first = 0

    @staticmethod
    def _advanced(sums, bounds, start, end):
        """Return the sums after constant ``bounds`` from one anomaly to another."""
        weights = end - start, (end * end - start * start) / 2
        return tuple(
            tuple(p + weight * v for p, v in zip(row, bound))
            for row, (bound, weight) in zip(
                sums, ((bound, weight) for bound in bounds for weight in weights)
            )
        )

    def _at(self, q):
        """Return the sums at an anomaly inside the retained holds (rad)."""
        index = bisect_left(self._ends, q, self._first)
        if q == self._ends[index]:
            return self._sums[index + 1]
        return self._advanced(
            self._sums[index], self._bounds[index], self._starts[index], q
        )

    def integrals(self, starts, end):
        """Bound the integral of (s - q0)*a(s) from each q0 in ``starts`` to ``end``.

        Outputs: for each q0 the lower and the upper bound of the three components, or
        None when the retained holds do not cover the interval.
        """
        if self._first == len(self._starts) or end > self._ends[-1]:
            return (None,) * len(starts)
        last = self._at(end) if end > self._starts[self._first] else None
        return tuple(
            self._between(self._at(q0), last, q0)
            if self._starts[self._first] <= q0 < end
            else None
            for q0 in starts
        )

    def carried(self, box, start, end):
        """Carry a box of states from one retained anomaly to a later one.

        A motion with position p and velocity w at ``start`` has the velocity
        w + integral(a) and the position p + w*(end - start) + integral((end - s)*a(s))
        at ``end``. The weights are not negative, so the lower and the upper bounds of
        the acceleration give the lower and the upper bounds of both.
        Inputs: ``box`` holds position (m) and velocity (m/rad); the anomalies (rad) lie
        inside the retained holds.
        """
        first, last, duration = self._at(start), self._at(end), end - start
        bounds = []
        for state, k in (box.lower, 0), (box.upper, 2):
            change = tuple(b - a for a, b in zip(first[k], last[k]))
            moment = tuple(b - a for a, b in zip(first[k + 1], last[k + 1]))
            bounds.append(
                tuple(
                    p + duration * w + end * c - m
                    for p, w, c, m in zip(state[:3], state[3:], change, moment)
                )
                + tuple(w + c for w, c in zip(state[3:], change))
            )
        return IntervalBox(*bounds)

    @staticmethod
    def _between(first, last, q0):
        """Return the lower and the upper integral between two sums."""
        return tuple(
            tuple(
                b - a - q0 * (d - c)
                for a, b, c, d in zip(first[k + 1], last[k + 1], first[k], last[k])
            )
            for k in (0, 2)
        )
