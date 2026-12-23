"""moments.py: Exact acceleration-history moment indexing for navigation queries.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from bisect import bisect_left
from collections import deque
from fractions import Fraction

from orbexa.common.intervals import IntervalBox
from orbexa.proofs.reachability import FlowCertificate, SweptSegment


class _AccelerationMomentLedger:
    """Bounded exact acceleration moments keyed by the scalars of each hold.

    Lower and upper acceleration supports have separate scalar moments M0 and
    M1. Their query integral is delta(M1)-q0*delta(M0), exactly the old
    nonnegative segment weights. No interval subtraction or proof identity is
    cached. A hold's scalars are read once, when the hold first appears; holds are
    immutable proof records. Unsupported types or incomplete topology defer to the
    old scan.
    """

    def __init__(self):
        """Create an empty ledger bound to no history."""
        self.owner, self.keys, self.sources, self.valid = None, (), (), False
        self._clear()

    def _clear(self):
        """Reset the segment index, moment prefix sums and counters."""
        self.starts, self.ends, self.coefficients = [], [], []
        self.prefix = [((Fraction(0),) * 3,) * 4]
        self.counts, self.head, self.dead_holds = [], 0, 0

    @staticmethod
    def _key(hold, agent):
        """Return a tuple of ids and exact numerator/denominator integers for one hold.

        Outputs: None when the hold, its flow for agent, or any segment is not of the
        exact expected type and shape (Fraction start/end and offsets, six-component
        IntervalBox derivative of Fraction bounds).
        """
        if type(hold) is not dict or type(hold.get("flows")) is not dict:
            return None
        start, end = hold.get("start"), hold.get("end")
        if type(start) is not Fraction or type(end) is not Fraction:
            return None
        flow = hold["flows"].get(agent)
        if type(flow) is not FlowCertificate or type(flow.segments) is not tuple:
            return None
        segments = []
        for segment in flow.segments:
            if (
                type(segment) is not SweptSegment
                or type(segment.offset) is not tuple
                or len(segment.offset) != 2
                or any(type(value) is not Fraction for value in segment.offset)
                or type(segment.derivative) is not IntervalBox
                or len(segment.derivative.lower) != 6
                or len(segment.derivative.upper) != 6
            ):
                return None
            lo, hi = segment.offset
            lower, upper = segment.derivative.lower[3:], segment.derivative.upper[3:]
            if any(type(value) is not Fraction for value in lower + upper):
                return None
            scalars = tuple(
                part
                for value in lower + upper
                for part in (value.numerator, value.denominator)
            )
            segments.append(
                (
                    id(segment),
                    id(segment.derivative),
                    lo.numerator,
                    lo.denominator,
                    hi.numerator,
                    hi.denominator,
                    scalars,
                )
            )
        return (
            id(hold),
            start.numerator,
            start.denominator,
            end.numerator,
            end.denominator,
            id(flow),
            id(flow.segments),
            tuple(segments),
        )

    def _append(self, key):
        """Append the segments of one hold key to the moment prefix sums.

        Outputs: False when a value is not a normalized positive-denominator
        fraction, the hold does not start where the previous one ended, the segments
        are not contiguous from offset 0 to the hold end, or a lower acceleration
        bound exceeds its upper bound; True otherwise. Segment moments use the
        acceleration components (derivative indices 3 to 5).
        """
        scalars = key[1:5] + tuple(
            value for segment in key[7] for value in segment[2:6] + segment[6]
        )
        # Fraction's usual normalization can itself be broken by forced
        # mutation. Such data keeps the original scan's arithmetic semantics.
        if any(type(value) is not int for value in scalars) or any(
            d <= 0 or math.gcd(n, d) != 1 for n, d in zip(scalars[::2], scalars[1::2])
        ):
            return False
        start, end = Fraction(key[1], key[2]), Fraction(key[3], key[4])
        if end <= start or self.ends and start != self.ends[-1]:
            return False
        cursor = Fraction(0)
        for segment in key[7]:
            lo, hi = Fraction(segment[2], segment[3]), Fraction(segment[4], segment[5])
            if lo != cursor or hi <= lo:
                return False
            a, b = start + lo, start + hi
            values = segment[6]
            lower = tuple(Fraction(values[i], values[i + 1]) for i in (0, 2, 4))
            upper = tuple(Fraction(values[i], values[i + 1]) for i in (6, 8, 10))
            if any(lo > hi for lo, hi in zip(lower, upper)):
                return False
            dt, moment, previous = b - a, (b * b - a * a) / 2, self.prefix[-1]
            self.prefix.append(
                tuple(
                    tuple(p + weight * v for p, v in zip(row, bound))
                    for row, bound, weight in (
                        (previous[0], lower, dt),
                        (previous[1], lower, moment),
                        (previous[2], upper, dt),
                        (previous[3], upper, moment),
                    )
                )
            )
            self.starts.append(a)
            self.ends.append(b)
            self.coefficients.append((lower, upper))
            cursor = hi
        if start + cursor != end:
            return False
        self.counts.append(len(key[7]))
        return True

    def _rebuild(self, keys):
        """Clear the ledger and append every key; return True if all were appended."""
        self._clear()
        return all(self._append(key) for key in keys)

    def _prepare(self, history, agent):
        """Synchronize the ledger with the hold history for agent and return validity.

        Outputs: False when history is not a bounded nonempty deque or a hold has an
        unexpected form. Unchanged keys reuse the ledger; evicted leading holds are
        dropped and new holds appended when the retained holds overlap; otherwise
        the ledger is rebuilt. Sets owner, keys and sources.
        """
        if type(history) is not deque or history.maxlen is None or not history:
            return False
        sources = tuple(history)
        # self.sources keeps these holds alive, so their ids stay unique.
        known = (
            dict(zip(map(id, self.sources), self.keys)) if self.owner is history else {}
        )
        try:
            keys = tuple(
                known.get(id(hold)) or self._key(hold, agent) for hold in sources
            )
        except (KeyError, IndexError, AttributeError, TypeError, ValueError):
            return False
        if any(key is None for key in keys):
            return False
        if self.owner is history and keys == self.keys:
            return self.valid
        incremental = False
        if self.owner is history and self.valid:
            index = next(
                (i for i, key in enumerate(self.keys) if key[0] == keys[0][0]), None
            )
            if index is not None:
                overlap = len(self.keys) - index
                if len(keys) >= overlap and self.keys[index:] == keys[:overlap]:
                    self.head += sum(self.counts[:index])
                    self.dead_holds += index
                    self.counts = self.counts[index:]
                    incremental = all(self._append(key) for key in keys[overlap:])
        self.valid = incremental or self._rebuild(keys)
        self.owner, self.keys, self.sources = history, keys, sources
        live = len(self.starts) - self.head
        if self.valid and (
            self.head >= max(1, live) or self.dead_holds >= history.maxlen
        ):
            self.valid = self._rebuild(keys)
        return self.valid

    def _at(self, q):
        """Return the prefix moments at unwrapped anomaly q, or None if outside."""
        index = bisect_left(self.ends, q, self.head)
        if index >= len(self.ends) or q < self.starts[index]:
            return None
        if q == self.starts[index]:
            return self.prefix[index]
        if q == self.ends[index]:
            return self.prefix[index + 1]
        dt, moment = (
            q - self.starts[index],
            (q * q - self.starts[index] * self.starts[index]) / 2,
        )
        previous, (lower, upper) = self.prefix[index], self.coefficients[index]
        return tuple(
            tuple(p + weight * v for p, v in zip(row, bound))
            for row, bound, weight in (
                (previous[0], lower, dt),
                (previous[1], lower, moment),
                (previous[2], upper, dt),
                (previous[3], upper, moment),
            )
        )

    def integrals(self, history, agent, queries):
        """Return the acceleration-moment bounds for a batch of anomaly queries.

        Inputs: history: the filter's hold deque; queries: (q0, q1) anomaly pairs.
        Outputs: NotImplemented when the ledger cannot serve the history, otherwise
        one entry per query: None when it lies outside the retained holds, or the
        (lower, upper) three-component tuples of _integral_prepared.
        """
        queries = tuple(queries)
        if any(
            type(q) not in (Fraction, int)
            or type(q) is Fraction
            and (
                type(q.numerator) is not int
                or type(q.denominator) is not int
                or q.denominator <= 0
                or math.gcd(q.numerator, q.denominator) != 1
            )
            for query in queries
            for q in query
        ) or not self._prepare(history, agent):
            return NotImplemented
        return tuple(self._integral_prepared(q0, q1) for q0, q1 in queries)

    def _integral_prepared(self, q0, q1):
        """Return (lower, upper) bounds of the integral of (s - q0) * acceleration.

        The integral runs over unwrapped anomaly s from q0 to q1, componentwise for
        the three acceleration components. Outputs: None unless the live segments
        cover [q0, q1].
        """
        if not self.starts[self.head] <= q0 < q1 <= self.ends[-1]:
            return None
        first, last = self._at(q0), self._at(q1)
        if first is None or last is None:
            return None
        lower = tuple(
            b - a - q0 * (d - c)
            for a, b, c, d in zip(first[1], last[1], first[0], last[0])
        )
        upper = tuple(
            b - a - q0 * (d - c)
            for a, b, c, d in zip(first[3], last[3], first[2], last[2])
        )
        return lower, upper
