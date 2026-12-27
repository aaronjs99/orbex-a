"""triangulation.py: Proved position boxes from directions measured by several chasers.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from itertools import combinations
from typing import NamedTuple

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.estimation.navigation.boxes import _product, intersect, midpoint
from orbexa.models.dynamics.reference_frame import exact


def _dot(normal, box):
    """Return the exact (min, max) of ``normal . x`` for x in the box."""
    ends = [sorted((n * lo, n * hi)) for n, lo, hi in zip(normal, box.lower, box.upper)]
    return sum(low for low, _ in ends), sum(high for _, high in ends)


def _sum(box, offset):
    """Return the box of a point of one box plus a vector of another."""
    return IntervalBox(
        tuple(a + b for a, b in zip(box.lower, offset.lower)),
        tuple(a + b for a, b in zip(box.upper, offset.upper)),
    )


class Slab(NamedTuple):
    """Space between two parallel planes: ``lower <= normal . p <= upper`` (m)."""

    normal: tuple
    lower: object
    upper: object

    def moved(self, box):
        """Return a slab around p + d for every p in this slab and every d in the box."""
        low, high = _dot(self.normal, box)
        return Slab(self.normal, self.lower + low, self.upper + high)


class Sighting(NamedTuple):
    """Bounds of the distance (pair, m) and of the unit vector (box) to a chaser."""

    distance: tuple
    direction: IntervalBox

    # Relative bound of the rounding errors of a difference, its length and direction.
    ROUNDING = 2.0**-49

    @classmethod
    def expected(cls, vector, distance_error_m, direction_error):
        """Return the bounds that measurements of a vector (m) leave around it.

        They contain the vector also when both errors are zero, because the rounding of
        its length and direction is added.

        Inputs: ``direction_error`` is the error of each component of the unit vector.
        """
        length = float(np.linalg.norm(vector))
        unit = np.asarray(vector) / length
        distance_error_m += cls.ROUNDING * length
        direction_error += cls.ROUNDING
        return cls(
            (
                exact(max(length - distance_error_m, 0.0)),
                exact(length + distance_error_m),
            ),
            IntervalBox(
                *(
                    tuple(map(exact, (unit + error).tolist()))
                    for error in (-direction_error, direction_error)
                )
            ),
        )

    def box(self):
        """Return the box of the vector: its distance times each component."""
        ends = zip(self.direction.lower, self.direction.upper)
        return IntervalBox(*zip(*(_product(self.distance, pair) for pair in ends)))

    def slabs(self):
        """Return three slabs around every vector that the bounds allow.

        The first slab bounds the distance along the line of sight. The other two
        contain the line, and their width is the error of the direction times the
        distance.
        """
        sight = np.array(midpoint(self.direction))
        first = np.cross(sight, np.eye(3)[np.argmin(np.abs(sight))])
        return tuple(
            Slab(normal, *_product(self.distance, _dot(normal, self.direction)))
            for normal in (
                tuple(map(exact, map(float, vector)))
                for vector in (sight, first, np.cross(sight, first))
            )
        )


class PeerLink(NamedTuple):
    """Measured vector from a peer to the chaser that saw it (m)."""

    observer: str
    peer: str
    baseline: IntervalBox

    def seen_from(self, agent):
        """Return the other chaser and the box of the vector from it to ``agent``."""
        if agent == self.observer:
            return self.peer, self.baseline
        return self.observer, IntervalBox(
            tuple(-value for value in self.baseline.upper),
            tuple(-value for value in self.baseline.lower),
        )


class SlabEnclosure:
    """Smallest box that three slabs at a time prove around their intersection."""

    singular = 1e-9

    def __call__(self, boxes, slabs):
        """Return a box around the points that lie in every box and slab, or None.

        For an axis e and any weights w, the slabs with the normals n_i give
        ``e . p = sum_i w_i (n_i . p) + (e - sum_i w_i n_i) . p``, and the boxes bound the
        last term. Floating-point numbers only choose the three slabs and the weights.
        The bounds are exact for every choice and are then rounded outward to floats, so
        that the numbers stay short. None when the bounds prove that no such point exists.
        """
        box, *others = boxes
        for other in others:
            box = intersect(box, other)
            if box is None:
                return None
        axes = tuple(tuple(map(exact, row)) for row in np.eye(3, dtype=int).tolist())
        slabs = (*map(Slab, axes, box.lower, box.upper), *slabs)
        half = np.array([float(slab.upper - slab.lower) / 2 for slab in slabs])
        normals = np.array([[float(n) for n in slab.normal] for slab in slabs])
        triples = np.array(tuple(combinations(range(len(slabs)), 3)))
        matrices = normals[triples]
        regular = np.abs(np.linalg.det(matrices)) > self.singular
        triples, weights = triples[regular], np.linalg.inv(matrices[regular])
        widths = np.einsum("tai,ti->ta", np.abs(weights), half[triples])
        lower, upper = [], []
        for axis, best in enumerate(np.argmin(widths, axis=0)):
            low, high = box.lower[axis], box.upper[axis]
            if widths[best, axis] < half[axis]:
                chosen = [slabs[index] for index in triples[best]]
                bounds = self._combined(
                    axes[axis], chosen, tuple(map(exact, weights[best, axis])), box
                )
                low, high = max(low, bounds[0]), min(high, bounds[1])
                if low > high:
                    return None
            lower.append(low)
            upper.append(high)
        return IntervalBox(*IntervalBox(tuple(lower), tuple(upper)).float_bounds())

    @staticmethod
    def _combined(axis, slabs, weights, box):
        """Return the exact bounds of ``axis . p`` for one weight per slab."""
        rest = tuple(
            a - sum(w * slab.normal[k] for w, slab in zip(weights, slabs))
            for k, a in enumerate(axis)
        )
        low, high = _dot(rest, box)
        for weight, slab in zip(weights, slabs):
            ends = sorted((weight * slab.lower, weight * slab.upper))
            low, high = low + ends[0], high + ends[1]
        return low, high


slab_enclosure = SlabEnclosure()


def locate(agent, known, links):
    """Return a box around a chaser from all that was measured at once, or None.

    A peer at p_j with the vector d from it to the chaser gives p_i = p_j + d. Every box
    and slab around p_j then also holds p_i, moved by the box of d. The errors of the
    peers are added in full, so the result stays valid although several chasers use the
    same measurement.

    Inputs: ``known`` returns the boxes and the slabs around the position of one chaser
    without the ``links``, which are PeerLink values. None when the bounds contradict one
    another.
    """
    boxes, slabs = map(list, known(agent))
    for link in links:
        if agent in (link.observer, link.peer):
            other, baseline = link.seen_from(agent)
            around, sides = known(other)
            boxes += (_sum(box, baseline) for box in around)
            slabs += (slab.moved(baseline) for slab in sides)
    return slab_enclosure(boxes, slabs)
