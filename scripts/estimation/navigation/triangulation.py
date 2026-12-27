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


class Slab(NamedTuple):
    """Space between two parallel planes: ``lower <= normal . p <= upper`` (m)."""

    normal: tuple
    lower: object
    upper: object

    def moved(self, box):
        """Return a slab around p + d for every p in this slab and every d in the box."""
        low, high = _dot(self.normal, box)
        return Slab(self.normal, self.lower + low, self.upper + high)


def sight_slabs(distance, direction):
    """Return three slabs around every point r u.

    Inputs: ``distance`` is the pair of bounds of r (m) and ``direction`` the box of the
    vector u. The first slab bounds the distance along the line of sight. The other two
    contain the line, and their width is the error of the direction times the distance.
    """
    sight = np.array(midpoint(direction))
    first = np.cross(sight, np.eye(3)[np.argmin(np.abs(sight))])
    return tuple(
        Slab(normal, *_product(distance, _dot(normal, direction)))
        for normal in (
            tuple(map(exact, map(float, vector)))
            for vector in (sight, first, np.cross(sight, first))
        )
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
