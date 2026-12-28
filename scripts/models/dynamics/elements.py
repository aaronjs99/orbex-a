"""elements.py: Unpowered orbital motion in modified equinoctial elements.

The elements are the semi-latus rectum ``p`` (m), the eccentricity components ``f`` and
``g``, the inclination components ``h`` and ``k``, and the true longitude ``L`` (rad).
Without oblateness and drag the first five are constant, and only ``L`` moves. A set of
nearby orbits therefore keeps almost the same shape in these elements, while it bends in
Cartesian coordinates. The equations are singular only for an orbit in the x-y plane that
runs against the z axis, and for motion on a line through the centre.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from orbexa.models.dynamics.relative import cross, dot, drag, oblateness


class EquinoctialOrbit:
    """Algebra of the elements, shared by floats, intervals and series.

    Inputs: ``par`` is the dictionary from ``relative.parameters``; ``arithmetic`` supplies
    ``square``, ``sqrt``, ``exp``, ``sin`` and ``cos``, and ``angle(y, x)`` for
    ``from_cartesian``.
    """

    def __init__(self, par, arithmetic):
        """Store the force parameters and the arithmetic."""
        self.par, self.arithmetic = par, arithmetic

    def _axes(self, h, k):
        """Return ``1 + h^2 + k^2`` and the two axes in the orbit plane and its normal."""
        first_square, second_square = map(self.arithmetic.square, (h, k))
        size = 1 + first_square + second_square
        spread, twice = first_square - second_square, 2 * h * k
        first = ((1 + spread) / size, twice / size, -2 * k / size)
        second = (twice / size, (1 - spread) / size, 2 * h / size)
        normal = (2 * k / size, -2 * h / size, (2 - size) / size)
        return size, first, second, normal

    def _motion(self, elements):
        """Return the radius, position, velocity and the terms that the rates share."""
        p, f, g, h, k, longitude = elements
        sine = self.arithmetic.sin(longitude)
        cosine = self.arithmetic.cos(longitude)
        size, first, second, normal = self._axes(h, k)
        w = 1 + f * cosine + g * sine
        radius, speed = p / w, self.arithmetic.sqrt(self.par["mu"] / p)
        outward = tuple(cosine * a + sine * b for a, b in zip(first, second))
        position = tuple(radius * a for a in outward)
        velocity = tuple(
            speed * ((cosine + f) * b - (sine + g) * a) for a, b in zip(first, second)
        )
        along = tuple(cosine * b - sine * a for a, b in zip(first, second))
        return (
            radius,
            position,
            velocity,
            (sine, cosine, size, w),
            (outward, along, normal),
        )

    def to_cartesian(self, elements):
        """Return the position (m) and velocity (m/s) as six components."""
        _, position, velocity, _, _ = self._motion(elements)
        return (*position, *velocity)

    def from_cartesian(self, state):
        """Return the six elements of a position (m) and velocity (m/s)."""
        ar, position, velocity = self.arithmetic, state[:3], state[3:]
        momentum = cross(position, velocity)
        squared = sum(ar.square(v) for v in momentum)
        normal = tuple(v / ar.sqrt(squared) for v in momentum)
        h, k = -normal[1] / (1 + normal[2]), normal[0] / (1 + normal[2])
        _, first, second, _ = self._axes(h, k)
        radius = ar.sqrt(sum(ar.square(v) for v in position))
        eccentricity = tuple(
            a / self.par["mu"] - b / radius
            for a, b in zip(cross(velocity, momentum), position)
        )
        return (
            squared / self.par["mu"],
            dot(eccentricity, first),
            dot(eccentricity, second),
            h,
            k,
            ar.angle(dot(position, second), dot(position, first)),
        )

    def rates(self, elements, sigma):
        """Return the radius, the six time derivatives and the gains of an acceleration.

        Inputs: ``elements`` and the drag parameter ``sigma`` (m^2/kg).
        Outputs: the radius (m), the derivatives (per s), and for each element the nonzero
        factors with which it responds to an outward, along-track and normal acceleration.
        """
        ar, par = self.arithmetic, self.par
        p, f, g, h, k, _ = elements
        radius, position, velocity, terms, axes = self._motion(elements)
        sine, cosine, size, w = terms
        force = tuple(
            a + b
            for a, b in zip(
                oblateness(position, radius, par, ar),
                drag((*position, *velocity), radius, par, ar, sigma),
            )
        )
        outward, along, across = (dot(force, axis) for axis in axes)
        root = ar.sqrt(p / par["mu"])
        tilt = root * (h * sine - k * cosine) / w
        turn = root * size / (2 * w)
        gains = (
            (2 * p * root / w,),
            (root * sine, root * ((w + 1) * cosine + f) / w, -g * tilt),
            (-root * cosine, root * ((w + 1) * sine + g) / w, f * tilt),
            (turn * cosine,),
            (turn * sine,),
            (tilt,),
        )
        rates = (
            gains[0][0] * along,
            dot(gains[1], (outward, along, across)),
            dot(gains[2], (outward, along, across)),
            gains[3][0] * across,
            gains[4][0] * across,
            ar.square(w / p) * ar.sqrt(par["mu"] * p) + tilt * across,
        )
        return radius, rates, gains
