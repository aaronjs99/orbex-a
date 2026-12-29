"""coast.py: Proved motion of an unpowered orbit and its sensitivity to start and drag.

The state is position (m), velocity (m/s) and one constant drag parameter (m^2/kg). A
start box and a drag range are carried through a coast. At each output time the proof
encloses the state of every admitted motion and the derivative of that state with respect
to the start and the drag parameter.

The proof works in orbital elements (``models/dynamics/elements.py``), where nearby orbits
hardly bend. Each step uses the Taylor polynomial of the motion with a proved remainder.
The derivative is ``F_k + Q_k S_k``: ``F_k`` is the numerical sensitivity, and ``S_k`` is a
small interval matrix in the basis ``Q_k``. A new orthogonal basis for every step follows
the shear of the orbits, so the error does not grow with their natural spreading.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from contextlib import contextmanager
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from orbexa.common.intervals import _ARB_LOCK, _Arithmetic
from orbexa.models.dynamics.elements import EquinoctialOrbit
from orbexa.models.dynamics.relative import parameters

SIZE = 7


class _Jet:
    """A truncated time series with its partial derivatives, as Arb series."""

    __slots__ = ("partials", "value")

    def __init__(self, value, partials):
        """Store the series and the tuple of its partial series."""
        self.value, self.partials = value, partials

    def _chain(self, value, slope):
        """Return the jet of a function with this value and derivative series."""
        return _Jet(value, tuple(slope * p for p in self.partials))

    def __add__(self, other):
        """Return the sum with a jet or a constant."""
        if isinstance(other, _Jet):
            return _Jet(
                self.value + other.value,
                tuple(a + b for a, b in zip(self.partials, other.partials)),
            )
        return _Jet(self.value + other, self.partials)

    __radd__ = __add__

    def __neg__(self):
        """Return the negated jet."""
        return _Jet(-self.value, tuple(-p for p in self.partials))

    def __sub__(self, other):
        """Return the difference with a jet or a constant."""
        return self + (-other)

    def __rsub__(self, other):
        """Return a constant minus this jet."""
        return -self + other

    def __mul__(self, other):
        """Return the product with a jet or a constant."""
        if isinstance(other, _Jet):
            return _Jet(
                self.value * other.value,
                tuple(
                    a * other.value + self.value * b
                    for a, b in zip(self.partials, other.partials)
                ),
            )
        return _Jet(self.value * other, tuple(p * other for p in self.partials))

    __rmul__ = __mul__

    def inverse(self):
        """Return the reciprocal."""
        value = self.value.inv()
        return self._chain(value, -(value * value))

    def __truediv__(self, other):
        """Return the quotient by a jet or a constant."""
        if isinstance(other, _Jet):
            return self * other.inverse()
        return _Jet(self.value / other, tuple(p / other for p in self.partials))

    def __rtruediv__(self, other):
        """Return a constant divided by this jet."""
        return self.inverse() * other

    def __pow__(self, exponent):
        """Return a positive integer power."""
        result = self
        for _ in range(exponent - 1):
            result = result * self
        return result

    def sqrt(self):
        """Return the square root, or raise ValueError for a series that is zero.

        The recurrence keeps the first terms tight. The library forms the root as the
        series times its reciprocal root, which triples the radius of a wide ball.
        """
        import flint

        terms = self.value.coeffs()
        if not terms:
            raise ValueError("The root of zero has no derivative")
        root = [terms[0].sqrt()]
        for index in range(1, min(flint.ctx.cap, self.value.prec)):
            known = sum(root[i] * root[index - i] for i in range(1, index))
            term = terms[index] if index < len(terms) else 0
            root.append((term - known) / (2 * root[0]))
        value = flint.arb_series(root)
        return self._chain(value, (2 * value).inv())

    def exp(self):
        """Return the exponential."""
        value = self.value.exp()
        return self._chain(value, value)

    def sin(self):
        """Return the sine."""
        return self._chain(self.value.sin(), self.value.cos())

    def cos(self):
        """Return the cosine."""
        return self._chain(self.value.cos(), -self.value.sin())


class _JetArithmetic:
    """The elementary functions that the orbit equations need, for jets."""

    square = staticmethod(lambda value: value * value)
    sqrt = staticmethod(lambda value: value.sqrt())
    exp = staticmethod(lambda value: value.exp())
    sin = staticmethod(lambda value: value.sin())
    cos = staticmethod(lambda value: value.cos())

    @staticmethod
    def angle(y, x):
        """Return the angle (rad) of the point (x, y) for jets without time terms.

        Raises ValueError when the point may lie on the far side of the origin.
        """
        import flint

        a, b = y.value[0], x.value[0]
        middle = flint.arb(math.atan2(float(a.mid()), float(b.mid())))
        ahead = b * middle.cos() + a * middle.sin()
        if not ahead > 0:
            raise ValueError("The start box leaves the direction of the orbit open")
        aside = a * middle.cos() - b * middle.sin()
        size = b * b + a * a
        return _Jet(
            flint.arb_series([middle + flint.arb.atan2(aside, ahead)]),
            tuple(
                flint.arb_series([(b * p[0] - a * q[0]) / size])
                for p, q in zip(y.partials, x.partials)
            ),
        )


@dataclass(frozen=True)
class CoastSample:
    """Proved set at one output time.

    Every admitted state is ``center + frame r + basis (M r + e)`` with ``r`` the start
    coordinates, ``|r| <= 1``, ``|M| <= spread`` and ``|e| <= offset`` componentwise. The
    difference of two motions is ``frame d + basis (M d + e)``, where ``d`` is the
    difference of their start coordinates and ``|e| <= 2 forced``. All arrays hold binary64
    values; the bounds are rounded up.
    """

    time_s: float
    center: np.ndarray
    frame: np.ndarray
    basis: np.ndarray
    spread: np.ndarray
    offset: np.ndarray
    forced: np.ndarray


class _SensitivitySet:
    """A set of states and of derivatives with respect to the start coordinates.

    The state is ``center + frame r + basis (M r + e)`` with ``M`` in the interval matrix
    ``spread`` and ``e`` in the interval vector ``offset``. ``forced`` is the part of
    ``offset`` that comes from the unmodelled acceleration. ``center``, ``frame`` and
    ``basis`` are binary64 arrays.
    """

    def __init__(self, center, frame, basis, spread, offset, forced):
        """Store the parts."""
        self.center, self.frame, self.basis = center, frame, basis
        self.spread, self.offset, self.forced = spread, offset, forced

    @staticmethod
    def exact(array):
        """Return a binary64 matrix as an Arb matrix."""
        import flint

        return flint.arb_mat([[flint.arb(float(v)) for v in row] for row in array])

    @staticmethod
    def middle(matrix):
        """Return the midpoints of an Arb matrix as a binary64 array."""
        return np.array([[float(v.mid()) for v in row] for row in matrix.tolist()])

    def point(self):
        """Return the centre as exact balls."""
        import flint

        return [flint.arb(float(v)) for v in self.center]

    def box(self):
        """Return seven balls that contain the centre and every state of the set."""
        import flint

        unit = flint.arb_mat(SIZE, 1, [flint.arb(0, 1)] * SIZE)
        reach = self.exact(self.frame) * unit + self.exact(self.basis) * (
            self.spread * unit + self.offset
        )
        return [v + reach[i, 0].union(0) for i, v in enumerate(self.point())]

    def extent(self):
        """Return binary64 bounds on ``M r + e``."""
        return [
            float((sum(abs(v) for v in row) + abs(e[0])).upper())
            for row, e in zip(self.spread.tolist(), self.offset.tolist())
        ]

    def image(self, moved, derivative, change, choose_basis):
        """Return the set after a map.

        Inputs: ``moved`` encloses the image of the centre and ``derivative`` the
        derivative of the map over the set; ``change`` bounds what the unmodelled
        acceleration adds; ``choose_basis`` returns the new basis for the midpoint of the
        image of the present one. Raises ValueError when the image is not finite.
        """
        import flint

        carried = derivative * self.exact(self.frame)
        turned = derivative * self.exact(self.basis)
        center = np.array([float(v.mid()) for v in moved])
        frame, basis = self.middle(carried), self.middle(turned)
        if not all(np.all(np.isfinite(v)) for v in (center, frame, basis)):
            raise ValueError("The coast has no finite enclosure")
        basis = choose_basis(basis)
        inverse = self.exact(basis).inv()
        turn = inverse * turned
        push = inverse * flint.arb_mat([[flint.arb(0, v)] for v in change])
        defect = flint.arb_mat([[v - float(c)] for v, c in zip(moved, center)])
        return _SensitivitySet(
            center,
            frame,
            basis,
            inverse * (carried - self.exact(frame)) + turn * self.spread,
            turn * self.offset + inverse * defect + push,
            turn * self.forced + push,
        )

    def sample(self, time_s):
        """Return the set as a ``CoastSample`` with its bounds rounded up to binary64."""

        def upper(matrix):
            """Return binary64 upper bounds on the size of every ball."""
            return np.array(
                [
                    [float(np.nextafter(float(abs(v).upper()), np.inf)) for v in row]
                    for row in matrix.tolist()
                ]
            )

        return CoastSample(
            time_s,
            self.center,
            self.frame,
            self.basis,
            upper(self.spread),
            upper(self.offset)[:, 0],
            upper(self.forced)[:, 0],
        )


class CoastSensitivityProof:
    """Validated Taylor integrator of a coast and of its derivatives.

    Inputs: ``model`` is a ``NonlinearModelBounds``; its gravity and atmosphere apply, and
    its drag intervals are not used. ``disturbance_m_s2`` bounds the norm of any further
    acceleration, which may vary with time. ``order`` is the Taylor order and
    ``precision_bits`` the Arb precision.
    """

    def __init__(self, model, *, disturbance_m_s2=0.0, order=7, precision_bits=128):
        """Store the declarations; raise ValueError for a negative or empty one."""
        if disturbance_m_s2 < 0 or order < 2 or precision_bits < 64:
            raise ValueError("A coast proof needs a valid bound, order and precision")
        self.model, self.order = model, int(order)
        self.disturbance_m_s2 = float(disturbance_m_s2)
        self.precision_bits = int(precision_bits)

    @contextmanager
    def _series(self, terms):
        """Limit Arb series to a number of terms, then restore the limit."""
        import flint

        previous, flint.ctx.cap = flint.ctx.cap, terms
        try:
            yield
        finally:
            flint.ctx.cap = previous

    @staticmethod
    def _jets(state, rows):
        """Return seven jets without time terms from balls and rows of balls."""
        import flint

        series = flint.arb_series
        return tuple(
            _Jet(series([v]), tuple(series([p]) for p in row))
            for v, row in zip(state, rows)
        )

    @staticmethod
    def _identity():
        """Return the rows of the exact identity."""
        import flint

        return [[flint.arb(int(i == j)) for j in range(SIZE)] for i in range(SIZE)]

    def _field(self, jets):
        """Return the time derivative of the seven jets and the gains of a push.

        Raises ValueError when the radius can leave the domain of the model.
        """
        radius, rates, gains = self._orbit.rates(jets[:6], jets[6])
        start = radius.value[0]
        if not (start >= self._domain[0] and start <= self._domain[1]):
            raise ValueError("The coast leaves the radius domain of the declared model")
        return (*rates, jets[6] * 0), gains

    def _taylor(self, state, rows, terms):
        """Return the solution series of the state and derivative with ``terms`` terms.

        Inputs: seven balls and seven rows of balls at the start of the step. Every pass
        over the motion proves one more term.
        """
        with self._series(terms):
            jets = start = self._jets(state, rows)
        for count in range(1, terms):
            with self._series(count):
                field = self._field(jets)[0]
            with self._series(count + 1):
                jets = tuple(
                    _Jet(
                        s.value + f.value.integral(),
                        tuple(a + b.integral() for a, b in zip(s.partials, f.partials)),
                    )
                    for s, f in zip(start, field)
                )
        return jets

    def _rough(self, state, start_rows, step):
        """Return balls for the state and derivative during a whole step, and the pushes.

        Inputs: seven balls and seven rows of balls at the start, and the step (s).
        The candidate is accepted when the integral map sends it into its interior. A push
        bounds the rate at which the unmodelled acceleration moves one element.
        Raises ValueError when no candidate is accepted.
        """
        import flint

        span = step * flint.arb(0.5, 0.5)
        size = len(start_rows[0])
        initial = [*state, *(v for row in start_rows for v in row)]
        wide = initial
        for _ in range(12):
            rows = [wide[SIZE + size * i :][:size] for i in range(SIZE)]
            with self._series(1):
                jets, gains = self._field(self._jets(wide[:SIZE], rows))
            pushes = [
                sum(abs(g.value[0]).upper() ** 2 for g in row).sqrt()
                * self.disturbance_m_s2
                for row in gains
            ] + [flint.arb(0)]
            rate = [j.value[0] + flint.arb(0, v) for j, v in zip(jets, pushes)]
            rate += [p[0] for jet in jets for p in jet.partials]
            image = [v + span * f for v, f in zip(initial, rate)]
            if all(w.contains_interior(v) for w, v in zip(wide, image)):
                rows = [image[SIZE + size * i :][:size] for i in range(SIZE)]
                return image[:SIZE], rows, pushes
            wide = [
                v + flint.arb(0, (v.rad() / 20).upper()) + flint.arb(0, 1e-30)
                for v in image
            ]
        raise ValueError("No enclosure of the coast was found for one step")

    def _step(self, state, rows, step):
        """Return the endpoint, its derivative and the disturbance effect of one step.

        Inputs: ``state`` holds seven balls, ``rows`` the identity and ``step`` is a ball
        (s). With empty rows only the endpoint is computed, which is much faster.
        Outputs: seven balls without disturbance, seven rows of derivatives, and seven
        upper bounds on the change that the disturbance causes.
        """
        wide, wide_rows, pushes = self._rough(state, rows, step)
        near = self._taylor(state, rows, self.order)
        far = self._taylor(wide, wide_rows, self.order + 1)
        power = step**self.order

        def total(series, tail):
            """Return the polynomial at the step end plus its remainder."""
            value = tail[self.order] * power
            for index in reversed(range(self.order)):
                value += series[index] * step**index
            return value

        endpoint = [total(a.value, b.value) for a, b in zip(near, far)]
        rows = [
            [total(p, q) for p, q in zip(a.partials, b.partials)]
            for a, b in zip(near, far)
        ]
        # A push at time s acts through the derivative from s to the step end.
        change = [
            (sum(abs(v) * p for v, p in zip(row, pushes)) * step).upper()
            for row in wide_rows
        ]
        return endpoint, rows, change

    def _map(self, function, state):
        """Return the image of seven balls and the derivative of a map without time.

        Inputs: ``function`` maps six jets to six jets; the drag parameter is kept.
        """
        import flint

        with self._series(1):
            jets = self._jets(state, self._identity())
            jets = (*function(jets[:6]), jets[6])
        return (
            [jet.value[0] for jet in jets],
            flint.arb_mat([[p[0] for p in jet.partials] for jet in jets]),
        )

    def _output(self, states, time_s):
        """Return the ``CoastSample`` of a set of elements in Cartesian coordinates."""
        convert = self._orbit.to_cartesian
        moved, _ = self._map(convert, states.point())
        _, derivative = self._map(convert, states.box())
        return states.image(moved, derivative, [0] * SIZE, lambda basis: basis).sample(
            time_s
        )

    @staticmethod
    def _follow(states, scale):
        """Return the rule for the basis after a step of a set of elements.

        The images of the present directions are made orthogonal, the longest first.
        ``scale`` holds the unit of every element.
        """

        def rule(basis):
            """Return the new basis for the image ``basis`` of the present one."""
            image = (basis / scale[:, None])[:6, :6]
            size = np.linalg.norm(image, axis=0) * states.extent()[:6]
            order = np.argsort(-size, kind="stable")
            result = np.eye(SIZE)
            result[:6, :6] = np.linalg.qr(image[:, order])[0]
            return result * scale[:, None]

        return rule

    def __call__(self, start, half_widths, drag_range_m2_kg, times_s, *, partial=False):
        """Return the ``CoastSample`` tuple of one coast, the start included.

        Inputs: ``start`` is the centre of the start box, position (m) and velocity (m/s)
        in inertial axes; ``half_widths`` are its six half-widths; ``drag_range_m2_kg`` is
        the pair of drag parameters; ``times_s`` are the increasing output times (s), the
        first at the start. Each pair of neighbours is one step. With the default order,
        steps of 60 s in a low orbit cost the difference of two motions almost nothing. They
        add up to about 1 m per orbit to ``offset``, and steps of 20 s add less than 1 mm.
        With ``partial`` the coast ends before the first step that cannot be proved, unless
        that is the first one.
        Raises ValueError when an input is invalid or a step cannot be proved.
        """
        import flint

        low, high = map(float, drag_range_m2_kg)
        times = np.asarray(times_s, dtype=float)
        center = np.r_[np.asarray(start, dtype=float), (low + high) / 2]
        reach = np.nextafter(max(center[-1] - low, high - center[-1]), np.inf)
        widths = np.r_[np.asarray(half_widths, dtype=float), reach]
        if (
            center.shape != (SIZE,)
            or widths.shape != (SIZE,)
            or not np.all(np.isfinite(np.r_[center, widths, times]))
            or np.any(np.diff(times) <= 0)
            or len(times) < 2
            or np.any(widths <= 0)
            or low < 0
        ):
            raise ValueError("A coast needs a finite start box, drag range and times")
        with _ARB_LOCK, flint.ctx.workprec(self.precision_bits):
            ar = _Arithmetic(flint)
            self._orbit = EquinoctialOrbit(parameters(self.model, ar), _JetArithmetic)
            self._domain = tuple(map(ar.scalar, self.model.radius_domain_m))
            zeros = flint.arb_mat(SIZE, 1)
            states = _SensitivitySet(
                center,
                np.diag(widths),
                np.eye(SIZE),
                flint.arb_mat(SIZE, SIZE),
                zeros,
                zeros,
            )
            convert = self._orbit.from_cartesian
            moved, _ = self._map(convert, states.point())
            _, derivative = self._map(convert, states.box())
            scale = np.array([float(moved[0].mid()), *[1.0] * 6])
            states = states.image(
                moved, derivative, [0] * SIZE, lambda basis: np.diag(scale)
            )
            samples = [self._output(states, float(times[0]))]
            identity, no_rows = self._identity(), [()] * SIZE
            for first, last in pairwise(times):
                step = flint.arb(float(last)) - flint.arb(float(first))
                try:
                    _, rows, change = self._step(states.box(), identity, step)
                    moved, _, _ = self._step(states.point(), no_rows, step)
                    states = states.image(
                        moved, flint.arb_mat(rows), change, self._follow(states, scale)
                    )
                    samples.append(self._output(states, float(last)))
                except ValueError:
                    if partial and len(samples) > 1:
                        break
                    raise
        return tuple(samples)
