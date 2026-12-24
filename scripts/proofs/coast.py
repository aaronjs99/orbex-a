"""coast.py: Proved motion of an unpowered orbit and its sensitivity to start and drag.

The state is position (m), velocity (m/s) and one constant drag parameter (m^2/kg). A
start box and a drag range are carried through a coast. At each output time the proof
encloses the state of every admitted motion and the derivative of that state with respect
to the start and the drag parameter.

Each step uses the Taylor polynomial of the motion with a proved remainder. The numerical
sensitivity ``F_k`` is the coordinate frame of the set: a state is ``x_k + F_k r``, with
the start box as ``|r| <= 1``. In these coordinates one step is ``r -> (I + R_k) r + d_k``.
``R_k`` holds only the variation of the sensitivity over the set, so the error grows with
the sum of the ``R_k`` and not with the natural spreading of the orbits.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from orbexa.common.intervals import _ARB_LOCK, _Arithmetic
from orbexa.models.dynamics.relative import drag, gravity, parameters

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

    def __pow__(self, exponent):
        """Return a positive integer power."""
        result = self
        for _ in range(exponent - 1):
            result = result * self
        return result

    def sqrt(self):
        """Return the square root.

        The recurrence keeps the first terms tight. The library forms the root as the
        series times its reciprocal root, which triples the radius of a wide ball.
        """
        import flint

        terms = self.value.coeffs()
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


class _JetArithmetic:
    """The elementary functions that the shared force model needs, for jets."""

    square = staticmethod(lambda value: value * value)
    sqrt = staticmethod(lambda value: value.sqrt())
    exp = staticmethod(lambda value: value.exp())


@dataclass(frozen=True)
class CoastSample:
    """Proved set at one output time, in the coordinates of its frame.

    Every admitted state is ``center + frame (M r + e)`` with ``r`` the start coordinates,
    ``|r| <= 1``, ``|M - I| <= spread`` and ``|e| <= offset`` componentwise. For two
    motions, ``e`` splits into one common part and a part of at most ``forced`` each. All
    arrays hold binary64 values; the bounds are rounded up.
    """

    time_s: float
    center: np.ndarray
    frame: np.ndarray
    spread: np.ndarray
    offset: np.ndarray
    forced: np.ndarray


class CoastSensitivityProof:
    """Validated Taylor integrator of a coast and of its derivatives.

    Inputs: ``model`` is a ``NonlinearModelBounds``; its gravity and atmosphere apply, and
    its drag intervals are not used. ``disturbance_m_s2`` bounds the norm of any further
    acceleration, which may vary with time. ``order`` is the Taylor order and
    ``precision_bits`` the Arb precision.
    """

    def __init__(self, model, *, disturbance_m_s2=0.0, order=9, precision_bits=128):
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

    def _field(self, jets):
        """Return the time derivative of the seven jets.

        Raises ValueError when the radius can leave the domain of the model.
        """
        ar = _JetArithmetic
        radius = ar.sqrt(sum(value * value for value in jets[:3]))
        start = radius.value[0]
        if not (start >= self._domain[0] and start <= self._domain[1]):
            raise ValueError("The coast leaves the radius domain of the declared model")
        pull = gravity(jets[:3], radius, self._par, ar)
        brake = drag(jets[:6], radius, self._par, ar, jets[6])
        return (*jets[3:6], *(a + b for a, b in zip(pull, brake)), jets[6] * 0)

    def _taylor(self, state, jacobian, terms):
        """Return the solution series of the state and derivative with ``terms`` terms.

        Inputs: seven balls and seven rows of seven balls at the start of the step.
        """
        import flint

        series = flint.arb_series
        with self._series(terms):
            start = tuple(
                _Jet(series([v]), tuple(series([p]) for p in row))
                for v, row in zip(state, jacobian)
            )
            jets = start
            for _ in range(terms - 1):
                jets = tuple(
                    _Jet(
                        s.value + f.value.integral(),
                        tuple(a + b.integral() for a, b in zip(s.partials, f.partials)),
                    )
                    for s, f in zip(start, self._field(jets))
                )
            return jets

    def _rough(self, state, identity, step):
        """Return balls that contain the state and derivative during a whole step.

        The candidate is accepted when the integral map sends it into its interior.
        Raises ValueError when no candidate is accepted.
        """
        import flint

        span = step * flint.arb(0.5, 0.5)
        push = flint.arb(0, self.disturbance_m_s2)
        initial = [*state, *(v for row in identity for v in row)]
        wide = initial
        for _ in range(12):
            rows = [wide[SIZE * (i + 1) : SIZE * (i + 2)] for i in range(SIZE)]
            with self._series(1):
                jets = self._field(
                    tuple(
                        _Jet(
                            flint.arb_series([v]),
                            tuple(flint.arb_series([p]) for p in row),
                        )
                        for v, row in zip(wide[:SIZE], rows)
                    )
                )
            rate = [jet.value[0] for jet in jets]
            rate[3:6] = [v + push for v in rate[3:6]]
            rate += [p[0] for jet in jets for p in jet.partials]
            image = [v + span * f for v, f in zip(initial, rate)]
            if all(w.contains_interior(v) for w, v in zip(wide, image)):
                return image[:SIZE], [
                    image[SIZE * (i + 1) : SIZE * (i + 2)] for i in range(SIZE)
                ]
            wide = [
                v + flint.arb(0, (v.rad() / 20).upper()) + flint.arb(0, 1e-30)
                for v in image
            ]
        raise ValueError("No enclosure of the coast was found for one step")

    def _step(self, state, step):
        """Return the endpoint, its derivative and the disturbance effect of one step.

        Inputs: ``state`` holds seven balls and ``step`` is a ball (s).
        Outputs: seven balls without disturbance, seven rows of derivatives, and seven
        upper bounds on the change that the disturbance causes.
        """
        import flint

        zero, one = flint.arb(0), flint.arb(1)
        identity = [[one if i == j else zero for j in range(SIZE)] for i in range(SIZE)]
        wide, wide_rows = self._rough(state, identity, step)
        near = self._taylor(state, identity, self.order)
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
            (sum(abs(v) for v in row[3:6]) * step * self.disturbance_m_s2).upper()
            for row in wide_rows
        ]
        return endpoint, rows, change

    def __call__(self, start, half_widths, drag_range_m2_kg, times_s):
        """Return the ``CoastSample`` tuple of one coast, the start included.

        Inputs: ``start`` is the centre of the start box, position (m) and velocity (m/s)
        in inertial axes; ``half_widths`` are its six half-widths; ``drag_range_m2_kg`` is
        the pair of drag parameters; ``times_s`` are the increasing output times (s), the
        first at the start. Each pair of neighbours is one step, about 20 s at most.
        Raises ValueError when an input is invalid or a step cannot be proved.
        """
        import flint

        low, high = map(float, drag_range_m2_kg)
        times = np.asarray(times_s, dtype=float)
        center = np.r_[np.asarray(start, dtype=float), (low + high) / 2]
        widths = np.r_[np.asarray(half_widths, dtype=float), (high - low) / 2]
        widths[-1] = np.nextafter(widths[-1] * (1 + 1e-15), np.inf)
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
            self._par = parameters(self.model, ar)
            self._domain = tuple(map(ar.scalar, self.model.radius_domain_m))
            identity = flint.arb_mat(SIZE, SIZE, np.eye(SIZE).ravel().tolist())
            frame = np.diag(widths)
            # The product of the (I + R_k), and the accumulated d_k.
            product = identity
            offset = flint.arb_mat(SIZE, 1)
            forced = flint.arb_mat(SIZE, 1)
            samples = [self._sample(times[0], center, frame, product, offset, forced)]
            for first, last in pairwise(times):
                step = flint.arb(float(last)) - flint.arb(float(first))
                exact_frame = flint.arb_mat(SIZE, SIZE, frame.ravel().tolist())
                unit = flint.arb_mat(SIZE, 1, [flint.arb(0, 1)] * SIZE)
                spread = exact_frame * (product * unit + offset)
                point = [flint.arb(float(v)) for v in center]
                box = [v + spread[i, 0] for i, v in enumerate(point)]
                _, rows, change = self._step(box, step)
                moved, _, _ = self._step(point, step)
                carried = flint.arb_mat(rows) * exact_frame
                center = np.array([float(v.mid()) for v in moved])
                frame = np.array(
                    [
                        [float(carried[i, j].mid()) for j in range(SIZE)]
                        for i in range(SIZE)
                    ]
                )
                inverse = flint.arb_mat(SIZE, SIZE, frame.ravel().tolist()).inv()
                advance = inverse * carried
                defect = inverse * flint.arb_mat(
                    SIZE, 1, [v - float(c) for v, c in zip(moved, center)]
                )
                push = inverse * flint.arb_mat(
                    SIZE, 1, [flint.arb(0, v) for v in change]
                )
                product = advance * product
                forced = advance * forced + push
                offset = advance * offset + defect + push
                samples.append(
                    self._sample(float(last), center, frame, product, offset, forced)
                )
        return tuple(samples)

    @staticmethod
    def _sample(time_s, center, frame, product, offset, forced):
        """Return one output with its Arb bounds rounded up to binary64."""

        def upper(value):
            """Return a binary64 upper bound on the size of a ball."""
            return float(np.nextafter(float(abs(value).upper()), np.inf))

        return CoastSample(
            time_s,
            center,
            frame,
            np.array(
                [
                    [upper(product[i, j] - int(i == j)) for j in range(SIZE)]
                    for i in range(SIZE)
                ]
            ),
            np.array([upper(offset[i, 0]) for i in range(SIZE)]),
            np.array([upper(forced[i, 0]) for i in range(SIZE)]),
        )
