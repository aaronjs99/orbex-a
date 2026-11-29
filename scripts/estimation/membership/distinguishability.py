"""distinguishability.py: Certified limit on separating drag candidates from an arc.

Two drag parameter pairs are worst-case indistinguishable over an arc when one
admissible measurement record is consistent with both. The same held commands
then follow from that record, so no estimator can guarantee excluding either
pair. The bound here proves that situation from the declared plant and sensors.

Derivation. Let ``e`` be the position difference of one spacecraft flown under
two drag parameters from the same state with the same commands. On the arc the
acceleration field is Lipschitz, ``K_r`` in position and ``K_v`` in velocity,
and the two fields differ by at most ``g``. With ``w`` the integral of
``|e''|`` and ``z`` the integral of ``w``, ``|e| <= z``, ``|e'| <= w`` and
``w' <= K_r z + K_v w + g``. The system is cooperative, so ``z <= g u(t)``
where ``u'' = K_r u + K_v u' + 1`` and ``u(0) = u'(0) = 0``. Target and chaser
contribute linearly, so the relative difference is at most ``g_total u(t)``.

The record measured from the midpoint of the two relative trajectories with
zero noise is admissible for both when half the difference fits inside the
range, bearing and GNSS noise supports. Larger declared supports only widen
the ambiguity, so the relative range term and the range bias are left unused.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from fractions import Fraction

from orbexa.common.intervals import _ARB_LOCK
from orbexa.models.dynamics.relative import NonlinearModelBounds


def _upper(value) -> Fraction:
    """Return the upper end of a ``(lo, hi)`` pair, or the value itself, exactly."""
    if isinstance(value, (tuple, list)):
        value = value[1]
    return Fraction(value) if not isinstance(value, float) else Fraction(repr(value))


def _lower(value) -> Fraction:
    """Return the lower end of a ``(lo, hi)`` pair, or the value itself, exactly."""
    if isinstance(value, (tuple, list)):
        value = value[0]
    return Fraction(value) if not isinstance(value, float) else Fraction(repr(value))


def _float_up(ball) -> float:
    """Return a float that is not below the upper end of an Arb ball."""
    return math.nextafter(float(ball.upper()), math.inf)


def _float_down(ball) -> float:
    """Return a float that is not above the lower end of an Arb ball."""
    return math.nextafter(float(ball.lower()), -math.inf)


@dataclass(frozen=True)
class DragArc:
    """Declared flight arc over which drag candidates are compared.

    Inputs: ``radius_interval_m`` bounds the geocentric radius of both
    spacecraft (m); ``semi_major_axis_upper_m`` bounds the osculating semi-major
    axis (m) and so the speed; ``minimum_range_m`` is a lower bound on the
    chaser-to-target range (m). Raises ValueError for a non-positive or reversed
    value, or a semi-major axis that leaves no bound orbit at the lowest radius.
    """

    radius_interval_m: tuple
    semi_major_axis_upper_m: float
    minimum_range_m: float

    def __post_init__(self):
        """Validate the arc declaration."""
        low, high = self.radius_interval_m
        if not 0 < low <= high:
            raise ValueError("Arc radius interval must be positive and ordered")
        if self.semi_major_axis_upper_m <= low / 2:
            raise ValueError("Semi-major axis bound admits no orbit at the low radius")
        if self.minimum_range_m <= 0:
            raise ValueError("Minimum range must be positive")


@dataclass(frozen=True)
class MeasurementAmbiguity:
    """Noise supports that a common measurement record may use.

    Inputs: ``range_noise_m`` (m) is the range-independent part of the range
    noise half-width; ``bearing_component_noise`` is the half-width of each
    unit-bearing component; ``gnss_position_error_m`` (m) and
    ``gnss_velocity_error_m_s`` (m/s) are the GNSS half-widths. Raises
    ValueError for a non-positive value.
    """

    range_noise_m: float
    bearing_component_noise: float
    gnss_position_error_m: float
    gnss_velocity_error_m_s: float

    def __post_init__(self):
        """Validate the noise supports."""
        if min(asdict(self).values()) <= 0:
            raise ValueError("Measurement noise supports must be positive")

    @classmethod
    def from_profile(cls, profile):
        """Read the four supports from a study sensor profile or its mapping."""
        read = profile.get if isinstance(profile, dict) else profile.__getattribute__
        return cls(
            read("range_noise_m"),
            read("bearing_component_noise"),
            read("gnss_position_error_m"),
            read("gnss_velocity_error_m_s"),
        )

    def position_m(self, minimum_range_m) -> Fraction:
        """Return the largest relative position difference one record can hide, m.

        Half the difference must fit the range noise, the bearing noise at the
        closest range and the GNSS position noise. The bearing condition is
        ``d / (2 R - d / 2) <= beta``, from the chord bound on unit vectors.
        """
        beta = Fraction(repr(self.bearing_component_noise))
        closest = Fraction(repr(float(minimum_range_m)))
        return min(
            2 * Fraction(repr(self.range_noise_m)),
            2 * beta * closest / (1 + beta / 2),
            2 * Fraction(repr(self.gnss_position_error_m)),
        )

    def velocity_m_s(self) -> Fraction:
        """Return the largest velocity difference the GNSS record can hide, m/s."""
        return 2 * Fraction(repr(self.gnss_velocity_error_m_s))


@dataclass(frozen=True)
class DistinguishabilityCertificate:
    """Outcome of one arc comparison.

    ``acceleration_gap_m_s2`` bounds the drag acceleration difference between
    the compared parameters. ``position_divergence_m`` and
    ``velocity_divergence_m_s`` bound the relative trajectory difference after
    ``duration_s``. ``position_ambiguity_m`` and ``velocity_ambiguity_m_s`` are
    what one record can hide. ``indistinguishable`` is True only when both
    divergences are proved inside the ambiguities; False means not proved.
    ``resolvable_gap_m_s2`` is the smallest acceleration difference that the
    bound does not hide after ``duration_s``.
    """

    duration_s: float
    acceleration_gap_m_s2: float
    position_divergence_m: float
    velocity_divergence_m_s: float
    position_ambiguity_m: float
    velocity_ambiguity_m_s: float
    resolvable_gap_m_s2: float
    indistinguishable: bool

    def as_dict(self) -> dict:
        """Return the certificate as a JSON-compatible dictionary."""
        return asdict(self)


class DragDistinguishability:
    """Bound how far drag candidates can separate two relative trajectories.

    Inputs: ``model`` declares the plant and the prior drag intervals;
    ``ambiguity`` declares the noise supports; ``precision_bits`` is the Arb
    working precision. Every returned number is an outward-rounded bound.
    """

    def __init__(
        self,
        model: NonlinearModelBounds,
        ambiguity: MeasurementAmbiguity,
        *,
        precision_bits=128,
    ):
        """Store the declarations. Raises ValueError for fewer than 64 bits."""
        if precision_bits < 64:
            raise ValueError("Distinguishability needs at least 64 bits")
        self.model = model
        self.ambiguity = ambiguity
        self.precision_bits = int(precision_bits)

    @staticmethod
    def _arb():
        """Return the Arb constructor."""
        import flint

        return flint.arb

    @contextmanager
    def _precision(self):
        """Hold the shared Arb lock at the working precision, then restore it."""
        import flint

        with _ARB_LOCK, flint.ctx.workprec(self.precision_bits):
            yield

    @staticmethod
    def _ball(arb, value: Fraction):
        """Return an Arb ball enclosing an exact rational."""
        return arb(value.numerator) / arb(value.denominator)

    def _coefficients(self, arc: DragArc):
        """Return Arb bounds ``(c, K_r, K_v)`` valid on the arc.

        ``c`` (kg/m/s^2) bounds ``rho |v_air|^2 / 2`` so a drag parameter
        difference times ``c`` bounds the acceleration difference. ``K_r``
        (1/s^2) and ``K_v`` (1/s) are Lipschitz bounds of one spacecraft's
        acceleration: central gravity ``2 mu / r^3``, the J2 gradient bound
        ``102 |J2| mu R^2 / r^5``, and the drag terms from the density gradient,
        the air rotation and the airspeed.
        """
        arb = self._arb()
        model, air = self.model, self.model.atmosphere
        ball = self._ball
        low = ball(arb, Fraction(repr(float(arc.radius_interval_m[0]))))
        high = ball(arb, Fraction(repr(float(arc.radius_interval_m[1]))))
        axis_bound = ball(arb, Fraction(repr(float(arc.semi_major_axis_upper_m))))
        mu = ball(arb, _upper(model.mu_m3_s2))
        reference = ball(arb, Fraction(air.reference_radius_m))
        heights = (
            ball(arb, _lower(air.scale_height_m)),
            ball(arb, _upper(air.scale_height_m)),
        )
        density = ball(arb, _upper(air.rho0_kg_m3)) * max(
            (((reference - low) / height).exp() for height in heights),
            key=lambda value: value.upper(),
        )
        rotation = sum(
            ball(arb, max(abs(_lower(v)), abs(_upper(v)))) ** 2
            for v in air.rotation_rad_s
        ).sqrt()
        wind = sum(
            ball(arb, max(abs(_lower(v)), abs(_upper(v)))) ** 2 for v in air.wind_m_s
        ).sqrt()
        airspeed = (mu * (2 / low - 1 / axis_bound)).sqrt() + rotation * high + wind
        sigma = ball(arb, max(_upper(model.sigma_target), _upper(model.sigma_chaser)))
        pressure = density * airspeed**2 / 2
        gravity = 2 * mu / low**3 + (
            102
            * ball(arb, max(abs(_lower(model.j2)), abs(_upper(model.j2))))
            * mu
            * ball(arb, Fraction(model.gravity_reference_radius_m)) ** 2
            / low**5
        )
        position_gain = gravity + sigma * (
            pressure / heights[0] + density * airspeed * rotation
        )
        velocity_gain = sigma * density * airspeed
        return pressure, position_gain, velocity_gain

    def _response(self, arc: DragArc, duration_s):
        """Return Arb bounds ``(u, u')`` of the unit-gap comparison solution.

        ``u`` (s^2) and ``u'`` (s) solve ``u'' = K_r u + K_v u' + 1`` from rest:
        with ``s = sqrt(K_v^2 + 4 K_r)`` and roots ``p, m = (K_v +- s) / 2``,
        ``u = ((p e^{m t} - m e^{p t}) / s - 1) / K_r`` and
        ``u' = (e^{p t} - e^{m t}) / s``.
        """
        arb = self._arb()
        _, position_gain, velocity_gain = self._coefficients(arc)
        time = self._ball(arb, Fraction(repr(float(duration_s))))
        spread = (velocity_gain**2 + 4 * position_gain).sqrt()
        plus, minus = (velocity_gain + spread) / 2, (velocity_gain - spread) / 2
        grow, decay = (plus * time).exp(), (minus * time).exp()
        return (
            ((plus * decay - minus * grow) / spread - 1) / position_gain,
            (grow - decay) / spread,
        )

    def acceleration_gap(self, arc: DragArc, first=None, second=None) -> float:
        """Return an upper bound on the relative drag acceleration difference, m/s^2.

        Inputs: ``first`` and ``second`` are ``(sigma_target, sigma_chaser)``
        points in m^2/kg. With both omitted the gap spans the whole prior of
        the model, which is the largest difference any two candidates can have.
        """
        if first is None and second is None:
            spread = sum(
                _upper(interval) - _lower(interval)
                for interval in (self.model.sigma_target, self.model.sigma_chaser)
            )
        elif first is None or second is None:
            raise ValueError("Give both drag points or neither")
        else:
            spread = sum(
                abs(Fraction(repr(float(a))) - Fraction(repr(float(b))))
                for a, b in zip(first, second)
            )
        with self._precision():
            return _float_up(
                self._coefficients(arc)[0] * self._ball(self._arb(), spread)
            )

    def certificate(
        self, arc: DragArc, duration_s, first=None, second=None
    ) -> DistinguishabilityCertificate:
        """Compare two drag points, or the whole prior, over ``duration_s`` seconds.

        Outputs: a ``DistinguishabilityCertificate``. Raises ValueError for a
        duration that is not positive.
        """
        if not duration_s > 0:
            raise ValueError("Arc duration must be positive")
        hidden_position = self.ambiguity.position_m(arc.minimum_range_m)
        hidden_velocity = self.ambiguity.velocity_m_s()
        with self._precision():
            arb, ball = self._arb(), self._ball
            gap = arb(self.acceleration_gap(arc, first, second))
            position, velocity = self._response(arc, duration_s)
            proved = bool(
                gap * position <= ball(arb, hidden_position)
                and gap * velocity <= ball(arb, hidden_velocity)
            )
            resolvable = _float_down(
                min(
                    ball(arb, hidden_position) / position,
                    ball(arb, hidden_velocity) / velocity,
                    key=lambda value: value.lower(),
                )
            )
            return DistinguishabilityCertificate(
                float(duration_s),
                float(gap.upper()),
                _float_up(gap * position),
                _float_up(gap * velocity),
                float(hidden_position),
                float(hidden_velocity),
                resolvable,
                proved,
            )

    def horizon_s(
        self, arc: DragArc, first=None, second=None, *, limit_s=86400.0, steps=48
    ) -> float:
        """Return a duration (s) up to which indistinguishability is proved.

        Bisection keeps the largest duration whose certificate is proved, so no
        estimator can guarantee separating the compared parameters from a
        shorter arc. Returns ``limit_s`` when the proof holds at the limit and
        0.0 when it fails for every positive trial duration.
        """
        if self.certificate(arc, limit_s, first, second).indistinguishable:
            return float(limit_s)
        proved, refused = 0.0, float(limit_s)
        for _ in range(steps):
            trial = (proved + refused) / 2
            if self.certificate(arc, trial, first, second).indistinguishable:
                proved = trial
            else:
                refused = trial
        return proved
