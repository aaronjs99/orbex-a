"""nuisance.py: Certified drag ambiguity when actuator bias may hide the difference.

The bound of ``distinguishability.py`` gives both drag candidates the same applied
input. The declared actuator prior allows more: the applied input is any vector within
a bias bound ``b`` of the command. This module credits that freedom for a bias that is
constant for a persistence time and may then change.

Derivation. Scenario 1 flies the target and the chasers with drag parameters
``(s_t, s_c)`` and no bias. Scenario 2 has ``(s_t', s_c')``, the same initial states
and the same commands. Let ``w(t)`` be the difference of relative drag acceleration
caused by the two parameter pairs along scenario 1. Its norm is at most
``g = c (|s_c' - s_c| + |s_t' - s_t|)``. In every persistence interval, scenario 2 has
the constant bias that cancels ``w`` at its middle, which the prior admits when
``g <= b``. Then:

- the target moves by ``|d| <= g_t u(t)``, ``|d'| <= g_t u'(t)`` with
  ``g_t = c |s_t' - s_t|``, and every chaser moves with it;
- the relative trajectory of a chaser changes by ``|e| <= R(t) u(t)`` and
  ``|e'| <= R(t) u'(t)``. ``R`` adds the change of ``w`` within half an interval, seen in
  the rotating command frame, the gravity curvature ``L |d| rho`` over the range
  ``rho``, and the drag change ``2 (K_d |d| + K_v |d'|)`` that the shift causes.

``u`` is the comparison solution of ``distinguishability.py``. Range and bearing see
only ``e``. GNSS sees ``d + e``. The same shift ``d`` serves every chaser, so more
chasers do not remove the ambiguity. When both fit one half-width of the declared noise,
the noise-free record of scenario 1 is admissible for every parameter pair of the prior
at once, so the whole prior survives that record.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

from orbexa.estimation.membership.distinguishability import (
    DragArc,
    DragDistinguishability,
    MeasurementAmbiguity,
    _float_up,
    _lower,
    _upper,
)
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import NonlinearModelBounds


@dataclass(frozen=True)
class ActuatorNuisance:
    """Declared freedom of the applied input, and the motion it acts in.

    Inputs: ``bias_m_s2`` is a lower bound on the admitted bias acceleration of
    each component; ``persistence_s`` is the time for which one bias stays constant;
    ``thrust_m_s2`` bounds the applied acceleration; ``frame_rate_rad_s`` bounds the
    rotation rate of the command frame; ``maximum_range_m`` bounds the distance
    between a chaser and the target. Raises ValueError for a non-positive value.
    """

    bias_m_s2: float
    persistence_s: float
    thrust_m_s2: float
    frame_rate_rad_s: float
    maximum_range_m: float

    def __post_init__(self):
        """Validate the declaration."""
        if min(asdict(self).values()) <= 0:
            raise ValueError("Actuator nuisance bounds must be positive")


@dataclass(frozen=True)
class CompensatedCertificate:
    """Outcome of one arc comparison with a compensating actuator bias.

    ``required_bias_m_s2`` is the bias that cancels the whole prior gap and
    ``admitted_bias_m_s2`` the declared bound. ``residual_m_s2`` bounds the relative
    acceleration that the bias leaves. The relative divergences bound the change that
    range and bearing see, and the absolute ones the change that GNSS sees after
    ``duration_s``; each has the noise half-width that must cover it.
    ``indistinguishable`` is True only when the bias is admitted and every
    divergence is hidden; False means not proved.
    """

    duration_s: float
    required_bias_m_s2: float
    admitted_bias_m_s2: float
    residual_m_s2: float
    relative_divergence_m: float
    relative_ambiguity_m: float
    absolute_divergence_m: float
    absolute_ambiguity_m: float
    absolute_velocity_divergence_m_s: float
    absolute_velocity_ambiguity_m_s: float
    indistinguishable: bool

    def as_dict(self) -> dict:
        """Return the certificate as a JSON-compatible dictionary."""
        return asdict(self)


class CompensatedDragDistinguishability(DragDistinguishability):
    """Bound what drag candidates can show when actuator bias may compensate them.

    Inputs: ``model``, ``ambiguity`` and ``precision_bits`` as in the base class, and
    ``actuation``, the declared ``ActuatorNuisance``. The arc must contain the perigee
    and apogee of both osculating orbits.
    """

    def __init__(
        self,
        model: NonlinearModelBounds,
        ambiguity: MeasurementAmbiguity,
        actuation: ActuatorNuisance,
        *,
        precision_bits=128,
    ):
        """Store the declarations. Raises ValueError for fewer than 64 bits."""
        super().__init__(model, ambiguity, precision_bits=precision_bits)
        self.actuation = actuation

    def _gap_rate(self, arc, field):
        """Return an Arb bound on the change rate of drag per drag parameter.

        The value bounds ``|d(rho |v_air| v_air / 2) / dt|`` in inertial axes, in
        kg/m/s^3. The radial speed is at most ``e sqrt(mu / r)`` at the lowest radius,
        with the largest eccentricity that the radius interval admits.
        """
        ball, arb, model = self._ball, self._arb(), self.model
        low, high = (ball(arb, exact(value)) for value in arc.radius_interval_m)
        mu = ball(arb, _upper(model.mu_m3_s2))
        radial_speed = (high - low) / (high + low) * (mu / low).sqrt()
        sigma = ball(arb, max(_upper(model.sigma_target), _upper(model.sigma_chaser)))
        acceleration = (
            mu / low**2
            + 3 * self._oblateness(arb, mu) / low**4
            + sigma * field.pressure
            + ball(arb, exact(self.actuation.thrust_m_s2))
            + field.rotation * field.airspeed
        )
        return (
            field.pressure * radial_speed / field.scale_height
            + 2 * field.pressure / field.airspeed * acceleration
        )

    def _oblateness(self, arb, mu):
        """Return an Arb bound on ``|J2| mu R^2``, m^5/s^2."""
        j2 = max(abs(_lower(self.model.j2)), abs(_upper(self.model.j2)))
        radius = exact(self.model.gravity_reference_radius_m)
        return self._ball(arb, j2 * radius**2) * mu

    def _curvature(self, arc):
        """Return an Arb bound on the second derivative of gravity, 1/(m s^2).

        Central gravity gives ``6 mu / r^4``. The J2 gradient is harmonic and at most
        ``102 |J2| mu R^2 / r^5``, so the gradient estimate for harmonic functions on a
        ball of radius ``r / 6`` gives ``4569 |J2| mu R^2 / r^6``. ``r`` is the lowest
        radius less the largest range and the GNSS ambiguity.
        """
        ball, arb = self._ball, self._arb()
        low = ball(
            arb,
            exact(arc.radius_interval_m[0])
            - exact(self.actuation.maximum_range_m)
            - self.ambiguity.absolute_position_m(),
        )
        mu = ball(arb, _upper(self.model.mu_m3_s2))
        return 6 * mu / low**4 + 4569 * self._oblateness(arb, mu) / low**6

    def certificate(self, arc: DragArc, duration_s) -> CompensatedCertificate:
        """Bound the whole prior over ``duration_s`` seconds.

        Outputs: a ``CompensatedCertificate``. Raises ValueError for a duration that
        is not positive.
        """
        if not duration_s > 0:
            raise ValueError("Arc duration must be positive")
        hidden_relative = self.ambiguity.relative_position_m(arc.minimum_range_m) / 2
        hidden_absolute = self.ambiguity.absolute_position_m() / 2
        hidden_velocity = self.ambiguity.velocity_m_s() / 2
        target, chaser = (
            _upper(interval) - _lower(interval)
            for interval in (self.model.sigma_target, self.model.sigma_chaser)
        )
        with self._precision():
            arb, ball = self._arb(), self._ball
            field = self._coefficients(arc)
            position, velocity = self._response(arc, duration_s)
            spread = ball(arb, target + chaser)
            gap = field.pressure * spread
            shift = field.pressure * ball(arb, target) * position
            shift_rate = field.pressure * ball(arb, target) * velocity
            declared = {
                name: ball(arb, exact(value))
                for name, value in asdict(self.actuation).items()
            }
            residual = (
                declared["persistence_s"]
                / 2
                * (
                    spread * self._gap_rate(arc, field)
                    + declared["frame_rate_rad_s"] * gap
                )
                + self._curvature(arc) * shift * declared["maximum_range_m"]
                + 2 * (field.drag_gain * shift + field.velocity_gain * shift_rate)
            )
            relative = residual * position
            absolute = shift + relative
            absolute_rate = shift_rate + residual * velocity
            proved = bool(
                gap <= declared["bias_m_s2"]
                and relative <= ball(arb, hidden_relative)
                and absolute <= ball(arb, hidden_absolute)
                and absolute_rate <= ball(arb, hidden_velocity)
            )
            return CompensatedCertificate(
                float(duration_s),
                _float_up(gap),
                float(self.actuation.bias_m_s2),
                _float_up(residual),
                _float_up(relative),
                float(hidden_relative),
                _float_up(absolute),
                float(hidden_absolute),
                _float_up(absolute_rate),
                float(hidden_velocity),
                proved,
            )
