"""enclosure.py: Typed interval counterpart of the maintained completion J2/drag adapter.

Only the exact built-in adapter is accepted. Its cached point parameters must
still equal its declaration; a generic numeric callback is not an interval law.
The central term is canceled analytically, retaining the declared J2 axis,
co-rotating atmosphere, wind, density, drag semantics and physical ECI frame.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from fractions import Fraction

from orbexa.common.intervals import _ProofUnresolved
from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest, fingerprint
from orbexa.models.dynamics.reference_frame import FloatArithmetic
from orbexa.models.dynamics.relative import drag, parameters, radial
from orbexa.proofs.numerics.rigid_interval import norm_upper

_SOURCE = {
    name: file_digest(PACKAGE_ROOT / name)
    for name in (
        "mission/lifecycle/environment/enclosure.py",
        "mission/lifecycle/environment/point.py",
        "proofs/numerics/rigid_interval.py",
        "common/layout.py",
    )
}


class _ForceArithmetic:
    """Arithmetic wrapper that gives the force algebra a nonnegative-norm sqrt."""

    def __init__(self, arithmetic):
        """Wrap ``arithmetic`` and expose its scalar and interval constructors."""
        self.arithmetic = arithmetic
        self.scalar, self.interval = arithmetic.scalar, arithmetic.interval

    def sqrt(self, value):
        # All sqrt calls in this maintained force algebra are norms or the
        # fixed axis norm. Restrict their hull to the known nonnegative range
        # before taking endpoint roots, including exactly co-rotating motion.
        """Return the interval square root of a quantity known to be a norm.

        The hull is clipped to nonnegative values before endpoint roots are taken.
        Raises _ProofUnresolved when the whole enclosure is negative.
        """
        if not value.is_finite():
            raise _ProofUnresolved("Arb returned a nonfinite enclosure")
        lower, upper = value.lower(), value.upper()
        if upper < 0:
            raise _ProofUnresolved(
                "nonnegative force norm has no nonnegative enclosure"
            )
        low = self.scalar(0) if lower < 0 else lower.sqrt().lower()
        high = upper.sqrt().upper()
        return low if low == high else low.union(high)

    @staticmethod
    def exp(value):
        """Return the exponential of ``value`` through its own ``exp`` method."""
        return value.exp()

    def square(self, value):
        """Return a ball enclosing the square of ``value``."""
        return self.arithmetic.square(value)


@dataclass(frozen=True)
class NonlinearEnvironmentEnclosure:
    """Interval enclosure of the J2 and vector-drag extra acceleration.

    Fields:
        model: copy of the declared nonlinear model bounds.
        dry_mass: sorted (name, exact dry mass in kg) pairs, including target.
        point_environment_fingerprint: fingerprint of the point environment
            record it was built from.
    """

    model: object
    dry_mass: tuple
    point_environment_fingerprint: str

    @classmethod
    def from_environment(cls, environment):
        """Build the enclosure from a NonlinearEnvironment.

        Raises _ProofUnresolved unless the environment is exactly the maintained
        NonlinearEnvironment with FloatArithmetic, its cached parameters equal its
        declared model, the fleet includes the target and masses are positive.
        """
        from orbexa.mission.lifecycle.environment.point import NonlinearEnvironment

        if (
            type(environment) is not NonlinearEnvironment
            or type(environment.arithmetic) is not FloatArithmetic
        ):
            raise _ProofUnresolved(
                "extra environment is not the maintained typed nonlinear adapter"
            )
        if environment.par != parameters(environment.model, FloatArithmetic()):
            raise _ProofUnresolved(
                "nonlinear environment cached parameters differ from its declaration"
            )
        if "target" not in environment.dry_mass:
            raise _ProofUnresolved("nonlinear environment fleet declaration changed")
        if any(value <= 0 for value in environment.dry_mass.values()):
            raise _ProofUnresolved(
                "nonlinear environment mass declaration is not physical"
            )
        return cls(
            copy.deepcopy(environment.model),
            tuple(
                sorted(
                    (key, Fraction(value))
                    for key, value in environment.dry_mass.items()
                )
            ),
            fingerprint(environment.as_dict()),
        )

    def as_dict(self):
        """Return the enclosure as a dict with source-file hashes, model and masses."""
        return {
            "method": "typed-arb-j2-vector-drag-extra-acceleration-v1",
            "source_files": dict(_SOURCE),
            "point_environment_fingerprint": self.point_environment_fingerprint,
            "model": self.model.as_dict(),
            "dry_mass_kg": {key: str(value) for key, value in self.dry_mass},
            "intrinsic_extra_torque": "exactly zero; central gravity gradient remains separate",
        }

    def force_parameters(self, ar):
        """Return the model parameters and the force arithmetic built from ``ar``."""
        arithmetic = _ForceArithmetic(ar)
        return parameters(self.model, arithmetic), arithmetic

    def evaluate(self, name, position, velocity, ar, prepared=None):
        """Return the interval J2 plus drag acceleration of one body.

        The central term is not included.

        Inputs:
            name: body name from the declared fleet, or "target".
            position, velocity: interval components in the physical ECI frame
                (m, m/s).
            ar: interval arithmetic.
            prepared: optional result of ``force_parameters`` to reuse.

        Outputs:
            Tuple of three interval accelerations in m/s^2. Raises _ProofUnresolved
            for a body outside the fleet.
        """
        if name not in dict(self.dry_mass):
            raise _ProofUnresolved(
                "interval environment body is outside the declared fleet"
            )
        par, arithmetic = self.force_parameters(ar) if prepared is None else prepared
        radius = radial(position, self.model, arithmetic)
        projected = sum(x * y for x, y in zip(position, par["axis"]))
        factor = 3 * par["j2"] * par["mu"] * par["re"] ** 2 / 2
        radial_factor = 5 * ar.square(projected) / radius**2 - 1
        axial_factor, divisor = 2 * projected, radius**5
        j2 = tuple(
            factor * (radial_factor * x - axial_factor * k) / divisor
            for x, k in zip(position, par["axis"])
        )
        sigma = par["sigma_target" if name == "target" else "sigma_chaser"]
        drag_force = drag(
            tuple(position) + tuple(velocity), radius, par, arithmetic, sigma
        )
        return tuple(a + b for a, b in zip(j2, drag_force))

    def norm_upper_over_domain(self, velocity_norm_upper, ar):
        """Uniform extra acceleration over the declared radial/velocity domain.

        The J2 vector triangle bound is 9|J2| mu Re^2/r^4. The density
        maximum and air-relative speed bound preserve every declared support.
        This bound bootstraps a local pose/velocity domain; it is not a sensor
        or physical speed restriction imposed on a mission.
        """
        par, _ = self.force_parameters(ar)
        rlo, rhi = self.model.radius_domain_m
        radius = ar.scalar(rlo)
        density = par["rho0"] * (-(radius - par["r0"]) / par["h"]).exp()
        density_upper = ar.box((density,)).upper[0]
        omega = norm_upper(par["omega"], ar)
        wind = norm_upper(par["wind"], ar)
        speed = Fraction(velocity_norm_upper) + omega * rhi + wind
        mu = self.model.mu_m3_s2[1]
        j2 = max(abs(x) for x in self.model.j2)
        j2_upper = 9 * j2 * mu * self.model.gravity_reference_radius_m**2 / rlo**4
        result = {}
        for name, _ in self.dry_mass:
            sigma = (
                self.model.sigma_target[1]
                if name == "target"
                else self.model.sigma_chaser[1]
            )
            result[name] = j2_upper + sigma * density_upper * speed * speed / 2
        return result
