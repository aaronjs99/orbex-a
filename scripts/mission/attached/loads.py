"""loads.py: Whole-held-step Newton--Euler bounds for a declared rigid attached assembly.

The enclosure concerns the exact underlying rigid-body ODE and its specified
fuel-depletion/COM-coordinate jumps. It does not validate an RK4 trajectory or
turn an approximate previous endpoint into a certified initial set. An
environment callback without an interval model is refused.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from fractions import Fraction

import numpy as np
from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _ArbArithmetic,
    _ProofUnresolved,
)
from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest, fingerprint
from orbexa.proofs.numerics.rigid_interval import (
    add as _add,
)
from orbexa.proofs.numerics.rigid_interval import (
    cross as _cross,
)
from orbexa.proofs.numerics.rigid_interval import (
    inverse3 as _inverse,
)
from orbexa.proofs.numerics.rigid_interval import (
    matvec as _matvec,
)
from orbexa.proofs.numerics.rigid_interval import (
    normalized_quaternion,
    quaternion_rotation,
    transpose,
)
from orbexa.proofs.numerics.rigid_interval import (
    scale as _scale,
)
from orbexa.proofs.numerics.rigid_interval import (
    subtract as _sub,
)

_SOURCE_SHA256 = file_digest(__file__)
_SOURCE_FILES = {
    name: file_digest(PACKAGE_ROOT / name)
    for name in (
        "mission/attached/loads.py",
        "proofs/numerics/rigid_interval.py",
        "common/layout.py",
    )
}


@dataclass(frozen=True)
class AttachmentLoadCertificate:
    """A source-bound sufficient load condition; refusal is not an overload claim."""

    status: str
    reason: str
    context: dict
    angular_velocity_swept: IntervalBox | None = None
    members: dict | None = None
    maximum_capacity_ratio_upper: str | None = None
    iterations: int = 0

    @property
    def passed(self):
        """Return True when the status is "PROVEN"."""
        return self.status == "PROVEN"

    def as_dict(self):
        """Return the certificate as a dict with a deep copy of its context and members.

        Includes the backend source hashes, the swept angular velocity box (if any), the
        maximum capacity ratio upper bound, the Picard iteration count and a fixed scope
        string.
        """
        return {
            "method": "arb-whole-held-attachment-loads-v1",
            "status": self.status,
            "passed": self.passed,
            "reason": self.reason,
            "backend_source_sha256": _SOURCE_SHA256,
            "source_files": dict(_SOURCE_FILES),
            "context": copy.deepcopy(self.context),
            "angular_velocity_swept": None
            if self.angular_velocity_swept is None
            else self.angular_velocity_swept.as_dict(),
            "members": copy.deepcopy(self.members or {}),
            "maximum_capacity_ratio_upper": self.maximum_capacity_ratio_upper,
            "picard_iterations": self.iterations,
            "scope": "Exact declared rigid held-wrench ODE and split fuel depletion, conditional on the declared start set; no RK4 error, compliant-latch, flexible-body or flight certificate",
        }

    def summary(self):
        """Return the result and the fingerprint of the full certificate.

        The start set, commands, assembly and propulsion are recorded elsewhere in the
        stage, so the full certificate can be computed again and compared.
        """
        return {
            "status": self.status,
            "passed": self.passed,
            "reason": self.reason,
            "request_fingerprint": self.context["request_fingerprint"],
            "maximum_capacity_ratio_upper": self.maximum_capacity_ratio_upper,
            "picard_iterations": self.iterations,
            "certificate_sha256": fingerprint(self.as_dict()),
        }


@dataclass(frozen=True)
class AttachmentLoadEncloser:
    """Finite-budget Arb inclusion and uniform joint loads before a held command."""

    precision_bits: int = 128
    max_picard_iterations: int = 24
    max_substeps: int = 256
    max_step_s: float = 0.05

    def __post_init__(self):
        """Validate the Arb precision and substep budgets.

        Raises ValueError if precision_bits is not an int in 64..4096,
        max_picard_iterations is not an int in 1..256, max_substeps is not an int in
        1..4096, or max_step_s is not finite and positive.
        """
        if (
            isinstance(self.precision_bits, bool)
            or not isinstance(self.precision_bits, int)
            or not 64 <= self.precision_bits <= 4096
        ):
            raise ValueError("Attachment bounds require 64--4096 Arb precision bits")
        if (
            isinstance(self.max_picard_iterations, bool)
            or not isinstance(self.max_picard_iterations, int)
            or not 1 <= self.max_picard_iterations <= 256
        ):
            raise ValueError("Declare a finite attachment Picard iteration budget")
        if (
            isinstance(self.max_substeps, bool)
            or not isinstance(self.max_substeps, int)
            or not 1 <= self.max_substeps <= 4096
            or not np.isfinite(self.max_step_s)
            or self.max_step_s <= 0
        ):
            raise ValueError("Declare finite positive attachment substep limits")

    @property
    def max_hold_s(self):
        """Return the longest hold (s) the substep budget covers, as a Fraction."""
        return self.max_substeps * Fraction(self.max_step_s)

    def bound(
        self,
        *,
        assembly,
        state,
        propulsion,
        commands_n,
        duration_s,
        initial_spin: IntervalBox | None = None,
        initial_position: IntervalBox | None = None,
        initial_velocity: IntervalBox | None = None,
        initial_quaternion: IntervalBox | None = None,
        initial_fuel: IntervalBox | None = None,
        capacity_fraction=1.0,
    ):
        """Return a certificate bounding the attachment loads over a whole held command.

        Encloses the held rigid-body spin with a Picard inclusion over substeps of at
        most max_step_s, then bounds the force and moment at each declared attachment
        pad and compares the capacity-ratio upper bounds with capacity_fraction.
        Statuses are PROVEN, UNRESOLVED (a bound or inclusion could not be established
        or the loads exceed the capacity), and UNAVAILABLE (the Arb backend or the
        interval environment model is missing). With no declared attachment limits the
        result is PROVEN without evaluating loads or enclosing the spin, and
        angular_velocity_swept is None.

        Inputs:
            assembly: attached assembly with elements, limits and optional environment.
            state: AssemblyState at the start of the hold.
            propulsion: thruster system whose nozzles the commands drive.
            commands_n: one signed command per thruster (N), finite and within each
                thruster's force limit.
            duration_s: hold duration (s); must be positive.
            initial_spin, initial_position, initial_velocity, initial_quaternion,
                initial_fuel: optional start sets (body rate rad/s, ECI position m, ECI
                velocity m/s, quaternion, fuel kg); each defaults to the point value in
                state and must contain it.
            capacity_fraction: fraction of each pad capacity admitted, in (0, 1].

        Raises ValueError if the duration or fraction is not positive, the fraction
        exceeds 1, the commands are mis-sized, non-finite or outside nozzle authority,
        or a start set has the wrong dimension or does not contain the state.
        """
        from orbexa.mission.attached.assembly.model import STANDARD_GRAVITY, positive

        duration = Fraction(positive(duration_s, "Attachment hold duration"))
        fraction = Fraction(
            positive(capacity_fraction, "Whole-step attachment capacity fraction")
        )
        if fraction > 1:
            raise ValueError(
                "Whole-step attachment admission cannot increase physical capacities"
            )
        commands = np.asarray(commands_n, dtype=float)
        if commands.shape != (len(propulsion.thrusters),) or np.any(
            ~np.isfinite(commands)
        ):
            raise ValueError(
                "Whole-step loads require the actual finite nozzle commands"
            )
        if any(
            abs(command) > nozzle.max_force_n
            for command, nozzle in zip(commands, propulsion.thrusters)
        ):
            raise ValueError(
                "Whole-step loads cannot admit commands outside nozzle authority"
            )
        assembly.mass_properties(state.fuel_kg)
        boxes = tuple(
            box or IntervalBox.point(value)
            for box, value in (
                (initial_spin, state.angular_velocity_body_rad_s),
                (initial_position, state.position_eci_m),
                (initial_velocity, state.velocity_eci_m_s),
            )
        )
        if any(not isinstance(box, IntervalBox) or box.dimension != 3 for box in boxes):
            raise ValueError(
                "Attachment initial spin, position and velocity sets need three components"
            )
        if any(
            not box.contains(IntervalBox.point(value))
            for box, value in zip(
                boxes,
                (
                    state.angular_velocity_body_rad_s,
                    state.position_eci_m,
                    state.velocity_eci_m_s,
                ),
            )
        ):
            raise ValueError(
                "The declared attachment start sets must contain the supplied state"
            )
        quaternion = initial_quaternion or IntervalBox.point(
            state.quaternion_body_to_eci
        )
        fuel = initial_fuel or IntervalBox.point(state.fuel_kg)
        if (
            quaternion.dimension != 4
            or fuel.dimension != len(assembly.elements)
            or not quaternion.contains(IntervalBox.point(state.quaternion_body_to_eci))
            or not fuel.contains(IntervalBox.point(state.fuel_kg))
        ):
            raise ValueError(
                "The declared attachment quaternion/fuel sets must contain the supplied state"
            )
        context = {
            "state": state.to_dict(),
            "initial_spin": boxes[0].as_dict(),
            "initial_position": boxes[1].as_dict(),
            "initial_velocity": boxes[2].as_dict(),
            "initial_quaternion": quaternion.as_dict(),
            "initial_fuel": fuel.as_dict(),
            "commands_n": commands.tolist(),
            "duration_s": str(duration),
            "assembly": assembly.to_dict(),
            "propulsion": propulsion.to_dict(),
            "precision_bits": self.precision_bits,
            "capacity_fraction": str(fraction),
            "max_step_s": self.max_step_s,
            "max_substeps": self.max_substeps,
            "max_picard_iterations": self.max_picard_iterations,
        }
        context["request_fingerprint"] = fingerprint(context)
        if not assembly.attachment_limits:
            return AttachmentLoadCertificate(
                "PROVEN", "no_declared_attachment_limits", context, None, {}, "0", 0
            )
        environment_model = None
        if assembly.environment is not None:
            from orbexa.mission.lifecycle.environment.enclosure import (
                NonlinearEnvironmentEnclosure,
            )

            try:
                environment_model = NonlinearEnvironmentEnclosure.from_environment(
                    assembly.environment
                )
            except (_ProofUnresolved, ValueError) as error:
                return AttachmentLoadCertificate("UNAVAILABLE", str(error), context)
            context["interval_environment"] = environment_model.as_dict()
        try:
            import flint

            with _ARB_LOCK, flint.ctx.workprec(self.precision_bits):
                return self._bound(
                    assembly,
                    propulsion,
                    commands,
                    duration,
                    boxes,
                    quaternion,
                    fuel,
                    context,
                    _ArbArithmetic(flint),
                    STANDARD_GRAVITY,
                    environment_model,
                )
        except ImportError:
            return AttachmentLoadCertificate(
                "UNAVAILABLE", "arb_backend_unavailable", context
            )
        except (_ProofUnresolved, ArithmeticError, ValueError) as error:
            return AttachmentLoadCertificate("UNRESOLVED", str(error), context)

    def _bound(
        self,
        assembly,
        propulsion,
        commands,
        h,
        boxes,
        quaternion,
        initial_fuel,
        context,
        ar,
        g0,
        environment_model,
    ):
        """Return the load certificate computed with the Arb arithmetic object ar.

        Builds interval fuel, mass, centre-of-mass, inertia and nozzle wrenches for the
        hold, encloses the body spin by Picard iteration over substeps, bounds the
        orbital radial travel, and then bounds the reaction force and moment at each
        attachment pad. Status is PROVEN when the largest capacity-ratio upper bound is
        at most the requested capacity fraction, and UNRESOLVED otherwise.

        Inputs:
            h: hold duration (s) as a Fraction.
            boxes: start sets for spin (rad/s), position (m) and velocity (m/s).
            g0: standard gravity (m/s^2).
            context: request dict that is extended with the proved quantities.

        Raises _ProofUnresolved when a tank may empty during the hold, the radial domain
        reaches the gravity singularity, the environment model does not match the
        assembly or its velocity or radial bootstrap is not contained, or a finite
        substep or Picard budget is exceeded.
        """
        z, one = ar.scalar(0), ar.scalar(1)

        def norm_upper(vector):
            """Return an upper bound on the Euclidean norm of an interval 3-vector."""
            box = ar.box(vector)
            squared = sum(
                max(abs(lo), abs(hi)) ** 2 for lo, hi in zip(box.lower, box.upper)
            )
            return ar.box((ar.scalar(squared).sqrt(),)).upper[0]

        def square(value):
            """Return an interval enclosure of the square of an interval value."""
            lo, hi = ar.box((value,)).lower[0], ar.box((value,)).upper[0]
            return ar.interval(
                (0 if lo <= 0 <= hi else min(lo * lo, hi * hi), max(lo * lo, hi * hi))
            )

        def symmetric(radius):
            """Return a 3-vector of intervals [-radius, radius]."""
            return tuple(ar.interval((-radius, radius)) for _ in range(3))

        n = len(assembly.elements)
        flow = [Fraction(0) for _ in range(n)]
        force = [tuple(z for _ in range(3)) for _ in range(n)]
        own_torque = [tuple(z for _ in range(3)) for _ in range(n)]
        parameters = assembly.parameter_enclosure
        positions = [
            tuple(ar.scalar(x) for x in element.position_body_m)
            if parameters is None
            else ar.vector(parameters["position_body_m"][k])
            for k, element in enumerate(assembly.elements)
        ]
        for command, nozzle in zip(commands, propulsion.thrusters):
            index = nozzle.owner_index
            if parameters is None:
                f = tuple(
                    ar.scalar(command) * ar.scalar(x) for x in nozzle.direction_body
                )
                lever = _sub(
                    tuple(ar.scalar(x) for x in nozzle.position_body_m),
                    positions[index],
                )
            else:
                element = assembly.elements[index]
                flat = ar.vector(parameters["rotation_element_to_assembly"][index])
                local_rotation = tuple(
                    tuple(flat[3 * i + j] for j in range(3)) for i in range(3)
                )
                # The exact inverse of the nominal mounting keeps the declared
                # nozzle inside the set; a rounded transpose does not.
                to_element = _inverse(
                    tuple(
                        tuple(map(ar.scalar, row))
                        for row in element.rotation_element_to_assembly
                    )
                )
                local_direction = _matvec(
                    to_element, tuple(map(ar.scalar, nozzle.direction_body))
                )
                local_lever = _matvec(
                    to_element,
                    _sub(
                        tuple(map(ar.scalar, nozzle.position_body_m)),
                        tuple(map(ar.scalar, element.position_body_m)),
                    ),
                )
                f = _scale(ar.scalar(command), _matvec(local_rotation, local_direction))
                lever = _matvec(local_rotation, local_lever)
            force[index] = _add(force[index], f)
            own_torque[index] = _add(own_torque[index], _cross(lever, f))
            flow[index] += abs(Fraction(float(command))) / (
                Fraction(nozzle.specific_impulse_s) * Fraction(g0)
            )
        fuel = []
        for lo, hi, rate in zip(initial_fuel.lower, initial_fuel.upper, flow):
            remaining = lo - h * rate
            if remaining < 0:
                raise _ProofUnresolved(
                    "held command cannot prove nonnegative tank mass for the full hold"
                )
            fuel.append((remaining, hi))
        masses = tuple(
            ar.interval(
                (Fraction(element.dry_mass_kg) + lo, Fraction(element.dry_mass_kg) + hi)
            )
            for element, (lo, hi) in zip(assembly.elements, fuel)
        )
        mass = sum(masses)
        center = tuple(
            sum(m * p[j] for m, p in zip(masses, positions)) / mass for j in range(3)
        )
        offsets = tuple(_sub(p, center) for p in positions)
        specific = tuple(
            tuple(
                tuple(ar.scalar(value) for value in row)
                for row in element.inertia_per_kg_m2
            )
            if parameters is None
            else tuple(
                tuple(
                    ar.vector(parameters["inertia_per_kg_m2"][k])[3 * i + j]
                    for j in range(3)
                )
                for i in range(3)
            )
            for k, element in enumerate(assembly.elements)
        )
        inertias = tuple(
            tuple(tuple(m * value for value in row) for row in matrix)
            for m, matrix in zip(masses, specific)
        )
        inertia = tuple(
            tuple(
                sum(
                    local[i][j]
                    + m
                    * (
                        sum(square(x[k]) for k in range(3) if k != i)
                        if i == j
                        else -x[i] * x[j]
                    )
                    for m, x, local in zip(masses, offsets, inertias)
                )
                for j in range(3)
            )
            for i in range(3)
        )
        inverse = _inverse(inertia)
        total_force = tuple(sum(f[j] for f in force) for j in range(3))
        torque = tuple(
            sum(t[j] + _cross(x, f)[j] for t, x, f in zip(own_torque, offsets, force))
            for j in range(3)
        )
        _, p0, v0 = map(ar.vector, boxes)
        r0sq = sum(square(x) for x in p0)
        if ar.box((r0sq,)).lower[0] <= 0:
            raise _ProofUnresolved("initial assembly radius is not proved positive")
        radial_lower = ar.box((r0sq.sqrt(),)).lower[0]
        radial_reserve = radial_lower / 2
        offset_upper = max(norm_upper(x) for x in offsets)
        component_radial = radial_reserve - offset_upper
        if component_radial <= 0:
            raise _ProofUnresolved(
                "component radial domain includes the gravity singularity"
            )
        mu = Fraction(assembly.mu_m3_s2)
        gg = (
            3
            * mu
            / component_radial**3
            * norm_upper(tuple(x for row in inertia for x in row))
            if assembly.gravity_gradient
            else Fraction(0)
        )
        gg_vector = symmetric(gg)

        diameter = max(norm_upper(_sub(a, b)) for a in positions for b in positions)
        minimum_mass = ar.box((mass,)).lower[0]
        shift = diameter * h * sum(flow) / minimum_mass
        extra_upper, absolute_acceleration = Fraction(0), None
        environment_parameters = None
        historical_spin_upper = norm_upper(ar.vector(boxes[0]))
        if environment_model is not None:
            expected = {
                element.name: Fraction(element.dry_mass_kg)
                for element in assembly.elements
            }
            if dict(environment_model.dry_mass) != expected:
                raise _ProofUnresolved(
                    "attachment environment mass/fleet differs from the admitted assembly"
                )
            velocity_limit = max(Fraction(20000), 2 * norm_upper(v0) + 1000)
            extra_upper = max(
                environment_model.norm_upper_over_domain(velocity_limit, ar).values()
            )
            absolute_acceleration = (
                mu / radial_reserve**2
                + norm_upper(total_force) / minimum_mass
                + extra_upper
            )
            orientation = quaternion_rotation(
                normalized_quaternion(ar.vector(quaternion), ar)
            )
            environment_parameters = environment_model.force_parameters(ar)
            context.update(
                environment_velocity_bootstrap_m_s=str(velocity_limit),
                environment_extra_acceleration_norm_upper_m_s2=str(extra_upper),
                environment_position_rule="p0+[0,h]*v0 plus norm remainder A*h^2/2+shift+h*W*shift; unchanged physical force domain and original velocity/radial bootstraps",
            )

        def environmental_wrenches(w):
            """Return interval environment forces and wrench for body rate w (rad/s).

            Result is (per-element body-frame forces, net force, net torque about the
            centre of mass); all zeros when no environment model is set. Position,
            velocity and orientation are swept over the hold from the start sets and the
            already proved spin bound, and the interval environment model is evaluated
            on them.

            Raises _ProofUnresolved if the velocity bootstrap is not contained.
            """
            if environment_model is None:
                return (
                    tuple(tuple(z for _ in range(3)) for _ in masses),
                    tuple(z for _ in range(3)),
                    tuple(z for _ in range(3)),
                )
            # The present angular trial alone cannot bound accumulated
            # attitude change or a prior COM-coordinate velocity jump when a
            # later substep is braking. Retain every already proved spin set.
            angular_upper = max(historical_spin_upper, norm_upper(w))
            if (
                norm_upper(v0)
                + h * absolute_acceleration
                + angular_upper * (shift + offset_upper)
                >= velocity_limit
            ):
                raise _ProofUnresolved(
                    "attachment environment velocity bootstrap is not contained"
                )
            angle = min(Fraction(2), h * angular_upper)
            rotation = tuple(
                tuple(value + ar.interval((-angle, angle)) for value in row)
                for row in orientation
            )
            velocity_swept = _add(
                v0, symmetric(h * absolute_acceleration + angular_upper * shift)
            )
            # Integral of p_dot=v retains the measured velocity direction.
            # Acceleration contributes at most A*h^2/2; all permitted COM
            # split jumps contribute shift in position and h*W*shift through
            # their cumulative velocity change. No force domain is enlarged.
            position_swept = _add(
                _add(p0, _scale(ar.interval((0, h)), v0)),
                symmetric(
                    h * h * absolute_acceleration / 2
                    + shift
                    + h * angular_upper * shift
                ),
            )
            extra_forces = []
            for k, (element, offset, wet) in enumerate(
                zip(assembly.elements, offsets, masses)
            ):
                position = _add(position_swept, _matvec(rotation, offset))
                velocity = _add(velocity_swept, _matvec(rotation, _cross(w, offset)))
                extra = environment_model.evaluate(
                    element.name,
                    position,
                    velocity,
                    ar,
                    environment_parameters,
                )
                extra_forces.append(_scale(wet, _matvec(transpose(rotation), extra)))
            net_force = tuple(sum(f[j] for f in extra_forces) for j in range(3))
            net_torque = tuple(
                sum(_cross(x, f)[j] for x, f in zip(offsets, extra_forces))
                for j in range(3)
            )
            return tuple(extra_forces), net_force, net_torque

        def acceleration(w):
            """Return an enclosure of the angular acceleration for body rate w (rad/s).

            Computes the inverse inertia applied to the nozzle torque, gravity-gradient
            bound and environment torque minus the gyroscopic term w x (I w).
            """
            _, _, environment_torque = environmental_wrenches(w)
            return _matvec(
                inverse,
                _sub(
                    _add(_add(torque, gg_vector), environment_torque),
                    _cross(w, _matvec(inertia, w)),
                ),
            )

        count = max(1, -(-h // Fraction(self.max_step_s)))
        if h > self.max_hold_s:
            raise _ProofUnresolved(
                "whole-hold angular substep count exceeds its finite budget"
            )
        dt, initial, swept, iterations = h / count, boxes[0], boxes[0], 0
        for _ in range(count):
            w0 = ar.vector(initial)
            trial = IntervalBox.from_center_radius(
                tuple((lo + hi) / 2 for lo, hi in zip(initial.lower, initial.upper)),
                tuple(
                    (hi - lo) / 2 + Fraction(1, 10**12)
                    for lo, hi in zip(initial.lower, initial.upper)
                ),
            )
            for attempt in range(self.max_picard_iterations):
                iterations += 1
                field = acceleration(ar.vector(trial))
                image = ar.box(_add(w0, _scale(ar.interval((0, dt)), field)))
                # Strict inclusion supplies a first-exit/Picard enclosure for
                # all permitted fuel split times; spin is unchanged at jumps.
                if all(
                    a < c and d < b
                    for a, b, c, d in zip(
                        trial.lower, trial.upper, image.lower, image.upper
                    )
                ):
                    initial = ar.box(_add(w0, _scale(ar.scalar(dt), field)))
                    swept = swept.hull(trial)
                    historical_spin_upper = max(
                        historical_spin_upper, norm_upper(ar.vector(trial))
                    )
                    break
                joined = trial.hull(image)
                selected = [
                    not (a < c and d < b)
                    for a, b, c, d in zip(
                        trial.lower, trial.upper, image.lower, image.upper
                    )
                ]
                trial = IntervalBox(
                    tuple(
                        (lo + hi) / 2 - Fraction(3, 4) * (hi - lo) - Fraction(1, 10**12)
                        if change
                        else old
                        for lo, hi, old, change in zip(
                            joined.lower, joined.upper, trial.lower, selected
                        )
                    ),
                    tuple(
                        (lo + hi) / 2 + Fraction(3, 4) * (hi - lo) + Fraction(1, 10**12)
                        if change
                        else old
                        for lo, hi, old, change in zip(
                            joined.lower, joined.upper, trial.upper, selected
                        )
                    ),
                )
            else:
                context["last_angular_trial"] = trial.as_dict()
                context["last_angular_picard_image"] = image.as_dict()
                raise _ProofUnresolved(
                    "whole-hold angular Picard inclusion exceeded its finite budget"
                )
        w = ar.vector(swept)
        w_upper = norm_upper(w)
        # COM-coordinate changes total at most D*consumed/minimum mass.
        acceleration_upper = (
            mu / radial_reserve**2
            + norm_upper(total_force) / minimum_mass
            + extra_upper
        )
        radial_travel = (
            h * (norm_upper(v0) + h * acceleration_upper + w_upper * shift) + shift
        )
        if radial_travel >= radial_lower - radial_reserve:
            raise _ProofUnresolved(
                "whole-hold orbital radial bootstrap is not contained"
            )
        alpha = acceleration(w)
        extra_forces, extra_force, _ = environmental_wrenches(w)
        combined_force = _add(total_force, extra_force)
        members, maximum = {}, Fraction(0)
        index_by_name = {
            element.name: index for index, element in enumerate(assembly.elements)
        }
        for limit in assembly.attachment_limits:
            k = index_by_name[limit["name"]]
            element, offset, wet = assembly.elements[k], offsets[k], masses[k]
            tidal = 2 * mu / component_radial**3 * norm_upper(offset)
            linear = _add(
                _add(_scale(one / mass, combined_force), _cross(alpha, offset)),
                _add(_cross(w, _cross(w, offset)), symmetric(tidal)),
            )
            reaction = _sub(_scale(wet, linear), _add(force[k], extra_forces[k]))
            local_gg = (
                3
                * mu
                / component_radial**3
                * norm_upper(tuple(x for row in inertias[k] for x in row))
                if assembly.gravity_gradient
                else Fraction(0)
            )
            moment_com = _sub(
                _add(_matvec(inertias[k], alpha), _cross(w, _matvec(inertias[k], w))),
                _add(own_torque[k], symmetric(local_gg)),
            )
            anchor = (
                tuple(ar.scalar(x) for x in limit["surface_anchor_body_m"])
                if parameters is None or "attachment_anchor_body_m" not in parameters
                else ar.vector(parameters["attachment_anchor_body_m"][k])
            )
            arm = _sub(anchor, positions[k])
            moment = _sub(moment_com, _cross(arm, reaction))
            normal = tuple(ar.scalar(x) for x in limit["normal_body"])
            fn = sum(x * y for x, y in zip(reaction, normal))
            normal_box = ar.box((fn,))
            shear = _sub(reaction, _scale(fn, normal))
            ratios = {
                "tensile": max(Fraction(0), -normal_box.lower[0])
                / Fraction(limit["tensile_limit_n"]),
                "compression": max(Fraction(0), normal_box.upper[0])
                / Fraction(limit["compression_limit_n"]),
                "shear": norm_upper(shear) / Fraction(limit["shear_limit_n"]),
                "moment": norm_upper(moment) / Fraction(limit["moment_limit_nm"]),
            }
            maximum = max(maximum, *ratios.values())
            members[element.name] = {
                "force_body_n": ar.box(reaction).as_dict(),
                "moment_at_pad_body_nm": ar.box(moment).as_dict(),
                "capacity_ratio_upper": {
                    name: str(value) for name, value in ratios.items()
                },
            }
        context.update(
            fuel_swept_kg=[tuple(map(str, pair)) for pair in fuel],
            radial_lower_m=str(radial_reserve),
            orbital_travel_upper_m=str(radial_travel),
            center_shift_total_upper_m=str(shift),
            proved_substeps=count,
        )
        fraction = Fraction(context["capacity_fraction"])
        return AttachmentLoadCertificate(
            "PROVEN" if maximum <= fraction else "UNRESOLVED",
            "whole_hold_loads_within_declared_capacities"
            if maximum <= fraction
            else "whole_hold_load_upper_exceeds_capacity",
            context,
            swept,
            members,
            str(maximum),
            iterations,
        )
