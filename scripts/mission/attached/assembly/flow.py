"""flow.py: Carried whole-state inclusion for the maintained postcapture rigid model.

Every held propagation starts from the previous endpoint set. Fuel-coordinate
jumps follow the same split law as ``AttachedAssembly.advance_with_audit``.
An unresolved inclusion refuses propagation instead of restarting at a point.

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
from orbexa.common.serialization import file_digest, fingerprint, text_digest
from orbexa.proofs.numerics.rigid_interval import (
    add,
    cross,
    inverse3,
    matvec,
    quaternion_product,
    quaternion_rotation,
    scale,
    subtract,
    transpose,
)


def packed_state(state):
    """Return the packed state as one flat tuple.

    Outputs: position_eci_m (3), velocity_eci_m_s (3), quaternion_body_to_eci (4),
    angular_velocity_body_rad_s (3), then fuel_kg per element.
    """
    return (
        tuple(state.position_eci_m)
        + tuple(state.velocity_eci_m_s)
        + tuple(state.quaternion_body_to_eci)
        + tuple(state.angular_velocity_body_rad_s)
        + tuple(state.fuel_kg)
    )


@dataclass(frozen=True)
class AssemblyStateEnclosure:
    """Interval box enclosing the packed assembly state at an exact time.

    Carries the parameter fingerprint, source record, number of completed held
    flows, the SHA-256 proof chain and the last swept box.
    """

    box: IntervalBox
    exact_time_s: Fraction
    parameter_fingerprint: str
    source: dict
    completed_holds: int = 0
    proof_chain_sha256: str | None = None
    last_swept: IntervalBox | None = None

    def as_dict(self):
        """Return a JSON-ready record of the enclosure; source is deep-copied."""
        return {
            "method": "carried-rigid-assembly-state-set-v1",
            "box": self.box.as_dict(),
            "exact_time_s": str(self.exact_time_s),
            "parameter_fingerprint": self.parameter_fingerprint,
            "source": copy.deepcopy(self.source),
            "completed_holds": self.completed_holds,
            "proof_chain_sha256": self.proof_chain_sha256,
            "last_swept": None
            if self.last_swept is None
            else self.last_swept.as_dict(),
        }

    def successor(self, certificate, numerical_state):
        """Return the enclosure after one proved held flow.

        The new box is the hull of the certificate endpoint and the packed numerical
        state. Time advances by the certificate duration, the hold count increases by
        one and the proof chain hashes the previous chain with the certificate.

        Inputs: certificate, an AssemblyFlowCertificate started from this box;
        numerical_state, the executed AssemblyState at the endpoint.
        Outputs: a new AssemblyStateEnclosure; self is unchanged.
        Raises ValueError if the certificate did not pass or started from another box.
        """
        if not certificate.passed or certificate.initial != self.box:
            raise ValueError(
                "A carried assembly successor requires its same-start proved flow"
            )
        representative = IntervalBox.point(packed_state(numerical_state))
        box = certificate.endpoint.hull(representative)
        proof_hash = fingerprint(certificate.as_dict())
        chain = text_digest((self.proof_chain_sha256 or "") + proof_hash)
        return AssemblyStateEnclosure(
            box,
            self.exact_time_s + certificate.duration_s,
            self.parameter_fingerprint,
            self.source,
            self.completed_holds + 1,
            chain,
            certificate.swept,
        )

    def attachment_sequence(self, assembly, engagements):
        """Return the mass and inertia of the growing assembly, one row per engagement.

        The contact flow couples every bus to the target through its pad from the
        moment it touches, so these rows record the sequence and change no motion.

        Inputs: assembly, locked AttachedAssembly with an element named "target";
        engagements, pairs of member id and exact engagement time (s after the start
        of contact).
        Outputs: list of rows, bare target first, then in engagement order: member id,
        engagement time, number of attached chasers and boxes for the mass (kg), the
        center of mass (m) and the inertia about it (kg m^2, row major) in assembly
        body axes, all with the fuel set of this enclosure.
        """
        import flint

        names = [element.name for element in assembly.elements]
        order = sorted((Fraction(time), name) for name, time in engagements)
        rows, joined = [], []
        with _ARB_LOCK, flint.ctx.workprec(128):
            ar = _ArbArithmetic(flint)
            field = _AssemblyField(assembly, (), (), ar)
            fuel = ar.vector(self.box.slice(13, self.box.dimension))
            for time, name in [(None, "target"), *order]:
                joined = sorted([*joined, names.index(name)])
                _, total, center, _, inertia = field.mass_properties(fuel, joined)
                rows.append(
                    {
                        "member_id": name,
                        "exact_engagement_time_s": None if time is None else str(time),
                        "attached_chasers": len(joined) - 1,
                        "mass_kg": ar.box((total,)).as_dict(),
                        "center_of_mass_body_m": ar.box(center).as_dict(),
                        "inertia_kg_m2": ar.box(sum(inertia, ())).as_dict(),
                    }
                )
        return rows


@dataclass(frozen=True)
class AssemblyFlowCertificate:
    """Result of enclosing one held flow of the assembly from a carried box.

    status is "PROVEN", "UNAVAILABLE" or "UNRESOLVED". endpoint and swept are set
    only when the flow was proven.
    """

    status: str
    reason: str
    context: dict
    initial: IntervalBox
    duration_s: Fraction
    endpoint: IntervalBox | None = None
    swept: IntervalBox | None = None

    @property
    def passed(self):
        """Return True when status is "PROVEN"."""
        return self.status == "PROVEN"

    def as_dict(self):
        """Return a JSON-ready record of the certificate.

        Includes the SHA-256 of this source file and a scope statement.
        """
        return {
            "method": "arb-full-rigid-held-flow-and-split-fuel-v1",
            "status": self.status,
            "passed": self.passed,
            "reason": self.reason,
            "context": copy.deepcopy(self.context),
            "initial": self.initial.as_dict(),
            "duration_s": str(self.duration_s),
            "endpoint": None if self.endpoint is None else self.endpoint.as_dict(),
            "swept": None if self.swept is None else self.swept.as_dict(),
            "source_sha256": file_digest(__file__),
            "scope": "Exact declared rigid assembly with held physical nozzle commands and split co-rotating fuel; supplied initial and parameter sets, no flexible-body or flight claim",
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
            "exact_start_time_s": self.context["exact_start_time_s"],
            "duration_s": str(self.duration_s),
            "certificate_sha256": fingerprint(self.as_dict()),
        }


def assembly_parameter_fingerprint(assembly):
    """Return the fingerprint of the assembly's flow-relevant declaration.

    Covers the elements, parameter enclosure, gravity-gradient flag, mu_m3_s2 and
    environment record.
    """
    return fingerprint(
        {
            "elements": [element.to_dict() for element in assembly.elements],
            "parameter_enclosure": None
            if assembly.parameter_enclosure is None
            else {
                key: [box.as_dict() for box in value]
                for key, value in assembly.parameter_enclosure.items()
            },
            "gravity_gradient": assembly.gravity_gradient,
            "mu_m3_s2": assembly.mu_m3_s2,
            "environment": None
            if assembly.environment is None
            else assembly.environment.as_dict(),
        }
    )


class _AssemblyField:
    """Interval vector field of the assembly state under held nozzle commands.

    Inputs are fixed at construction: assembly geometry (point or enclosed
    parameters), per-element nozzle force and moment, and propellant flow.
    """

    def __init__(self, assembly, nozzles, commands, ar):
        """Build interval geometry and the held nozzle wrench of each element.

        Inputs: assembly; nozzles, tuple of thrusters, empty for geometry alone;
        commands, force per nozzle (N); ar, interval arithmetic context.
        State changes: sets positions, specific inertias, per-element forces, moments
        about the body origin and propellant flow (kg/s, exact).
        """
        self.assembly, self.ar = assembly, ar
        self.environment = None
        if assembly.environment is not None:
            from orbexa.mission.lifecycle.environment.enclosure import (
                NonlinearEnvironmentEnclosure,
            )

            self.environment = NonlinearEnvironmentEnclosure.from_environment(
                assembly.environment
            )
        self.environment_parameters = (
            None if self.environment is None else self.environment.force_parameters(ar)
        )
        parameters = assembly.parameter_enclosure
        self.positions, self.specific, rotations = [], [], []
        for index, element in enumerate(assembly.elements):
            if parameters is None:
                position = ar.vector(IntervalBox.point(element.position_body_m))
                specific = ar.vector(IntervalBox.point(element.inertia_per_kg_m2.flat))
            else:
                position = ar.vector(parameters["position_body_m"][index])
                specific = ar.vector(parameters["inertia_per_kg_m2"][index])
                rotation = ar.vector(parameters["rotation_element_to_assembly"][index])
                rotations.append(
                    tuple(
                        tuple(rotation[3 * i + j] for j in range(3)) for i in range(3)
                    )
                )
            self.positions.append(position)
            self.specific.append(
                tuple(tuple(specific[3 * i + j] for j in range(3)) for i in range(3))
            )
        zero = tuple(ar.scalar(0) for _ in range(3))
        self.forces = [zero for _ in assembly.elements]
        self.moments_at_origin = [zero for _ in assembly.elements]
        self.flow = [Fraction(0) for _ in assembly.elements]
        from orbexa.mission.attached.assembly.model import STANDARD_GRAVITY

        for command, nozzle in zip(commands, nozzles):
            k = nozzle.owner_index
            direction = tuple(map(ar.scalar, nozzle.direction_body))
            origin = tuple(map(ar.scalar, nozzle.position_body_m))
            if parameters is not None:
                # Nozzle installation coordinates are expressed in the actual
                # constituent bus, so uncertain capture geometry rotates them. The
                # exact inverse of the nominal mounting keeps the declared nozzle
                # inside the set; a rounded transpose does not.
                element = assembly.elements[k]
                to_element = inverse3(
                    tuple(
                        tuple(map(ar.scalar, row))
                        for row in element.rotation_element_to_assembly
                    )
                )
                lever = subtract(origin, tuple(map(ar.scalar, element.position_body_m)))
                direction = matvec(rotations[k], matvec(to_element, direction))
                origin = add(
                    self.positions[k], matvec(rotations[k], matvec(to_element, lever))
                )
            force = scale(ar.scalar(command), direction)
            self.forces[k] = add(self.forces[k], force)
            self.moments_at_origin[k] = add(
                self.moments_at_origin[k], cross(origin, force)
            )
            self.flow[k] += abs(Fraction(float(command))) / (
                Fraction(nozzle.specific_impulse_s) * Fraction(STANDARD_GRAVITY)
            )

    def mass_properties(self, fuel, members=None):
        """Return interval mass properties for the given fuel set.

        Inputs: fuel, interval fuel_kg per element; members, indices of the elements
        that count, None for the whole assembly.
        Outputs: (masses, total, center, offsets, inertia) with inertia about the
        center of mass in body axes.
        Raises _ProofUnresolved if the total mass is not provably positive.
        """
        ar = self.ar
        elements = self.assembly.elements
        members = range(len(elements)) if members is None else members
        masses = tuple(ar.scalar(elements[k].dry_mass_kg) + fuel[k] for k in members)
        positions = [self.positions[k] for k in members]
        specifics = [self.specific[k] for k in members]
        total = sum(masses)
        if not total > 0:
            raise _ProofUnresolved("assembly mass set is not positive")
        center = tuple(
            sum(m * p[j] for m, p in zip(masses, positions)) / total for j in range(3)
        )
        offsets = tuple(subtract(p, center) for p in positions)
        squares = [tuple(map(ar.square, offset)) for offset in offsets]
        inertia = tuple(
            tuple(
                sum(
                    m
                    * (
                        specific[i][j]
                        + (
                            sum(squared[k] for k in range(3) if k != i)
                            if i == j
                            else -offset[i] * offset[j]
                        )
                    )
                    for m, specific, offset, squared in zip(
                        masses, specifics, offsets, squares
                    )
                )
                for j in range(3)
            )
            for i in range(3)
        )
        return masses, total, center, offsets, inertia

    def deplete(self, values, amount):
        """Exact finite COM-coordinate change without interval cancellation."""
        ar = self.ar
        old = values[13:]
        _, total, center, _, _ = self.mass_properties(old)
        changes = tuple(-ar.scalar(amount * rate) for rate in self.flow)
        new = tuple(a + b for a, b in zip(old, changes))
        if any(ar.box((value,)).lower[0] < 0 for value in new):
            raise _ProofUnresolved(
                "carried assembly tank set cannot support the held command"
            )
        new_total = total + sum(changes)
        shift = tuple(
            sum(dm * (p[j] - center[j]) for dm, p in zip(changes, self.positions))
            / new_total
            for j in range(3)
        )
        rotation = quaternion_rotation(values[6:10])
        return (
            add(values[:3], matvec(rotation, shift))
            + add(values[3:6], matvec(rotation, cross(values[10:13], shift)))
            + values[6:13]
            + new
        )

    def evaluate(self, values, mass_properties):
        """Return the packed-state time derivative over an interval state set.

        ``mass_properties`` is the result of that method for the fuel in ``values``.

        Includes central gravity, held nozzle force and torque, optional environment
        differences about a common reference, and optional gravity gradient. The fuel
        derivative is zero (fuel changes only in deplete).

        Raises _ProofUnresolved if the mass set is not positive or the position set
        includes the origin.
        """
        ar, assembly = self.ar, self.assembly
        p, v, q, w, fuel = (
            values[:3],
            values[3:6],
            values[6:10],
            values[10:13],
            values[13:],
        )
        masses, total, center, offsets, inertia = mass_properties
        rotation = quaternion_rotation(q)
        radius2 = sum(ar.square(x) for x in p)
        if not radius2 > 0:
            raise _ProofUnresolved(
                "assembly orbital set includes the gravity singularity"
            )
        radius = radius2.sqrt()
        zero = tuple(ar.scalar(0) for _ in range(3))
        force = tuple(sum(local[j] for local in self.forces) for j in range(3))
        moment_origin = tuple(
            sum(local[j] for local in self.moments_at_origin) for j in range(3)
        )
        torque = subtract(moment_origin, cross(center, force))
        common_extra = zero
        if self.environment is not None:
            # A virtual reference on the same typed model/parameters. The
            # current fixed-mass COM identity sum(m_i*r_i)=0 removes its
            # torque exactly; it is not a relocated or sensed spacecraft.
            common_extra = self.environment.evaluate(
                assembly.elements[0].name,
                p,
                v,
                ar,
                self.environment_parameters,
            )
            for k, (element, mass, offset) in enumerate(
                zip(assembly.elements, masses, offsets)
            ):
                position = add(p, matvec(rotation, offset))
                velocity = add(v, matvec(rotation, cross(w, offset)))
                extra = self.environment.evaluate(
                    element.name,
                    position,
                    velocity,
                    ar,
                    self.environment_parameters,
                )
                local = scale(
                    mass, matvec(transpose(rotation), subtract(extra, common_extra))
                )
                force = add(force, local)
                torque = add(torque, cross(offset, local))
        if assembly.gravity_gradient:
            radial = matvec(transpose(rotation), scale(1 / radius, p))
            torque = add(
                torque,
                scale(
                    3 * ar.scalar(assembly.mu_m3_s2) / radius**3,
                    cross(radial, matvec(inertia, radial)),
                ),
            )
        linear = add(
            add(scale(-ar.scalar(assembly.mu_m3_s2) / radius**3, p), common_extra),
            scale(1 / total, matvec(rotation, force)),
        )
        qdot = scale(
            ar.scalar(Fraction(1, 2)), quaternion_product(q, (*w, ar.scalar(0)))
        )
        angular = matvec(
            inverse3(inertia), subtract(torque, cross(w, matvec(inertia, w)))
        )
        return v + linear + qdot + angular + tuple(ar.scalar(0) for _ in fuel)


@dataclass(frozen=True)
class AssemblyFlowEncloser:
    """Encloses a held-command flow of the assembly with interval Picard steps.

    precision_bits sets Arb precision; max_step_s, max_substeps and
    max_picard_iterations bound the work per hold.
    """

    precision_bits: int = 128
    max_step_s: float = 0.05
    max_substeps: int = 4096
    max_picard_iterations: int = 24

    def bound(self, *, assembly, state, propulsion, commands_n, duration_s):
        """Return a certificate enclosing the held flow from the carried start set.

        Each integration step of the assembly is split into half-depletion, Picard
        inclusion substeps and half-depletion, matching the numerical integrator.

        Inputs: assembly; state with a carried enclosure; propulsion; commands_n, one
        physical command per thruster (N); duration_s, hold time (s).
        Outputs: AssemblyFlowCertificate with status "PROVEN", "UNAVAILABLE" (flint
        missing) or "UNRESOLVED" (budget, domain or arithmetic failure; reason holds
        the message).
        Raises ValueError for a non-positive hold, a missing start set, a changed
        parameter fingerprint, a start set omitting the numerical state, commands of
        the wrong shape or non-finite, or a command above a nozzle max_force_n.
        """
        h = Fraction(float(duration_s))
        if h <= 0 or state.enclosure is None:
            raise ValueError(
                "Carried assembly flow requires a positive hold and an explicit start set"
            )
        initial = state.enclosure.box
        parameter_id = assembly_parameter_fingerprint(assembly)
        if state.enclosure.parameter_fingerprint != parameter_id:
            raise ValueError(
                "Carried assembly geometry/environment declaration changed"
            )
        if not initial.contains(IntervalBox.point(packed_state(state))):
            raise ValueError(
                "Carried assembly start set omits its numerical representative"
            )
        commands = np.asarray(commands_n, dtype=float)
        if commands.shape != (len(propulsion.thrusters),) or np.any(
            ~np.isfinite(commands)
        ):
            raise ValueError(
                "Carried assembly propagation needs complete physical nozzle commands"
            )
        if any(
            abs(command) > nozzle.max_force_n
            for command, nozzle in zip(commands, propulsion.thrusters)
        ):
            raise ValueError("Carried assembly command exceeds the declared hardware")
        context = {
            "physical_graph": "All supplied-state physical quaternions are unit; qdot preserves that graph. For every uncertain fixed-mass member family, center=sum(m_i*p_i)/sum(m_i) and r_i=p_i-center imply sum(m_i*r_i)=0. Unchanged half-depletion maps reform that same identity at their actual new masses.",
            "common_environment_reference": "Same typed environment and parameters evaluated at the virtual assembly COM with the first member drag law/fuel; every actual body retains its own position, velocity, fuel and drag law. The reference and every body must pass their declared force domains.",
            "exact_start_time_s": str(state.enclosure.exact_time_s),
            "parameter_fingerprint": parameter_id,
            "commands_n": commands.tolist(),
            "propulsion": propulsion.to_dict(),
            "max_step_s": self.max_step_s,
            "max_substeps": self.max_substeps,
            "max_picard_iterations": self.max_picard_iterations,
            "precision_bits": self.precision_bits,
        }
        try:
            import flint

            with _ARB_LOCK, flint.ctx.workprec(self.precision_bits):
                ar = _ArbArithmetic(flint)
                model = _AssemblyField(assembly, propulsion.thrusters, commands, ar)
                # Match the actual Strang depletion boundaries. Further
                # Picard subdivisions do not introduce extra fuel jumps.
                count = max(1, int(np.ceil(float(h) / assembly.max_integration_step_s)))
                dt = h / count
                subcount = max(1, int(-(-dt // Fraction(self.max_step_s))))
                if count * subcount > self.max_substeps:
                    raise _ProofUnresolved(
                        "full assembly flow exceeds its finite substep budget"
                    )
                endpoint, swept, iterations = initial, initial, 0
                for _ in range(count):
                    endpoint = ar.box(model.deplete(ar.vector(endpoint), dt / 2))
                    swept = swept.hull(endpoint)
                    step = dt / subcount
                    for _ in range(subcount):
                        start = ar.vector(endpoint)
                        trial = IntervalBox(
                            tuple(x - Fraction(1, 10**18) for x in endpoint.lower),
                            tuple(x + Fraction(1, 10**18) for x in endpoint.upper),
                        )
                        tanks = None
                        for _ in range(self.max_picard_iterations):
                            iterations += 1
                            values = ar.vector(trial)
                            # The fuel is constant between the depletion steps.
                            if tanks != trial.slice(13, trial.dimension):
                                tanks = trial.slice(13, trial.dimension)
                                properties = model.mass_properties(values[13:])
                            field = model.evaluate(values, properties)
                            image = ar.box(
                                add(start, scale(ar.interval((0, step)), field))
                            )
                            selected = tuple(
                                not (a < c and d < b)
                                for a, b, c, d in zip(
                                    trial.lower, trial.upper, image.lower, image.upper
                                )
                            )
                            if not any(selected):
                                endpoint = ar.box(
                                    add(start, scale(ar.scalar(step), field))
                                )
                                # Each independently outward endpoint cover
                                # intersects the already proved whole-flow set.
                                from orbexa.mission.contact.dynamics.rotation import (
                                    intersect,
                                )

                                endpoint = intersect(endpoint, trial)
                                swept = swept.hull(trial)
                                break
                            # Keep the inherited uncertainty and enlarge only
                            # the uncovered Picard image excess. The same
                            # strict inclusion condition decides the proof.
                            trial = trial.grown_past(image, Fraction(1, 10**18))
                        else:
                            raise _ProofUnresolved(
                                "full assembly Picard inclusion exceeded its finite budget"
                            )
                    endpoint = ar.box(model.deplete(ar.vector(endpoint), dt / 2))
                    swept = swept.hull(endpoint)
                context.update(
                    proved_substeps=count * subcount, picard_iterations=iterations
                )
                return AssemblyFlowCertificate(
                    "PROVEN",
                    "complete_held_flow_from_carried_set",
                    context,
                    initial,
                    h,
                    endpoint,
                    swept,
                )
        except ImportError:
            return AssemblyFlowCertificate(
                "UNAVAILABLE", "arb_backend_unavailable", context, initial, h
            )
        except (_ProofUnresolved, ArithmeticError, ValueError) as error:
            return AssemblyFlowCertificate(
                "UNRESOLVED", str(error), context, initial, h
            )
