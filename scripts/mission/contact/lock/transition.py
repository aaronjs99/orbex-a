"""transition.py: Finite, load-bounded closure of the engaged fleet's residual relative twist.

The declared active positioners brake relative material coordinates over a
positive duration. Newton--Euler reactions and their work are integrated;
there is no velocity impulse at the final rigid coordinate change. This is
a representative mechanical servo model, not a qualified adhesive device.

At the start, an ideal strain clamp traps the compliant pad's existing internal
elastic energy. The ensuing active articulated-joint law replaces the passive
spring law; it does not pretend that a spring's energy stays constant while
its original deformation changes. The trapped energy is retained as a separate
constant inventory through the rigid stages. Clamp strength, servo tracking,
flexure and material realization remain mechanism assumptions.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
from dataclasses import asdict, dataclass, replace
from fractions import Fraction
from types import SimpleNamespace

import numpy as np
from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _ArbArithmetic,
    _ProofUnresolved,
)
from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest, fingerprint, text_digest
from orbexa.mission.contact.enclosure import ContactStepEncloser
from orbexa.mission.contact.lock.chart import positioner_motion
from orbexa.proofs.numerics.rigid_interval import (
    add,
    cross,
    inverse3,
    matvec,
    norm_upper,
    normalized_quaternion,
    quaternion_conjugate,
    quaternion_product,
    quaternion_rotation,
    scale,
    subtract,
    transpose,
)


def _matrix(flat):
    """Reshape nine row-major entries into a 3x3 tuple of tuples."""
    return tuple(tuple(flat[3 * i + j] for j in range(3)) for i in range(3))


def _matmul(left, right):
    """Return the product of two 3x3 nested-tuple matrices."""
    return tuple(
        tuple(sum(a * b for a, b in zip(row, column)) for column in transpose(right))
        for row in left
    )


def _skew(value):
    """Return the skew-symmetric cross-product matrix of a 3-vector."""
    x, y, z = value
    return ((0, -z, y), (z, 0, -x), (-y, x, 0))


def _dot(left, right):
    """Return the sum of products of two equal-length sequences."""
    return sum(a * b for a, b in zip(left, right))


def _box(value):
    """Return an `IntervalBox` from a serialized box, preferring exact bounds.

    Uses `exact_lower` and `exact_upper` when present, otherwise `lower` and
    `upper`."""
    return IntervalBox(
        value.get("exact_lower", value["lower"]),
        value.get("exact_upper", value["upper"]),
    )


def _source_manifest():
    """Return the SHA-256 hex digest of each source file the lock evidence depends on.

    Keys are package-relative paths under `PACKAGE_ROOT`."""
    root = PACKAGE_ROOT
    names = (
        "mission/contact/lock/transition.py",
        "mission/contact/enclosure.py",
        "mission/contact/dynamics/strain.py",
        "mission/contact/dynamics/rotation.py",
        "mission/contact/dynamics/wrench.py",
        "mission/contact/dynamics/state.py",
        "mission/contact/contracts.py",
        "mission/contact/capture.py",
        "proofs/numerics/rigid_interval.py",
        "mission/contact/lock/chart.py",
        "mission/lifecycle/environment/enclosure.py",
        "mission/lifecycle/environment/point.py",
        "common/intervals.py",
        "proofs/reachability.py",
        "models/dynamics/reference_frame.py",
        "models/dynamics/relative.py",
        "models/geometry/composite.py",
        "common/layout.py",
    )
    return {name: file_digest(root / name) for name in names}


def _pad_inventory(contact, count):
    """Return the trapped pad energy, strain and rest inventory from a contact result.

    Reads the carried contact potential enclosure and the final strain and
    rest sets from `contact.audit`.
    Raises ValueError if the energy set is missing, not a nonnegative scalar,
    or if the strain or rest sets are missing, not one per chaser, or have
    the wrong dimensions."""
    energy = contact.audit.get("final_contact_potential_enclosure_j")
    if not isinstance(energy, dict):
        raise ValueError(  # noqa: TRY004 - refused input is a ValueError
            "Finite lock requires the carried whole-set stored pad-energy inventory"
        )
    energy = _box(energy)
    if energy.dimension != 1 or energy.lower[0] < 0:
        raise ValueError("Stored pad-energy inventory must be a nonnegative scalar set")
    continuous = contact.audit["continuous_enclosure"]
    strains, rests = (
        continuous.get("final_strain_sets"),
        continuous.get("final_rest_sets"),
    )
    if (
        not isinstance(strains, (list, tuple))
        or not isinstance(rests, (list, tuple))
        or len(strains) != count
        or len(rests) != count
    ):
        raise ValueError(
            "Finite lock requires every pad's complete carried strain and rest support"
        )
    for strain, rest in zip(strains, rests):
        if not isinstance(strain, dict) or _box(strain).dimension != 7:
            raise ValueError(
                "A trapped pad strain needs three displacement and four quaternion coordinates"
            )
        if not isinstance(rest, dict) or set(rest) != {"position", "quaternion"}:
            raise ValueError(
                "A trapped pad rest needs its complete position and quaternion supports"
            )
        if (
            _box(rest["position"]).dimension != 3
            or _box(rest["quaternion"]).dimension != 4
        ):
            raise ValueError("A trapped pad rest has invalid coordinate dimensions")
    return {
        "energy_j": energy.as_dict(),
        "strain_sets": copy.deepcopy(strains),
        "uncertain_rest_sets": copy.deepcopy(rests),
        "constitutive_rule": "Existing compliant internal strains are trapped unchanged as independent energy/strain inventory during the ideal active joint phase and subsequent rigid motion",
    }


class ContactHistoryProvenance:
    """Seal of the clocks and the history that a finite lock takes from its contact.

    A synthetic initial graph must declare that scope explicitly.
    """

    def __init__(self, contact, started):
        """Hold the contact result and the physical start time (s) of the lock."""
        self.contact, self.started = contact, started
        self.continuous = contact.audit["continuous_enclosure"]
        self.last = self.continuous["step_records"][-1]
        self.chain = self.continuous.get("proof_chain_sha256")
        self.boundary = contact.final_target.time_s

    def as_dict(self):
        """Return the seal with its identity.

        Raises ValueError when a clock, a proof hash or the declared scope disagrees.
        """
        elapsed = self._elapsed()
        declared = {
            "exact_accepted_duration_s": str(elapsed),
            "contact_proof_chain_sha256": self.chain,
            "last_contact_proof_sha256": self.last.get("proof_sha256"),
            "physical_boundary_time_s": self.boundary,
            "terminal_boundary_identity": self.continuous.get(
                "boundary_transfer", {}
            ).get("identity"),
            "physical_source_receipt": copy.deepcopy(
                self.continuous.get("full_evidence_reference")
            ),
        }
        if self.continuous.get("history_scope") == "supplied_initial_graph_fixture":
            declared.update(self._supplied_graph())
        else:
            declared.update(self._acquired_history(elapsed))
        declared["identity"] = fingerprint(declared)
        return declared

    def _elapsed(self):
        """Return the exact contact duration (s) after checking the endpoint clocks."""
        if (
            not np.isfinite(self.started)
            or self.started != self.boundary
            or any(
                state.time_s != self.started
                for state in self.contact.final_chasers.values()
            )
        ):
            raise ValueError(
                "Finite lock start must equal every carried contact physical endpoint clock"
            )
        elapsed = Fraction(self.continuous["exact_accepted_duration_s"])
        if elapsed < 0:
            raise ValueError("A carried contact duration cannot be negative")
        return elapsed

    def _supplied_graph(self):
        """Return the fields of a caller-supplied initial graph."""
        if self.chain is not None:
            raise ValueError(
                "A supplied initial graph fixture cannot claim an acquired contact chain"
            )
        return {
            "scope": "Explicit caller-supplied initial physical/auxiliary graph fixture; no acquired-contact history is claimed",
            "supplied_graph_identity": fingerprint(
                {
                    "initial": self.continuous["final_set"],
                    "gaps": self.continuous.get("final_gap_sets"),
                    "strains": self.continuous.get("final_strain_sets"),
                    "rests": self.continuous.get("final_rest_sets"),
                    "numerical": self.last["numerical_endpoint"],
                }
            ),
        }

    def _acquired_history(self, elapsed):
        """Return the fields of a contact history acquired over ``elapsed`` seconds."""
        if self.continuous.get("history_scope") not in (
            None,
            "acquired_contact_history",
        ) or not self._is_identity(self.chain):
            raise ValueError(
                "Acquired contact history requires a valid complete chain identity; fixture scope must be explicit"
            )
        proof = self._last_proof(elapsed)
        return {
            "scope": "Value seal of the original same-event contact history; independent full-chain/source verification remains a separate evidence obligation",
            "physical_contact_origin_time_s": self._origin(elapsed),
            "physical_clock_rule": "ContactFleet.snapshot: original float origin + float(exact accepted duration); exact binary-float equality required",
            "last_contact_source_files": copy.deepcopy(proof["source_files"]),
        }

    def _last_proof(self, elapsed):
        """Return the last step proof after checking its hash and end time."""
        proof = self.last.get("proof")
        if (
            not isinstance(proof, dict)
            or not self._is_identity(self.last.get("proof_sha256"))
            or fingerprint(proof) != self.last["proof_sha256"]
        ):
            raise ValueError(
                "Acquired contact history requires its exact last complete proof body/hash"
            )
        if (
            Fraction(self.last["exact_end_time_s"]) != elapsed
            or Fraction(proof["context"]["time_s"])
            + Fraction(proof["context"]["duration_s"])
            != elapsed
        ):
            raise ValueError(
                "Acquired contact history has inconsistent exact endpoint clocks"
            )
        return proof

    def _origin(self, elapsed):
        """Return the physical time (s) of the first sample after checking the clocks."""
        history = self.contact.history
        if not history:
            raise ValueError(
                "Acquired contact history requires its original physical clock origin"
            )
        origin = history[0]["time_s"]
        if (
            not np.isfinite(origin)
            or origin + float(elapsed) != self.boundary
            or history[-1]["time_s"] != self.boundary
            or any(
                row["target"]["time_s"] != row["time_s"]
                for row in (history[0], history[-1])
            )
            or self.contact.audit.get("elapsed_s", float(elapsed)) != float(elapsed)
        ):
            raise ValueError(
                "Acquired contact physical clocks disagree with the original float-mapped exact duration"
            )
        return origin

    @staticmethod
    def _is_identity(value):
        """Return whether a value is a lowercase SHA-256 hex digest."""
        return (
            isinstance(value, str)
            and len(value) == 64
            and all(c in "0123456789abcdef" for c in value)
        )


def _planned_outputs(audit):
    """Remove and return the planned-output entries from an audit dictionary.

    Only the listed keys that are present are popped; the audit is mutated."""
    names = (
        "final_set",
        "swept",
        "rigid_state_set",
        "rigid_parameter_sets",
        "integrated_absolute_interface_work_upper_j",
        "internal_mechanical_work_j",
        "external_com_frame_work_j",
        "internal_mechanical_work_enclosure_j",
        "external_com_frame_work_enclosure_j",
        "final_com_frame_kinetic_energy_j",
        "internal_absorbed_mechanical_work_j",
        "energy_balance_residual_j",
        "accepted_generalized_state_set",
        "accepted_numerical_generalized_state",
        "pad_transfer_upper",
        "relative_momentum_upper",
    )
    return {name: audit.pop(name) for name in names if name in audit}


_PAD_INTEGRALS = {
    "force_n": "force_impulse_n_s",
    "moment_nm": "moment_impulse_nm_s",
    "positioner_power_w": "absolute_work_j",
}


def _pad_transfer(records):
    """Bound the load and the momentum that each pad carries over accepted steps.

    A step proof bounds the pad load everywhere on the step, so the step duration
    times that bound is a bound on the magnitude of the integral over the step.

    Inputs: `records` are accepted step records with exact start and end times (s)
    and the member upper bounds of the step checks.
    Outputs: audit fields with exact rationals as strings. `pad_transfer_upper` gives
    each member the peak of every check and the integral bounds of pad force (N s),
    pad couple about the surface point (N m s) and positioner power (J);
    `integrated_absolute_interface_work_upper_j` sums the work bounds.
    """
    members = {}
    for record in records:
        duration = Fraction(record["exact_end_time_s"]) - Fraction(
            record["exact_start_time_s"]
        )
        for key, bounds in record["checks"]["member_upper"].items():
            row = members.setdefault(key, {})
            for name, bound in bounds.items():
                value = Fraction(bound)
                row["peak_" + name] = max(value, row.get("peak_" + name, value))
                if name in _PAD_INTEGRALS:
                    total = _PAD_INTEGRALS[name]
                    row[total] = row.get(total, 0) + duration * value
    work = sum((row["absolute_work_j"] for row in members.values()), Fraction(0))
    return {
        "pad_transfer_upper": {
            key: {name: str(value) for name, value in row.items()}
            for key, row in members.items()
        },
        "integrated_absolute_interface_work_upper_j": str(work),
    }


class _LockField:
    """Interval dynamics of the prescribed finite lock in an initial-relative chart.

    Builds relative positions, velocities, spins and attitude increments of
    every body from an initial state box and evaluates the Newton-Euler
    reactions, work and kinematics under the braking profile
    f(t)=t-t^2/(2T)."""

    def __init__(self, fleet, options, initial, environment, ar, initial_gap_sets=None):
        """Derive initial relative kinematics, momenta and tip anchors.

        Inputs: `initial` is the complete carried contact endpoint box;
        `initial_gap_sets`, if given, supplies one scalar gap box (m) per chaser
        that is intersected with the geometric gap; `environment`, if given, is
        converted to a nonlinear environment enclosure; `ar` is the Arb
        arithmetic.
        Raises ValueError if the gap sets are not one scalar per chaser, and
        `_ProofUnresolved` if a carried gap contradicts the lock geometry."""
        self.fleet, self.o, self.ar = fleet, options, ar
        values = ar.vector(initial)
        n = fleet.body_count
        body = [values[6 + 14 * k : 6 + 14 * (k + 1)] for k in range(n)]
        tips = [
            values[6 + 14 * n + 6 * k : 6 + 14 * n + 6 * (k + 1)] for k in range(n - 1)
        ]
        self.fuel = tuple(row[13] for row in body)
        self.masses = tuple(
            ar.scalar(dry) + fuel for dry, fuel in zip(fleet.dry, self.fuel)
        )
        self.mass = sum(self.masses)
        self.specific = tuple(
            tuple(tuple(ar.scalar(x) for x in row) for row in matrix)
            for matrix in fleet.specific
        )
        self.isotropic = tuple(
            all(
                matrix[i, j] == (matrix[0, 0] if i == j else 0)
                for i in range(3)
                for j in range(3)
            )
            for matrix in fleet.specific
        )
        q0 = normalized_quaternion(body[0][6:10], ar)
        r0 = quaternion_rotation(q0)
        self.positions = tuple(
            matvec(transpose(r0), subtract(row[:3], body[0][:3])) for row in body
        )
        center = scale(
            1 / self.mass,
            tuple(
                sum(m * p[j] for m, p in zip(self.masses, self.positions))
                for j in range(3)
            ),
        )
        offsets = tuple(subtract(position, center) for position in self.positions)
        # conj(q0)*q0 is exactly the identity on the physical unit graph.
        # Subsequent target-relative motion is still propagated normally.
        quaternions = (
            (ar.scalar(0), ar.scalar(0), ar.scalar(0), ar.scalar(1)),
        ) + tuple(
            quaternion_product(
                quaternion_conjugate(q0), normalized_quaternion(row[6:10], ar)
            )
            for row in body[1:]
        )
        rotations = tuple(quaternion_rotation(q) for q in quaternions)
        inertias = self.element_inertias(rotations)
        inertia = self.inertia(offsets, inertias)
        base_spin = tuple(body[0][10:13])
        relative_velocity = ((ar.scalar(0),) * 3,) + tuple(
            subtract(
                matvec(transpose(r0), subtract(row[3:6], body[0][3:6])),
                cross(base_spin, position),
            )
            for row, position in zip(body[1:], self.positions[1:])
        )
        relative_spin = ((ar.scalar(0),) * 3,) + tuple(
            subtract(matvec(rotation, row[10:13]), base_spin)
            for rotation, row in zip(rotations[1:], body[1:])
        )
        relative_average = scale(
            1 / self.mass,
            tuple(
                sum(m * v[j] for m, v in zip(self.masses, relative_velocity))
                for j in range(3)
            ),
        )
        angular = tuple(
            sum(
                matvec(local, spin)[j] + m * cross(offset, v)[j]
                for local, spin, m, offset, v in zip(
                    inertias, relative_spin, self.masses, offsets, relative_velocity
                )
            )
            for j in range(3)
        )
        delta_spin = matvec(inverse3(inertia), angular)
        common = add(base_spin, delta_spin)
        self.relative_velocity = tuple(
            subtract(subtract(v, relative_average), cross(delta_spin, offset))
            for v, offset in zip(relative_velocity, offsets)
        )
        self.relative_spin = tuple(subtract(spin, delta_spin) for spin in relative_spin)
        self.initial_offsets, self.initial_inertias = offsets, inertias
        self.tip_anchors = tuple(
            matvec(
                transpose(rotations[0]),
                subtract(
                    add(
                        self.positions[k + 1],
                        matvec(
                            rotations[k + 1],
                            add(tuple(map(ar.scalar, fleet.mounts[k])), tips[k][:3]),
                        ),
                    ),
                    self.positions[0],
                ),
            )
            for k in range(n - 1)
        )
        if initial_gap_sets is not None and len(initial_gap_sets) != fleet.chaser_count:
            raise ValueError("Finite lock needs one carried scalar gap per member")
        self.initial_gaps = []
        for k, anchor in enumerate(self.tip_anchors):
            normal = tuple(map(ar.scalar, fleet.normals[k]))
            derived = ar.box(
                (
                    _dot(
                        subtract(anchor, tuple(map(ar.scalar, fleet.anchors[k]))),
                        normal,
                    ),
                )
            )
            if initial_gap_sets is not None:
                supplied = _box(initial_gap_sets[k])
                if supplied.dimension != 1:
                    raise ValueError("A carried finite-lock gap must be scalar")
                lo, hi = (
                    max(derived.lower[0], supplied.lower[0]),
                    min(derived.upper[0], supplied.upper[0]),
                )
                if lo > hi:
                    raise _ProofUnresolved(
                        "Carried contact gap contradicts complete lock geometry"
                    )
                derived = IntervalBox((lo,), (hi,))
            self.initial_gaps.append(ar.interval((derived.lower[0], derived.upper[0])))
        self.tip_anchor_velocity = []
        for k in range(n - 1):
            j = k + 1
            lever = matvec(
                rotations[j], add(tuple(map(ar.scalar, fleet.mounts[k])), tips[k][:3])
            )
            velocity = add(
                add(relative_velocity[j], cross(relative_spin[j], lever)),
                matvec(rotations[j], tips[k][3:]),
            )
            self.tip_anchor_velocity.append(matvec(transpose(rotations[0]), velocity))
        absolute_center = add(
            values[:3],
            scale(
                1 / self.mass,
                tuple(
                    sum(m * row[j] for m, row in zip(self.masses, body))
                    for j in range(3)
                ),
            ),
        )
        absolute_velocity = add(
            values[3:6],
            scale(
                1 / self.mass,
                tuple(
                    sum(m * row[j + 3] for m, row in zip(self.masses, body))
                    for j in range(3)
                ),
            ),
        )
        self.initial_relative_quaternions = quaternions
        self.initial_relative_rotations = rotations
        self.initial_positioners = tuple((tip[:3], tip[3:]) for tip in tips)
        identity = (ar.scalar(0), ar.scalar(0), ar.scalar(0), ar.scalar(1))
        self.initial = (
            absolute_center
            + absolute_velocity
            + q0
            + common
            + identity * n
            + (ar.scalar(0), ar.scalar(0))
        )
        self.environment = None
        if environment is not None:
            from orbexa.mission.lifecycle.environment.enclosure import (
                NonlinearEnvironmentEnclosure,
            )

            self.environment = NonlinearEnvironmentEnclosure.from_environment(
                environment
            )
        self.environment_parameters = (
            None if self.environment is None else self.environment.force_parameters(ar)
        )

    def element_inertias(self, rotations):
        # Exact isotropy is an SO(3) identity, not a numerical tolerance.
        """Return each body's inertia matrix for the given rotations.

        Isotropic bodies keep their specific inertia scaled by mass without
        rotation."""
        return tuple(
            tuple(tuple(m * x for x in row) for row in specific)
            if isotropic
            else _matmul(
                _matmul(rotation, tuple(tuple(m * x for x in row) for row in specific)),
                transpose(rotation),
            )
            for rotation, specific, m, isotropic in zip(
                rotations, self.specific, self.masses, self.isotropic
            )
        )

    def inertia(self, offsets, inertias):
        """Return the total inertia matrix of all bodies about the assembly COM.

        Inputs: `offsets` are body positions relative to the COM and `inertias`
        the per-body inertia matrices (parallel-axis terms are added)."""
        ar = self.ar
        return tuple(
            tuple(
                sum(
                    local[i][j]
                    + m
                    * (
                        sum(ar.square(r[k]) for k in range(3) if k != i)
                        if i == j
                        else -r[i] * r[j]
                    )
                    for local, m, r in zip(inertias, self.masses, offsets)
                )
                for j in range(3)
            )
            for i in range(3)
        )

    def shape(self, time, values):
        """Return the prescribed motion profile quantities at a time in the lock.

        Outputs: `(f, g, gd, offsets, velocities, accelerations, quaternions,
        rotations, inertias)`, where f(t)=t-t^2/(2T), g=1-t/T and gd=-1/T for
        lock duration T, the offsets and velocities follow the initial relative
        motion scaled by f and g, and the attitudes combine the state's
        increment quaternions with the initial relative attitudes."""
        ar, n = self.ar, self.fleet.body_count
        duration = ar.scalar(self.o.lock_duration_s)
        f, g, gd = (
            time - time * time / (2 * duration),
            1 - time / duration,
            -1 / duration,
        )
        # The initial momentum decomposition gives sum(m*r0)=sum(m*u)=0
        # exactly on the retained physical graph. Reusing those identities
        # avoids subtracting unrelated copies of an already-zero COM shift.
        offsets = tuple(
            add(x, scale(f, u))
            for x, u in zip(self.initial_offsets, self.relative_velocity)
        )
        velocities = tuple(scale(g, u) for u in self.relative_velocity)
        accelerations = tuple(scale(gd, u) for u in self.relative_velocity)
        increments = tuple(values[13 + 4 * k : 17 + 4 * k] for k in range(n))
        quaternions = tuple(
            quaternion_product(increment, initial)
            for increment, initial in zip(increments, self.initial_relative_quaternions)
        )
        rotations = tuple(
            _matmul(quaternion_rotation(increment), initial)
            for increment, initial in zip(increments, self.initial_relative_rotations)
        )
        inertias = self.element_inertias(rotations)
        return (
            f,
            g,
            gd,
            offsets,
            velocities,
            accelerations,
            quaternions,
            rotations,
            inertias,
        )

    def relative_momentum(self, time, values):
        """Bound each body's momentum relative to the rigid motion of the assembly.

        This is the momentum the lock still has to remove at `time`, and the jump
        that a rigid coordinate change at `time` would impose.

        Inputs: `time` is the elapsed lock time (s); `values` is the lock state.
        Outputs: upper bounds as strings, keyed by "target" and the member ids:
        `linear_kg_m_s` and `angular_kg_m2_s` about the body's own center of mass.
        """
        ar = self.ar
        _, g, _, _, velocities, _, _, _, inertias = self.shape(time, values)
        names = ("target", *(member.id for member in self.fleet.members))
        return {
            name: {
                "linear_kg_m_s": str(norm_upper(scale(mass, velocity), ar)),
                "angular_kg_m2_s": str(norm_upper(matvec(inertia, scale(g, spin)), ar)),
            }
            for name, mass, velocity, inertia, spin in zip(
                names, self.masses, velocities, inertias, self.relative_spin
            )
        }

    def evaluate(self, time, values):
        """Return the interval state derivative and diagnostics at a time.

        Inputs: `time` is the elapsed lock time (s); `values` is the lock state
        (assembly COM position and velocity, target attitude quaternion, common
        spin, relative-attitude increment quaternions and two work scalars).
        Outputs: `(derivative, diag)`, where `diag` holds offsets, relative
        velocities, quaternions, rotations, pad forces and couples, g and gd."""
        ar, fleet = self.ar, self.fleet
        p, v, q, w = values[:3], values[3:6], values[6:10], values[10:13]
        _, g, gd, offsets, rdots, rddots, quaternions, rotations, inertias = self.shape(
            time, values
        )
        rotation = quaternion_rotation(q)
        inertias_dot = []
        for local, sigma, isotropic in zip(
            inertias, self.relative_spin, self.isotropic
        ):
            skew = _skew(scale(g, sigma))
            left, right = _matmul(skew, local), _matmul(local, skew)
            inertias_dot.append(
                tuple(
                    tuple(
                        ar.scalar(0) if isotropic else a - b
                        for a, b in zip(row, column)
                    )
                    for row, column in zip(left, right)
                )
            )
        inertia = self.inertia(offsets, inertias)
        inertia_dot = tuple(
            tuple(
                sum(
                    local[i][j]
                    + m
                    * ((2 * _dot(r, rd) if i == j else 0) - rd[i] * r[j] - r[i] * rd[j])
                    for local, m, r, rd in zip(
                        inertias_dot, self.masses, offsets, rdots
                    )
                )
                for j in range(3)
            )
            for i in range(3)
        )
        # h(0)=0 by the same exact initial angular-momentum solve, and
        # r(t)=r0+f*u implies sum(m*r x rdot)=g*sum(m*r0 x u).
        delta_inertias = tuple(
            tuple(
                tuple(a - b for a, b in zip(row, old))
                for row, old in zip(local, initial)
            )
            for local, initial in zip(inertias, self.initial_inertias)
        )
        remainder = tuple(
            sum(
                matvec(delta, sigma)[j]
                for delta, sigma in zip(delta_inertias, self.relative_spin)
            )
            for j in range(3)
        )
        internal_h = scale(g, remainder)
        internal_hdot = add(
            scale(gd, remainder),
            scale(
                g,
                tuple(
                    sum(
                        matvec(local, sigma)[j]
                        for local, sigma in zip(inertias_dot, self.relative_spin)
                    )
                    for j in range(3)
                ),
            ),
        )
        reference_radius2 = sum(ar.square(x) for x in p)
        if not reference_radius2 > 0:
            raise _ProofUnresolved(
                "finite lock COM set reaches the gravity singularity"
            )
        reference_gravity = scale(
            -ar.scalar(fleet.mu) / reference_radius2.sqrt() ** 3, p
        )
        external_forces, external_couples = [], []
        zero = tuple(ar.scalar(0) for _ in range(3))
        for k, (mass, offset, rdot, local) in enumerate(
            zip(self.masses, offsets, rdots, inertias)
        ):
            position = add(p, matvec(rotation, offset))
            velocity = add(v, matvec(rotation, add(cross(w, offset), rdot)))
            radius2 = sum(ar.square(x) for x in position)
            if not radius2 > 0:
                raise _ProofUnresolved(
                    "finite lock component set reaches the gravity singularity"
                )
            radius = radius2.sqrt()
            acceleration = subtract(
                scale(-ar.scalar(fleet.mu) / radius**3, position), reference_gravity
            )
            if self.environment is not None:
                name = "target" if k == 0 else fleet.members[k - 1].id
                acceleration = add(
                    acceleration,
                    self.environment.evaluate(
                        name,
                        position,
                        velocity,
                        ar,
                        self.environment_parameters,
                    ),
                )
            external_forces.append(
                scale(mass, matvec(transpose(rotation), acceleration))
            )
            radial = matvec(transpose(rotation), scale(1 / radius, position))
            external_couples.append(
                scale(
                    3 * ar.scalar(fleet.mu) / radius**3,
                    cross(radial, matvec(local, radial)),
                )
                if fleet.gravity_gradient
                else zero
            )
        total_force = tuple(
            sum(force[j] for force in external_forces) for j in range(3)
        )
        torque = tuple(
            sum(
                couple[j] + cross(offset, force)[j]
                for couple, offset, force in zip(
                    external_couples, offsets, external_forces
                )
            )
            for j in range(3)
        )
        angular = matvec(
            inverse3(inertia),
            subtract(
                subtract(subtract(torque, matvec(inertia_dot, w)), internal_hdot),
                cross(w, add(matvec(inertia, w), internal_h)),
            ),
        )
        acceleration = scale(1 / self.mass, total_force)
        forces, couples, power = [], [], ar.scalar(0)
        for (
            mass,
            offset,
            rdot,
            rddot,
            sigma,
            local,
            environment_force,
            environment_couple,
        ) in zip(
            self.masses,
            offsets,
            rdots,
            rddots,
            self.relative_spin,
            inertias,
            external_forces,
            external_couples,
        ):
            reaction = subtract(
                scale(
                    mass,
                    add(
                        acceleration,
                        add(
                            cross(angular, offset),
                            add(
                                cross(w, cross(w, offset)),
                                add(scale(ar.scalar(2), cross(w, rdot)), rddot),
                            ),
                        ),
                    ),
                ),
                environment_force,
            )
            spin = add(w, scale(g, sigma))
            spin_dot = add(angular, add(cross(w, scale(g, sigma)), scale(gd, sigma)))
            moment = subtract(
                add(matvec(local, spin_dot), cross(spin, matvec(local, spin))),
                environment_couple,
            )
            forces.append(reaction)
            couples.append(moment)
            power += _dot(reaction, rdot) + _dot(moment, scale(g, sigma))
        qdot = scale(
            ar.scalar(Fraction(1, 2)), quaternion_product(q, (*w, ar.scalar(0)))
        )
        relative_qdot = tuple(
            x
            for k, sigma in enumerate(self.relative_spin)
            for x in scale(
                ar.scalar(Fraction(1, 2)),
                quaternion_product(
                    (*scale(g, sigma), ar.scalar(0)), values[13 + 4 * k : 17 + 4 * k]
                ),
            )
        )
        external_power = sum(
            _dot(
                subtract(force, scale(mass, acceleration)), add(cross(w, offset), rdot)
            )
            + _dot(couple, add(w, scale(g, sigma)))
            for force, mass, offset, rdot, couple, sigma in zip(
                external_forces,
                self.masses,
                offsets,
                rdots,
                external_couples,
                self.relative_spin,
            )
        )
        derivative = (
            v
            + add(reference_gravity, matvec(rotation, acceleration))
            + qdot
            + angular
            + relative_qdot
            + (power, external_power)
        )
        diag = {
            "offsets": offsets,
            "rdots": rdots,
            "quaternions": quaternions,
            "rotations": rotations,
            "forces": forces,
            "couples": couples,
            "g": g,
            "gd": gd,
        }
        return derivative, diag

    def kinetic(self, time, values):
        """Return the interval kinetic energy (J) of the assembly in its COM frame."""
        _, g, _, offsets, rdots, _, _, _, inertias = self.shape(time, values)
        w = values[10:13]
        return (
            sum(
                m * _dot(add(cross(w, r), rd), add(cross(w, r), rd))
                + _dot(
                    add(w, scale(g, sigma)), matvec(inertia, add(w, scale(g, sigma)))
                )
                for m, r, rd, sigma, inertia in zip(
                    self.masses, offsets, rdots, self.relative_spin, inertias
                )
            )
            / 2
        )

    def assembly_payload(self, time, values):
        """Use the final actual target material axes; g(T)=0 gives one twist."""
        ar = self.ar
        f, _g, _, offsets, _, _, quaternions, rotations, _ = self.shape(time, values)
        target_inverse = transpose(rotations[0])
        local_rotations = tuple(
            _matmul(target_inverse, rotation) for rotation in rotations
        )
        positions = tuple(
            matvec(target_inverse, subtract(offset, offsets[0])) for offset in offsets
        )
        specifics = tuple(
            _matmul(_matmul(rotation, specific), transpose(rotation))
            for rotation, specific in zip(local_rotations, self.specific)
        )
        state = (
            values[:6]
            + quaternion_product(values[6:10], quaternions[0])
            + matvec(target_inverse, values[10:13])
            + self.fuel
        )
        parameters = {
            "position_body_m": tuple(ar.box(position) for position in positions),
            "inertia_per_kg_m2": tuple(
                ar.box(tuple(x for row in matrix for x in row)) for matrix in specifics
            ),
            "rotation_element_to_assembly": tuple(
                ar.box(tuple(x for row in matrix for x in row))
                for matrix in local_rotations
            ),
        }
        anchors = [ar.box(tuple(ar.scalar(0) for _ in range(3)))]
        for member, initial, velocity, initial_gap in zip(
            self.fleet.members,
            self.tip_anchors,
            self.tip_anchor_velocity,
            self.initial_gaps,
        ):
            tip = add(initial, scale(f, velocity))
            normal = tuple(map(ar.scalar, member.normal_body))
            gap = (initial_gap + f * _dot(velocity, normal)) / _dot(normal, normal)
            anchors.append(ar.box(subtract(tip, scale(gap, normal))))
        parameters["attachment_anchor_body_m"] = tuple(anchors)
        return ar.box(state), parameters

    def guards(self, time, values, diag, geometry, dt):
        """Reuse the occupied-component, peer, pad, reach and capacity gates."""
        ar, fleet, options = self.ar, self.fleet, self.o
        offsets, rotations, rdots = diag["offsets"], diag["rotations"], diag["rdots"]
        duration = ar.scalar(options.lock_duration_s)
        f = time - time * time / (2 * duration)
        world = quaternion_rotation(values[6:10])
        body, tips, rows = [], [], []
        for k, (r, rd, relq, relative_rotation, sigma) in enumerate(
            zip(offsets, rdots, diag["quaternions"], rotations, self.relative_spin)
        ):
            absolute_q = quaternion_product(values[6:10], relq)
            spin = add(values[10:13], scale(diag["g"], sigma))
            body.append(
                matvec(world, r)
                + matvec(world, add(cross(values[10:13], r), rd))
                + absolute_q
                + matvec(transpose(relative_rotation), spin)
                + (self.fuel[k],)
            )
        for k, member in enumerate(fleet.members):
            j = k + 1
            anchor_body = add(
                self.tip_anchors[k], scale(f, self.tip_anchor_velocity[k])
            )
            anchor = matvec(rotations[0], anchor_body)
            anchor_velocity = matvec(
                rotations[0], scale(diag["g"], self.tip_anchor_velocity[k])
            )
            extension, extension_velocity, extension_acceleration = positioner_motion(
                self, time, values, diag, k
            )
            if norm_upper(extension_acceleration, ar) > Fraction(
                options.extension_acceleration_m_s2
            ):
                raise _ProofUnresolved(
                    member.id + ": finite lock positioner acceleration not proven"
                )
            force = diag["forces"][j]
            normal = tuple(map(ar.scalar, member.normal_body))
            gap_coordinate = self.initial_gaps[k] + f * _dot(
                self.tip_anchor_velocity[k], normal
            )
            gap = gap_coordinate / _dot(normal, normal)
            surface = matvec(rotations[0], subtract(anchor_body, scale(gap, normal)))
            arm = subtract(add(offsets[0], surface), offsets[j])
            couple = subtract(diag["couples"][j], cross(arm, force))
            tip_arm = subtract(add(offsets[0], anchor), offsets[j])
            tip_couple = subtract(diag["couples"][j], cross(tip_arm, force))
            force_target = matvec(transpose(rotations[0]), force)
            gap = gap_coordinate
            bounds = ar.box((gap,))
            compression = ar.interval(
                (max(Fraction(0), -bounds.upper[0]), max(Fraction(0), -bounds.lower[0]))
            )
            power_upper = norm_upper(force, ar) * (
                norm_upper(extension_velocity, ar) + norm_upper(anchor_velocity, ar)
            ) + norm_upper(tip_couple, ar) * norm_upper(
                scale(
                    diag["g"], subtract(self.relative_spin[j], self.relative_spin[0])
                ),
                ar,
            )
            rows.append(
                {
                    "compression": compression,
                    "force": matvec(world, force),
                    "couple": matvec(world, couple),
                    "power": ar.interval((-power_upper, power_upper)),
                    "activation": ar.scalar(1),
                    "bond_force_unscaled": force_target,
                    "normal_force": ar.scalar(0),
                    "couple_unscaled": matvec(world, couple),
                    "tip": add(body[0][:3], matvec(world, anchor)),
                    "gap": gap,
                    "u": matvec(world, extension_velocity),
                    "spin": scale(
                        diag["g"],
                        subtract(self.relative_spin[j], self.relative_spin[0]),
                    ),
                }
            )
            tips.append(extension + extension_velocity)
        context = SimpleNamespace(
            fleet=fleet,
            o=options,
            ar=ar,
            normals=tuple(tuple(map(ar.scalar, normal)) for normal in fleet.normals),
            specific=self.specific,
            inverse=tuple(inverse3(value) for value in self.specific),
        )
        checks = ContactStepEncloser()._checks(
            context,
            {
                "body": body,
                "tips": tips,
                "rows": rows,
                "rotations": tuple(_matmul(world, local) for local in rotations),
                "masses": self.masses,
                "spins": tuple(
                    matvec(world, add(values[10:13], scale(diag["g"], sigma)))
                    for sigma in self.relative_spin
                ),
            },
            geometry,
            dt,
        )
        return checks


@dataclass(frozen=True)
class FiniteLockResult:
    """Outcome of a finite lock attempt with its state sets and audit record.

    `state` and `numerical` hold the rigid state set and the numerical
    endpoint, or None on refusal; `audit` carries the evidence."""

    success: bool
    message: str
    elapsed_s: float
    state: IntervalBox | None
    numerical: tuple | None
    parameters: object
    audit: dict
    numerical_parameters: object = None


class FiniteLockTransition:
    """A finite active closure, with every held flow and load proved first."""

    def run(self, *, fleet, options, geometry, contact, environment=None):
        """Execute the shortest proved lock and return its `FiniteLockResult`.

        The pads brake the relative motion, so their load falls with the duration. A
        refused advance proof has moved nothing. The lock is then tried with twice the
        duration, as long as that is at most `max_lock_duration_s`.

        Inputs: as in `_attempt`; `options` gives the first and the largest duration.
        Outputs: the result of the last attempt. `refused_attempts` in its audit has the
        duration (s) and the refusal of each earlier one.
        """
        refused = []
        while True:
            lock = self._attempt(
                fleet=fleet,
                options=options,
                geometry=geometry,
                contact=contact,
                environment=environment,
            )
            lock.audit["refused_attempts"] = list(refused)
            longer = 2 * options.lock_duration_s
            if (
                lock.audit["preflight"]["status"] == "PROVEN"
                or longer > options.max_lock_duration_s
            ):
                return lock
            refused.append(
                {
                    "duration_s": lock.audit["duration_s"],
                    "refusal": lock.audit["refusal"],
                }
            )
            options = replace(options, lock_duration_s=longer)

    def _attempt(self, *, fleet, options, geometry, contact, environment):
        """Prove the lock profile, then integrate it and return a `FiniteLockResult`.

        Inputs: `fleet` and `options` define the bodies and the lock duration;
        `geometry` supplies the occupied components; `contact` is the finished
        contact result whose audit carries the endpoint set; `environment`,
        if given, supplies extra wrenches.
        Outputs: a refused result with zero elapsed time and
        `physical_motion_committed` False when preflight fails; otherwise the
        result of the independently reintegrated steps.
        Raises ValueError for inconsistent carried contact history or clocks."""

        def declaration():
            """Return the dictionary of inputs that identifies this lock request.

            Collects source digests, contact history provenance, the carried sets,
            options, geometry fingerprint, fleet arrays, member descriptions and
            environment."""
            return {
                "source_files": _source_manifest(),
                "contact_history_provenance": ContactHistoryProvenance(
                    contact, fleet.started
                ).as_dict(),
                "initial": contact.audit["continuous_enclosure"]["final_set"],
                "initial_gap_sets": copy.deepcopy(
                    contact.audit["continuous_enclosure"].get("final_gap_sets")
                ),
                "numerical": contact.audit["continuous_enclosure"]["step_records"][-1][
                    "numerical_endpoint"
                ],
                "trapped_pad_inventory": _pad_inventory(contact, fleet.chaser_count),
                "started": fleet.started,
                "options": asdict(options),
                "geometry_fingerprint": geometry.fingerprint,
                "dry": fleet.dry.tolist(),
                "specific": fleet.specific.tolist(),
                "mounts": fleet.mounts.tolist(),
                "anchors": fleet.anchors.tolist(),
                "normals": fleet.normals.tolist(),
                "mu": fleet.mu,
                "members": [
                    {
                        "id": member.id,
                        "properties": asdict(member.properties),
                        "arm_reach_m": member.arm_reach_m,
                        "patch_id": member.patch_id,
                        "surface_anchor_body_m": member.surface_anchor_body_m.tolist(),
                        "normal_body": member.normal_body.tolist(),
                        "tangent_u_body": member.tangent_u_body.tolist(),
                        "tangent_v_body": member.tangent_v_body.tolist(),
                    }
                    for member in fleet.members
                ],
                "gravity_gradient": fleet.gravity_gradient,
                "environment": None if environment is None else environment.as_dict(),
            }

        declared = copy.deepcopy(declaration())
        frozen = fingerprint(declared)
        plan = self._preflight(
            fleet=fleet,
            options=options,
            geometry=geometry,
            contact=contact,
            environment=environment,
        )
        plan.audit.update(_pad_transfer(plan.audit["step_records"]))
        if not plan.success:
            audit = copy.deepcopy(plan.audit)
            planned = {
                key: audit.get(key)
                for key in (
                    "accepted_steps",
                    "accepted_elapsed_s",
                    "exact_accepted_elapsed_s",
                    "step_records",
                    "proof_chain_sha256",
                    "refusal",
                )
            }
            audit.update(
                preflight={
                    "status": "REFUSED",
                    "declaration_identity": frozen,
                    "declaration": declared,
                    "planned_prefix": planned,
                    "planned_outputs": _planned_outputs(audit),
                    "physical_motion_committed": False,
                },
                accepted_steps=0,
                accepted_elapsed_s=0.0,
                exact_accepted_elapsed_s="0",
                physical_end_time_s=fleet.started,
                step_records=[],
                proof_chain_sha256=None,
                **_pad_transfer(()),
                constitutive_transition_applied=False,
            )
            return replace(plan, elapsed_s=0.0, audit=audit)
        preflight = {
            "status": "PROVEN",
            "declaration_identity": frozen,
            "full_duration_s": plan.audit["duration_s"],
            "declaration": declared,
            "planned_steps": plan.audit["accepted_steps"],
            "proof_chain_sha256": plan.audit["proof_chain_sha256"],
            "absolute_interface_work_upper_j": plan.audit[
                "integrated_absolute_interface_work_upper_j"
            ],
            "finite_power_work_budget_j": plan.audit["finite_power_work_budget_j"],
            "trapped_pad_inventory_identity": plan.audit[
                "trapped_pad_inventory_identity"
            ],
            "admission_scope": "Complete finite profile and every supplied-state load/reach/power/geometry/resource hold proved before any lock motion",
        }
        preflight["identity"] = fingerprint(preflight)
        audit = copy.deepcopy(plan.audit)
        audit["preflight"] = preflight
        records = audit["step_records"]
        executed = []
        chain, elapsed = None, Fraction(0)
        try:
            if fingerprint(declaration()) != frozen:
                raise ValueError(
                    "Finite lock declaration changed after complete preflight"
                )
            import flint

            with _ARB_LOCK, flint.ctx.workprec(128):
                ar = _ArbArithmetic(flint)
                initial = contact.audit["continuous_enclosure"]["step_records"][-1][
                    "numerical_endpoint"
                ]
                nominal = _LockField(
                    fleet, options, IntervalBox.point(initial), environment, ar
                )
                start = ar.box(nominal.initial)
                values = np.array(
                    [float((lo + hi) / 2) for lo, hi in zip(start.lower, start.upper)]
                )
                for record in records:
                    if fingerprint(declaration()) != frozen:
                        raise ValueError(
                            "Finite lock declaration changed during admitted execution"
                        )
                    q0, q1 = (
                        Fraction(record["exact_start_time_s"]),
                        Fraction(record["exact_end_time_s"]),
                    )
                    candidate = self._numerical_step(
                        nominal, ar, values, q0, q1 - q0, fleet.body_count
                    )
                    if not np.array_equal(
                        candidate, np.asarray(record["numerical_endpoint"])
                    ):
                        raise ValueError(
                            "Finite lock execution differs from its complete admitted trajectory"
                        )
                    values = candidate
                    executed.append(record)
                    chain = text_digest((chain or "") + record["proof_sha256"])
                    elapsed = q1
        except (ImportError, _ProofUnresolved, ArithmeticError, ValueError) as error:
            audit["preflight_evidence"] = {
                "planned_outputs": _planned_outputs(audit),
                "planned_step_records": records,
            }
            audit.update(
                accepted_steps=len(executed),
                accepted_elapsed_s=float(elapsed),
                exact_accepted_elapsed_s=str(elapsed),
                physical_end_time_s=fleet.started + float(elapsed),
                step_records=executed,
                proof_chain_sha256=chain,
                refusal=str(error),
                **_pad_transfer(executed),
                constitutive_transition_applied=bool(executed),
                final_rigid_coordinate_change_applied=False,
                execution_replay={
                    "status": "REFUSED",
                    "preflight_identity": preflight["identity"],
                },
            )
            if executed:
                last = executed[-1]
                audit["accepted_numerical_generalized_state"] = last[
                    "numerical_endpoint"
                ]
                final = _box(last["proof"]["endpoint"]).hull(
                    IntervalBox.point(last["numerical_endpoint"])
                )
                audit["accepted_generalized_state_set"] = final.as_dict()
                audit["internal_mechanical_work_j"] = last["numerical_endpoint"][-2]
                audit["external_com_frame_work_j"] = last["numerical_endpoint"][-1]
                audit["internal_mechanical_work_enclosure_j"] = final.slice(
                    final.dimension - 2, final.dimension - 1
                ).as_dict()
                audit["external_com_frame_work_enclosure_j"] = final.slice(
                    final.dimension - 1, final.dimension
                ).as_dict()
            else:
                audit.pop("accepted_numerical_generalized_state", None)
                audit.pop("accepted_generalized_state_set", None)
            return FiniteLockResult(
                False,
                "finite_lock_execution_refused: " + str(error),
                float(elapsed),
                None,
                None,
                None,
                audit,
            )
        audit["execution_replay"] = {
            "status": "COMPLETED",
            "preflight_identity": preflight["identity"],
            "independently_reintegrated_steps": len(executed),
            "exact_elapsed_s": str(elapsed),
            "all_numerical_endpoints_identical": True,
        }
        audit.update(
            constitutive_transition_applied=True,
            final_rigid_coordinate_change_applied=True,
        )
        return replace(plan, audit=audit)

    @staticmethod
    def _numerical_step(model, ar, values, time, duration, body_count):
        """Advance a numerical lock state by one RK4 step of the midpoint derivative.

        Inputs: `values` is the point state at `time` (s) and `duration` the step
        (s). The derivative is the midpoint of the interval evaluation at the
        point state. The target and relative quaternions are renormalized.
        Outputs: the new state array."""

        def rhs(at, state):
            """Return the midpoint of the interval derivative at a point state."""
            derivative, _ = model.evaluate(
                ar.scalar(at), ar.vector(IntervalBox.point(state))
            )
            box = ar.box(derivative)
            return np.array(
                [float((lo + hi) / 2) for lo, hi in zip(box.lower, box.upper)]
            )

        t, step = float(time), float(duration)
        k1 = rhs(t, values)
        k2 = rhs(t + step / 2, values + step * k1 / 2)
        k3 = rhs(t + step / 2, values + step * k2 / 2)
        k4 = rhs(t + step, values + step * k3)
        result = values + step * (k1 + 2 * k2 + 2 * k3 + k4) / 6
        for begin in (6,) + tuple(13 + 4 * k for k in range(body_count)):
            result[begin : begin + 4] /= np.linalg.norm(result[begin : begin + 4])
        return result

    def _preflight(self, *, fleet, options, geometry, contact, environment=None):
        """Prove the whole lock profile before any motion.

        Builds the interval lock model from the carried contact endpoint, takes
        the planned steps and records the proof chain, work budget and checks in
        the audit.
        Outputs: a successful result with message
        "finite_load_bounded_lock_completed", or an unsuccessful one whose
        message starts "finite_lock_not_proven" and whose audit holds the refusal.
        Raises ValueError if the carried endpoint has the wrong dimension."""
        initial = _box(contact.audit["continuous_enclosure"]["final_set"])
        numerical = contact.audit["continuous_enclosure"]["step_records"][-1][
            "numerical_endpoint"
        ]
        if (
            initial.dimension != fleet.ledger_start
            or len(numerical) != fleet.ledger_start
        ):
            raise ValueError(
                "Finite lock requires the complete carried contact endpoint"
            )
        inventory = _pad_inventory(contact, fleet.chaser_count)
        inventory_energy = _box(inventory["energy_j"])
        duration = Fraction(options.lock_duration_s)
        count = max(1, int(np.ceil(float(duration) / options.max_step_s)))
        dt = duration / count
        audit = {
            "method": "finite-prescribed-relative-motion-lock-v1",
            "duration_s": str(duration),
            "initial_contact_set": initial.as_dict(),
            "accepted_steps": 0,
            "proof_chain_sha256": None,
            "physical_start_time_s": fleet.started,
            "physical_end_time_s": fleet.started,
            "accepted_elapsed_s": 0.0,
            "exact_accepted_elapsed_s": "0",
            "source_sha256": file_digest(__file__),
            "source_files": _source_manifest(),
            "retained_locked_pad_energy_j": contact.audit["final_contact_potential_j"],
            "retained_locked_pad_energy_enclosure_j": inventory_energy.as_dict(),
            "trapped_pad_inventory": inventory,
            "trapped_pad_inventory_identity": fingerprint(inventory),
            "dissipated_pad_energy_at_instantaneous_event_j": 0.0,
            "step_records": [],
            "constitutive_transition": "Passive compliant pads to ideal strain-trapping clamps and active articulated joints; existing stored elastic energy is a retained independent constant inventory, not the continuing passive spring potential",
            "gravity_gradient": fleet.gravity_gradient,
            "environment_contract": environment.as_dict()
            if callable(getattr(environment, "as_dict", None))
            else None,
            "actuation": "Active massless positioners follow finite braking profiles f(t)=t-t^2/(2T); bounded Newton-Euler pad reactions; exact internal servo is a declared mechanism assumption",
            "initial_graph": "Complete uncertain physical attitudes are retained as immutable initial parameters. Dynamic quaternions encode relative-to-initial attitude increments, each initially identity. Carried redundant scalar gaps intersect their same-event geometric covers and evolve as g0+f*n.adot; no reacquisition or truth reset. Target-relative momentum and positioner kinematic identities retain the same full physical graph; no physical attitude, extension or twist reset.",
            "gravity_factorization": "Common central gravity at assembly COM cancels from internal reactions, torque and COM-frame work by sum(m*r)=0; COM/component singularity and typed environment domains remain checked.",
            "scope": "Declared finite rigid/positioner mechanism and supplied complete endpoint set; no material, servo hardware or flight qualification",
        }
        try:
            import flint

            with _ARB_LOCK, flint.ctx.workprec(128):
                ar = _ArbArithmetic(flint)
                model = _LockField(
                    fleet,
                    options,
                    initial,
                    environment,
                    ar,
                    initial_gap_sets=contact.audit["continuous_enclosure"].get(
                        "final_gap_sets"
                    ),
                )
                nominal_model = _LockField(
                    fleet, options, IntervalBox.point(numerical), environment, ar
                )
                current = ar.box(model.initial)
                y = np.array(
                    [
                        float((lo + hi) / 2)
                        for lo, hi in zip(
                            ar.box(nominal_model.initial).lower,
                            ar.box(nominal_model.initial).upper,
                        )
                    ]
                )
                current = current.hull(IntervalBox.point(y))
                before = nominal_model.kinetic(
                    ar.scalar(0), ar.vector(IntervalBox.point(y))
                )
                before_box = ar.box((before,))
                audit["initial_com_frame_kinetic_energy_enclosure_j"] = ar.box(
                    (model.kinetic(ar.scalar(0), ar.vector(current)),)
                ).as_dict()
                start_momentum = model.relative_momentum(
                    ar.scalar(0), ar.vector(current)
                )
                swept, time = current, Fraction(0)
                for index in range(count):
                    start = ar.vector(current)
                    trial = IntervalBox(
                        tuple(x - Fraction(1, 10**20) for x in current.lower),
                        tuple(x + Fraction(1, 10**20) for x in current.upper),
                    )
                    for attempt in range(24):
                        field, diag = model.evaluate(
                            ar.interval((time, time + dt)), ar.vector(trial)
                        )
                        image = ar.box(add(start, scale(ar.interval((0, dt)), field)))
                        selected = tuple(
                            not (a < c and d < b)
                            for a, b, c, d in zip(
                                trial.lower, trial.upper, image.lower, image.upper
                            )
                        )
                        if not any(selected):
                            checks = model.guards(
                                ar.interval((time, time + dt)),
                                ar.vector(trial),
                                diag,
                                geometry,
                                dt,
                            )
                            endpoint = ar.box(add(start, scale(ar.scalar(dt), field)))
                            break
                        joined = trial.hull(image)
                        trial = IntervalBox(
                            tuple(
                                (a + b) / 2
                                - Fraction(3, 4) * (b - a)
                                - Fraction(1, 10**20)
                                if change
                                else old
                                for a, b, old, change in zip(
                                    joined.lower, joined.upper, trial.lower, selected
                                )
                            ),
                            tuple(
                                (a + b) / 2
                                + Fraction(3, 4) * (b - a)
                                + Fraction(1, 10**20)
                                if change
                                else old
                                for a, b, old, change in zip(
                                    joined.lower, joined.upper, trial.upper, selected
                                )
                            ),
                        )
                    else:
                        raise _ProofUnresolved(
                            "finite lock Picard inclusion exceeded its finite budget"
                        )
                    y = self._numerical_step(
                        nominal_model, ar, y, time, dt, fleet.body_count
                    )
                    proof = {
                        "exact_start_time_s": str(time),
                        "exact_end_time_s": str(time + dt),
                        "initial": current.as_dict(),
                        "endpoint": endpoint.as_dict(),
                        "swept": trial.as_dict(),
                        "checks": checks,
                    }
                    digest = fingerprint(proof)
                    audit["proof_chain_sha256"] = text_digest(
                        (audit["proof_chain_sha256"] or "") + digest
                    )
                    audit["step_records"].append(
                        {
                            "exact_start_time_s": str(time),
                            "exact_end_time_s": str(time + dt),
                            "proof_sha256": digest,
                            "proof": proof,
                            "numerical_endpoint": y.tolist(),
                            "checks": checks,
                        }
                    )
                    current = endpoint.hull(IntervalBox.point(y))
                    swept = swept.hull(trial)
                    time += dt
                    audit["accepted_steps"] += 1
                    audit.update(
                        accepted_elapsed_s=float(time),
                        exact_accepted_elapsed_s=str(time),
                        physical_end_time_s=fleet.started + float(time),
                        accepted_generalized_state_set=current.as_dict(),
                        accepted_numerical_generalized_state=y.tolist(),
                    )
                audit.update(
                    final_set=current.as_dict(),
                    swept=swept.as_dict(),
                    internal_mechanical_work_j=float(y[-2]),
                    external_com_frame_work_j=float(y[-1]),
                    internal_mechanical_work_enclosure_j=current.slice(
                        current.dimension - 2, current.dimension - 1
                    ).as_dict(),
                    external_com_frame_work_enclosure_j=current.slice(
                        current.dimension - 1, current.dimension
                    ).as_dict(),
                    finite_power_work_budget_j=str(
                        Fraction(options.positioner_power_limit_w)
                        * duration
                        * fleet.chaser_count
                    ),
                    work_scope="The ideal active joint can exchange mechanical work in either direction within every proved power bound; finite throughput is bounded by the integral of absolute interface power, not an assumed instantaneous energy deletion or a qualified battery/heat-sink capacity",
                    relative_momentum_upper={
                        "start": start_momentum,
                        "end": model.relative_momentum(
                            ar.scalar(duration), ar.vector(current)
                        ),
                    },
                )
                after = nominal_model.kinetic(
                    ar.scalar(duration), ar.vector(IntervalBox.point(y))
                )
                after_box = ar.box((after,))
                before_value = float(sum(before_box.lower + before_box.upper) / 2)
                after_value = float(sum(after_box.lower + after_box.upper) / 2)
                audit.update(
                    initial_com_frame_kinetic_energy_j=before_value,
                    final_com_frame_kinetic_energy_j=after_value,
                    internal_absorbed_mechanical_work_j=-float(y[-2]),
                    energy_balance_residual_j=after_value
                    - before_value
                    - float(y[-2])
                    - float(y[-1]),
                )
                state, parameters = model.assembly_payload(
                    ar.scalar(duration), ar.vector(current)
                )
                point_state, point_parameters = nominal_model.assembly_payload(
                    ar.scalar(duration), ar.vector(IntervalBox.point(y))
                )
                numeric = tuple(
                    float((lo + hi) / 2)
                    for lo, hi in zip(point_state.lower, point_state.upper)
                )
                parameters = {
                    key: tuple(
                        box.hull(numerical)
                        for box, numerical in zip(value, point_parameters[key])
                    )
                    for key, value in parameters.items()
                }
                state = state.hull(IntervalBox.point(numeric))
                audit["rigid_state_set"] = state.as_dict()
                audit["rigid_parameter_sets"] = {
                    key: [box.as_dict() for box in value]
                    for key, value in parameters.items()
                }
                return FiniteLockResult(
                    True,
                    "finite_load_bounded_lock_completed",
                    float(duration),
                    state,
                    numeric,
                    parameters,
                    audit,
                    point_parameters,
                )
        except (ImportError, _ProofUnresolved, ArithmeticError, ValueError) as error:
            audit["refusal"] = str(error)
            return FiniteLockResult(
                False,
                "finite_lock_not_proven: " + str(error),
                float(audit["accepted_steps"] * dt),
                None,
                None,
                None,
                audit,
            )
