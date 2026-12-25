"""propulsion.py: Bounded external-thruster wrench allocation shared by mission stages.

Each signed actuator represents two opposed nozzles at one location; fuel
flow uses the absolute command. No reaction-wheel momentum sink is assumed.
Nozzle directions and locations stay fixed to the captured structure.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass, field
from numbers import Integral

import numpy as np
from orbexa.mission.attached.assembly.model import (
    STANDARD_GRAVITY,
    AttachedAssembly,
    positive,
)
from orbexa.models.dynamics.attitude import finite_vector
from scipy.optimize import lsq_linear, nnls


def smallest_equivalent_commands(matrix, commands, limits):
    """Return the smallest bounded commands with the same weighted wrench.

    When a nozzle is at its limit, many commands give the same wrench. Some of them hold
    large opposed forces on different chasers, which only load the attachments. This
    minimizes the sum of squared commands as a least-distance problem in the null space
    of ``matrix``, solved by nonnegative least squares (Lawson and Hanson, "Solving
    Least Squares Problems", chapter 23). A wrench at the edge of the reachable set has
    almost no other solution. For it, the limits are widened by one part in a million
    and the result is clipped, which changes the wrench by the same order. Without a
    solution, ``commands`` is returned.

    Inputs:
        matrix: weighted wrench per unit command, one column per thruster.
        commands: feasible signed commands (N) that define the wrench.
        limits: largest absolute command (N) of each thruster.
    """
    _, singular, rows = np.linalg.svd(matrix)
    rank = int(np.sum(singular > 1e-9 * singular[0]))
    needed = rows[:rank].T @ (rows[:rank] @ commands)
    free = rows[rank:].T
    target = np.r_[np.zeros(free.shape[1]), 1.0]
    for widening in (0.0, 1e-6):
        bounds = limits * (1 + widening)
        system = np.vstack(
            [np.hstack([-free.T, free.T]), np.r_[needed - bounds, -needed - bounds]]
        )
        try:
            multipliers, _ = nnls(system, target)
        except RuntimeError:
            continue
        residual = target - system @ multipliers
        if residual[-1] <= 0:
            continue
        candidate = needed - free @ (residual[:-1] / residual[-1])
        if np.all(np.abs(candidate) <= bounds * (1 + 1e-7)):
            candidate = np.clip(candidate, -limits, limits)
            return min(candidate, commands, key=np.linalg.norm)
    return commands


@dataclass(frozen=True)
class Thruster:
    """Fixed body-frame nozzle pair on one assembly element.

    Holds the name, the owner element index, the body-frame position (m), the unit
    body-frame direction, the force limit (N) and the specific impulse (s).
    """

    name: str
    owner_index: int
    position_body_m: np.ndarray
    direction_body: np.ndarray
    max_force_n: float
    specific_impulse_s: float

    def __post_init__(self):
        """Validate and normalize the thruster fields.

        Raises ValueError if the name is empty, the owner index is not a nonnegative
        integer, the position or direction is not a finite 3-vector, the direction is
        zero, or the force limit or specific impulse is not positive. The direction is
        normalized and both vectors are made read-only.
        """
        if not isinstance(self.name, str) or not self.name:
            raise ValueError("Thruster name must be nonempty")
        if (
            isinstance(self.owner_index, (bool, np.bool_))
            or not isinstance(self.owner_index, Integral)
            or self.owner_index < 0
        ):
            raise ValueError("Thruster owner_index must be nonnegative")
        object.__setattr__(self, "owner_index", int(self.owner_index))
        position = finite_vector(self.position_body_m, "Thruster position", 3)
        direction = finite_vector(self.direction_body, "Thruster direction", 3)
        norm = np.linalg.norm(direction)
        if norm == 0:
            raise ValueError("Thruster direction cannot be zero")
        direction /= norm
        for name, value in (
            ("position_body_m", position),
            ("direction_body", direction),
        ):
            value.setflags(write=False)
            object.__setattr__(self, name, value)
        object.__setattr__(
            self, "max_force_n", positive(self.max_force_n, "Thruster force limit")
        )
        object.__setattr__(
            self,
            "specific_impulse_s",
            positive(self.specific_impulse_s, "Specific impulse"),
        )

    def to_dict(self):
        """Return the thruster fields as a JSON-style dict with vectors as lists."""
        return {
            "name": self.name,
            "owner_index": self.owner_index,
            "position_body_m": self.position_body_m.tolist(),
            "direction_body": self.direction_body.tolist(),
            "max_force_n": float(self.max_force_n),
            "specific_impulse_s": float(self.specific_impulse_s),
        }


@dataclass(frozen=True)
class WrenchAllocation:
    """Result of a wrench allocation.

    Holds the success flag and message, the signed commands (N), the achieved body force
    (N) and torque (N m), the per-owner fuel flow (kg/s), the force and torque residual
    norms against the request, the saturation flag and the attachment preflight record.
    """

    success: bool
    message: str
    commands_n: np.ndarray
    force_body_n: np.ndarray
    torque_body_nm: np.ndarray
    fuel_flow_kg_s: np.ndarray
    residual_force_n: float
    residual_torque_nm: float
    saturated: bool
    attachment_preflight: dict = field(default_factory=dict)

    def to_dict(self):
        """Return the fields as a dict with arrays as lists.

        The attachment preflight is omitted when it is empty.
        """
        return {
            name: value.tolist() if isinstance(value, np.ndarray) else value
            for name, value in vars(self).items()
            if name != "attachment_preflight" or value
        }


@dataclass(frozen=True)
class ThrusterSystem:
    """Set of thrusters with a bounded least-squares wrench allocator.

    Holds the thrusters, the torque weight in the allocation (per m), the fraction of
    attachment capacity admitted and the whole-hold command backoff scales.
    """

    thrusters: tuple[Thruster, ...]
    torque_weight_per_m: float = 20.0
    attachment_capacity_fraction: float = 0.98
    attachment_backoff_scales: tuple[float, ...] = (1.0, 0.75, 0.5, 0.25, 0.125, 0.0)

    def __post_init__(self):
        """Validate and normalize the thruster set and attachment settings.

        Raises ValueError if there are no thrusters or names repeat, the torque weight
        is not positive, the capacity fraction is not in (0, 1), or the backoff scales
        are not 2 to 16 strictly decreasing values from 1 down to 0.
        """
        thrusters = tuple(self.thrusters)
        if not thrusters or len({thruster.name for thruster in thrusters}) != len(
            thrusters
        ):
            raise ValueError("Propulsion needs uniquely named thrusters")
        object.__setattr__(self, "thrusters", thrusters)
        object.__setattr__(
            self,
            "torque_weight_per_m",
            positive(self.torque_weight_per_m, "Torque allocation weight"),
        )
        fraction = positive(
            self.attachment_capacity_fraction, "Attachment capacity fraction"
        )
        if fraction >= 1:
            raise ValueError("Attachment capacity fraction must be strictly below one")
        object.__setattr__(self, "attachment_capacity_fraction", fraction)
        raw_scales = tuple(self.attachment_backoff_scales)
        if any(isinstance(value, bool) for value in raw_scales):
            raise ValueError("Attachment backoff scales must be finite real fractions")
        scales = tuple(
            positive(value, "Attachment backoff scale", allow_zero=True)
            for value in raw_scales
        )
        if (
            not 2 <= len(scales) <= 16
            or scales[0] != 1.0
            or scales[-1] != 0.0
            or any(a <= b for a, b in itertools.pairwise(scales))
        ):
            raise ValueError(
                "Declare two to sixteen strictly decreasing attachment scales from one to zero"
            )
        object.__setattr__(self, "attachment_backoff_scales", scales)

    @classmethod
    def for_assembly(
        cls,
        assembly: AttachedAssembly,
        *,
        translation_force_n: float = 10.0,
        attitude_force_n: float = 0.2,
        moment_arm_m: float = 0.1,
        specific_impulse_s: float = 300.0,
        attachment_capacity_fraction: float = 0.98,
        attachment_backoff_scales: tuple[float, ...] = (
            1.0,
            0.75,
            0.5,
            0.25,
            0.125,
            0.0,
        ),
    ):
        """Representative multi-nozzle bus on every fueled chaser.

        The three translation channels and three opposed torque couples are
        an explicit hardware assumption. The +/- signs denote opposed nozzle
        pairs; continuous throttling and unobstructed plumes are assumed.
        """
        translation_force_n = positive(translation_force_n, "Translation force")
        attitude_force_n = positive(attitude_force_n, "Attitude force")
        moment_arm_m = positive(moment_arm_m, "Moment arm")
        specific_impulse_s = positive(specific_impulse_s, "Specific impulse")
        thrusters = []
        for index, element in enumerate(assembly.elements):
            if element.initial_fuel_kg <= 0:
                continue
            axes = element.rotation_element_to_assembly.T
            for axis in range(3):
                thrusters.append(
                    Thruster(
                        f"{element.name}_translation_{axis}",
                        index,
                        element.position_body_m,
                        axes[axis],
                        translation_force_n,
                        specific_impulse_s,
                    )
                )
                lever, direction = axes[(axis + 1) % 3], axes[(axis + 2) % 3]
                for sign in (-1, 1):
                    thrusters.append(
                        Thruster(
                            f"{element.name}_couple_{axis}_{sign}",
                            index,
                            element.position_body_m + sign * moment_arm_m * lever,
                            sign * direction,
                            attitude_force_n,
                            specific_impulse_s,
                        )
                    )
        if not thrusters:
            raise ValueError("No fueled chasers are available for installed thrusters")
        return cls(
            tuple(thrusters),
            attachment_capacity_fraction=attachment_capacity_fraction,
            attachment_backoff_scales=attachment_backoff_scales,
        )

    def matrix(self, assembly, fuel_kg):
        """Return the 6 x N matrix mapping signed commands (N) to force and torque.

        Each column is the nozzle direction stacked on the torque (N m per N) about the
        centre of mass for the given per-owner fuel (kg).

        Raises ValueError if a thruster owner index is outside the assembly.
        """
        center = assembly.mass_properties(fuel_kg)[1]
        if any(
            thruster.owner_index >= len(assembly.elements)
            for thruster in self.thrusters
        ):
            raise ValueError("Thruster owner does not belong to the assembly")
        return np.column_stack(
            [
                np.r_[
                    thruster.direction_body,
                    np.cross(
                        thruster.position_body_m - center, thruster.direction_body
                    ),
                ]
                for thruster in self.thrusters
            ]
        )

    def authority(self, assembly, fuel_kg):
        """Return rank and limit data for the thrusters whose owners still hold fuel.

        Reports the wrench rank and torque rank of the active columns, the number of
        active actuators and every thruster's force limit (N). A thruster is active when
        its owner's fuel exceeds 1e-10 kg.
        """
        matrix = self.matrix(assembly, fuel_kg)
        active = np.array(
            [fuel_kg[thruster.owner_index] > 1e-10 for thruster in self.thrusters]
        )
        usable = matrix[:, active]
        return {
            "wrench_rank": int(np.linalg.matrix_rank(usable)) if usable.size else 0,
            "torque_rank": int(np.linalg.matrix_rank(usable[3:])) if usable.size else 0,
            "active_actuators": int(np.sum(active)),
            "component_force_limits_n": [
                thruster.max_force_n for thruster in self.thrusters
            ],
        }

    def _attachment_preflight(self, assembly, state, commands):
        """Dilate a bounded candidate before motion using actual joint loads.

        At a fixed state, the Newton-Euler force/couple vectors are affine in
        commands, including the environmental and inertial bias at zero input.
        Normal intervals and shear/moment balls are convex. A feasible zero and
        candidate therefore define a one-dimensional convex feasible interval.
        The final actual load calculation remains authoritative; this numerical
        point check does not enclose loads during the subsequent held step.
        """
        zero = np.zeros_like(commands)
        baseline = assembly.attachment_load_audit(state, self, zero)
        candidate = assembly.attachment_load_audit(state, self, commands)
        fraction = self.attachment_capacity_fraction
        record = {
            "method": "affine-joint-wrench-common-command-dilation-v1",
            "time_s": state.time_s,
            "capacity_fraction": fraction,
            "capacities_unchanged": True,
            "candidate_commands_n": commands.tolist(),
            "zero_command_loads": baseline,
            "candidate_loads": candidate,
            "scope": "Pre-motion numerical loads at the current state; actual endpoint/history audits remain required",
        }

        def finite(loads):
            """Return whether the maximum ratio and all member loads are finite."""
            return np.isfinite(loads["maximum_capacity_ratio"]) and all(
                np.all(np.isfinite(member["force_body_n"]))
                and np.all(np.isfinite(member["moment_at_pad_body_nm"]))
                and all(
                    np.isfinite(value) for value in member["capacity_ratios"].values()
                )
                for member in loads["members"].values()
            )

        if not finite(baseline) or not finite(candidate):
            record.update(
                passed=False,
                command_scale=0.0,
                final_loads=baseline,
                reason="attachment_load_nonfinite",
            )
            return zero, False, record["reason"], record
        if baseline["maximum_capacity_ratio"] > fraction:
            reason = (
                "attachment_load_zero_command_infeasible"
                if baseline["maximum_capacity_ratio"] > 1.0
                else "attachment_load_zero_command_reserve_exceeded"
            )
            record.update(
                passed=False, command_scale=0.0, final_loads=baseline, reason=reason
            )
            return zero, False, reason, record
        scale, iterations = 1.0, 0
        if candidate["maximum_capacity_ratio"] > fraction:
            limits = {value["name"]: value for value in assembly.attachment_limits}

            def ratio(value):
                """Return the largest capacity ratio at command scale value (0 to 1).

                Interpolates each member's force and moment linearly between the
                zero-command and candidate loads and evaluates tensile, compression,
                shear and moment ratios against its declared limits.
                """
                maximum = 0.0
                for name, first in baseline["members"].items():
                    last, limit = candidate["members"][name], limits[name]
                    force = np.asarray(first["force_body_n"]) + value * (
                        np.asarray(last["force_body_n"]) - first["force_body_n"]
                    )
                    moment = np.asarray(first["moment_at_pad_body_nm"]) + value * (
                        np.asarray(last["moment_at_pad_body_nm"])
                        - first["moment_at_pad_body_nm"]
                    )
                    normal = np.asarray(limit["normal_body"])
                    fn = float(force @ normal)
                    maximum = max(
                        maximum,
                        max(0.0, -fn) / limit["tensile_limit_n"],
                        max(0.0, fn) / limit["compression_limit_n"],
                        float(np.linalg.norm(force - fn * normal))
                        / limit["shear_limit_n"],
                        float(np.linalg.norm(moment)) / limit["moment_limit_nm"],
                    )
                return maximum

            lower, upper = 0.0, 1.0
            for iterations in range(1, 41):
                midpoint = (lower + upper) / 2
                if ratio(midpoint) <= fraction:
                    lower = midpoint
                else:
                    upper = midpoint
            # Stay inside the numerical bisection boundary before independent
            # full recomputation. The 2% utilization reserve is separate from
            # this floating-point inward move and never raises a capacity.
            scale = lower * (1.0 - 1e-10)
            commands = commands * scale
            final = assembly.attachment_load_audit(state, self, commands)
        else:
            final = candidate
        passed = finite(final) and final["maximum_capacity_ratio"] <= fraction
        reason = (
            (
                "attachment_load_command_dilated"
                if scale < 1.0
                else "attachment_load_candidate_admitted"
            )
            if passed
            else "attachment_load_final_recheck_failed"
        )
        record.update(
            passed=passed,
            command_scale=scale,
            bisection_iterations=iterations,
            final_loads=final,
            reason=reason,
        )
        return commands if passed else zero, passed, reason, record

    def _whole_hold_preflight(self, assembly, state, commands, duration):
        """Admit the first declared command whose entire held loads prove.

        Outputs: the admitted commands (N), or zeros when every candidate is refused,
        the success flag and the search record. The record keeps a certificate summary
        for each candidate. ``refused_proof`` holds the last full certificate only when
        every candidate is refused.
        """
        candidates = []
        for fraction in self.attachment_backoff_scales:
            candidate = fraction * commands
            certificate = assembly.attachment_load_enclosure(
                state,
                self,
                candidate,
                duration,
                capacity_fraction=self.attachment_capacity_fraction,
            )
            proof = certificate.summary()
            candidates.append(
                {
                    "command_scale": fraction,
                    "commands_n": candidate.tolist(),
                    "passed": certificate.passed,
                    "reason": certificate.reason,
                    "proof": proof,
                }
            )
            if certificate.passed:
                return (
                    candidate,
                    True,
                    {
                        "method": "finite-common-command-whole-hold-backoff-v1",
                        "declared_scales": list(self.attachment_backoff_scales),
                        "candidates": candidates,
                        "selected_scale": fraction,
                        "selected_proof": proof,
                        "physical_motion_committed": False,
                        "scope": "Finite pre-motion proof search; each selected held command retains the original physical loads, fuel and uncertainty limits",
                    },
                )
        return (
            np.zeros_like(commands),
            False,
            {
                "method": "finite-common-command-whole-hold-backoff-v1",
                "declared_scales": list(self.attachment_backoff_scales),
                "candidates": candidates,
                "selected_scale": None,
                "selected_proof": None,
                "refused_proof": certificate.as_dict(),
                "physical_motion_committed": False,
                "scope": "Every declared whole-hold candidate refused, including the unforced hold; no motion admitted",
            },
        )

    def allocate(self, assembly, state, force_body_n, torque_body_nm, duration_s):
        """Return the bounded least-squares allocation of a force and torque request.

        Solves a weighted bounded least squares over the active thrusters and keeps the
        smallest commands with that wrench. Then scales all commands together so no tank
        is emptied during the hold. When attachment
        limits are declared, applies the pre-motion joint-load dilation and the
        whole-hold backoff; on refusal the commands are zero and success is False with a
        message. Residuals, flow and the saturation flag are computed from the final
        commands.

        Inputs:
            assembly: attached assembly (mass properties, attachment limits).
            state: state supplying fuel (kg) per owner.
            force_body_n: requested force (N) in the body frame.
            torque_body_nm: requested torque (N m) in the body frame.
            duration_s: hold duration (s); must be positive.

        Outputs:
            WrenchAllocation; success is False for a solver failure, an exhausted fuel
            supply with a nonzero request, or a refused attachment-load check.

        Raises ValueError if a request vector is not a finite 3-vector or the duration
        is not positive.
        """
        force = finite_vector(force_body_n, "Requested force", 3)
        torque = finite_vector(torque_body_nm, "Requested torque", 3)
        duration = positive(duration_s, "Allocation duration")
        matrix = self.matrix(assembly, state.fuel_kg)
        active = np.array(
            [state.fuel_kg[thruster.owner_index] > 1e-10 for thruster in self.thrusters]
        )
        commands = np.zeros(len(self.thrusters))
        message, success = "allocated", True
        if np.any(active):
            weights = np.r_[np.ones(3), np.full(3, self.torque_weight_per_m)]
            limits = np.array([thruster.max_force_n for thruster in self.thrusters])[
                active
            ]
            weighted = weights[:, None] * matrix[:, active]
            solution = lsq_linear(
                weighted,
                weights * np.r_[force, torque],
                bounds=(-limits, limits),
                method="bvls",
                tol=1e-10,
                max_iter=100,
            )
            if solution.success and np.all(np.isfinite(solution.x)):
                # Without an iteration, no bound is active and the least-squares
                # solution already has the smallest norm. The solver can pass a limit
                # by one rounding step, which the load proof refuses.
                smallest = (
                    smallest_equivalent_commands(weighted, solution.x, limits)
                    if solution.nit
                    else solution.x
                )
                commands[active] = np.clip(smallest, -limits, limits)
            else:
                success, message = (
                    False,
                    f"wrench_allocation_failed: {solution.message}",
                )
        elif np.linalg.norm(force) + np.linalg.norm(torque) > 1e-12:
            success, message = False, "fuel_exhausted"
        flow = np.zeros(len(assembly.elements))
        for index, thruster in enumerate(self.thrusters):
            flow[thruster.owner_index] += abs(commands[index]) / (
                thruster.specific_impulse_s * STANDARD_GRAVITY
            )
        # Scale all commands together when one tank reaches its physical limit.
        # This preserves the allocated wrench direction and reports saturation.
        scale = min(
            [1.0]
            + [
                state.fuel_kg[index] / (rate * duration)
                for index, rate in enumerate(flow)
                if rate > 0
            ]
        )
        commands *= scale
        flow *= scale
        preflight = {}
        load_scale = 1.0
        if success and assembly.attachment_limits:
            commands, success, load_message, preflight = self._attachment_preflight(
                assembly, state, commands
            )
            load_scale = preflight["command_scale"]
            preflight["fuel_command_scale"] = scale
            if not success or load_scale < 1.0:
                message = load_message
            if success:
                commands, success, backoff = self._whole_hold_preflight(
                    assembly, state, commands, duration
                )
                preflight["whole_hold_backoff"] = backoff
                preflight["whole_hold"] = (
                    backoff["selected_proof"]
                    if success
                    else backoff["candidates"][-1]["proof"]
                )
                if success:
                    original_scale = load_scale
                    load_scale *= backoff["selected_scale"]
                    preflight.update(
                        command_scale=load_scale,
                        pre_backoff_command_scale=original_scale,
                        whole_hold_backoff_scale=backoff["selected_scale"],
                        final_loads=assembly.attachment_load_audit(
                            state, self, commands
                        ),
                    )
                    if backoff["selected_scale"] < 1.0:
                        message = "attachment_whole_hold_command_backoff_admitted"
                        preflight["reason"] = message
                else:
                    # No endpoint-only or zero-command bypass is permitted.
                    load_scale = 0.0
                    message = (
                        "attachment_whole_hold_loads_not_proven: "
                        + backoff["candidates"][-1]["reason"]
                    )
                    preflight.update(passed=False, command_scale=0.0, reason=message)
            # Every reported wrench, residual and tank flow uses the final
            # commands, including a refused zero command before any propagation.
            flow = np.zeros(len(assembly.elements))
            for command, thruster in zip(commands, self.thrusters):
                flow[thruster.owner_index] += abs(command) / (
                    thruster.specific_impulse_s * STANDARD_GRAVITY
                )
        actual = matrix @ commands
        limits = np.array([thruster.max_force_n for thruster in self.thrusters])
        saturated = bool(
            scale < 1 - 1e-12
            or load_scale < 1 - 1e-12
            or np.any(np.abs(commands) >= limits * (1 - 1e-9))
        )
        return WrenchAllocation(
            success,
            message,
            commands,
            actual[:3],
            actual[3:],
            flow,
            float(np.linalg.norm(actual[:3] - force)),
            float(np.linalg.norm(actual[3:] - torque)),
            saturated,
            preflight,
        )

    def to_dict(self):
        """Return the thrusters, settings and modelling assumptions as a dict."""
        return {
            "thrusters": [thruster.to_dict() for thruster in self.thrusters],
            "torque_weight_per_m": self.torque_weight_per_m,
            "attachment_capacity_fraction": self.attachment_capacity_fraction,
            "attachment_backoff_scales": list(self.attachment_backoff_scales),
            "assumptions": [
                "signed channels are opposed nozzle pairs",
                "continuous throttling",
                "unobstructed exhaust; no plume-structure interaction",
                "no power or thermal model",
            ],
        }
