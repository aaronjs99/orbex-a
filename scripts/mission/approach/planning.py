# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu, Brett T. Lopez                *
# * Contact: {aaronjs, btlopez}@ucla.edu                    *
# *                                                         *
# ***********************************************************/

"""planning.py: Coupled planning of all chasers with the existing dynamic-tube backend.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import time
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np
from orbexa.common.contracts import SolverResult
from orbexa.control.mpc.cost import local_terminal_cost
from orbexa.control.tubes.model import TubeProfile
from orbexa.control.tubes.sample_hold import TUBE_MODEL_VERSION
from orbexa.control.tubes.specification import DynamicTubeSpec
from orbexa.models.dynamics.orbital import OrbitalDragDynamics

if TYPE_CHECKING:
    from orbexa.estimation.adaptation.belief import ParameterBelief
    from orbexa.mission.approach.models import ChaserConfig, MissionPhase
    from orbexa.mission.approach.scenario import CoupledController, MissionScenario
    from orbexa.mission.approach.state import CoupledMissionState


@dataclass
class ChaserPlan:
    """One chaser's solver result, tube profile, tube specification and tube record."""

    result: SolverResult
    profile: TubeProfile
    spec: DynamicTubeSpec
    tube: dict[str, Any]


@dataclass
class PlanningStep:
    """Outcome of one planning update for the fleet.

    Holds the prediction dynamics and parameters used, the plans and solver
    attempts by chaser ID, an overall success flag and failure messages. The dynamics
    are None when planning stopped before they were built.
    """

    dynamics: OrbitalDragDynamics | None
    parameters: dict[str, float]
    plans: dict[str, ChaserPlan] = field(default_factory=dict)
    attempts: dict[str, SolverResult] = field(default_factory=dict)
    success: bool = True
    messages: list[str] = field(default_factory=list)


class CoupledMissionPlanner:
    """Form one shared update; preserve sequential warm starts and joint checks.

    A subclass supplies the tube specification, bounds and other plant-specific hooks.
    Here they raise NotImplementedError. ``path_limits`` holds the PathLimits that let a
    stored plan follow the planned paths, or None when no stored plan will follow them.
    """

    path_limits = None

    def __init__(self, scenario: MissionScenario, controller: CoupledController):
        """Store the scenario, its config and the controller that solves each step."""
        self.scenario = scenario
        self.config = scenario.config
        self.controller = controller

    def tube_spec(
        self,
        belief: ParameterBelief,
        params: dict[str, float],
        anomaly: float,
        count: int,
        phi: np.ndarray,
        omega: np.ndarray,
        bandwidth: np.ndarray,
        *,
        chaser_id: str | None = None,
        center: np.ndarray | None = None,
    ) -> DynamicTubeSpec:
        """Return the DynamicTubeSpec for count nodes starting at anomaly (rad).

        A subclass supplies it from the belief, params and initial tube state.
        """
        raise NotImplementedError

    def problem_bounds(self, chaser, state, spec):
        """Return one chaser's state and input bounds; a subclass supplies them."""
        raise NotImplementedError

    def target_rotation_errors(self, count: int) -> tuple[float, ...]:
        """Return the errors of the previewed target rotation; a subclass supplies them.

        Outputs: one bound on the operator norm per node.
        """
        raise NotImplementedError

    def tube_profile_assumptions(self, spec):
        """Return a tube profile's assumptions; a subclass supplies them."""
        raise NotImplementedError

    def configure_terminal(self, spec, phase, state, goal, key):
        """Set whether spec enforces its terminal constraints; a subclass decides."""
        raise NotImplementedError

    def planning_peer_ids(self, chasers, state):
        """Return the fleet's chaser IDs for pair checks; a subclass supplies them."""
        raise NotImplementedError

    def expected_paths(
        self,
        state: CoupledMissionState,
        belief: ParameterBelief,
        phase: MissionPhase,
        chasers: Sequence[ChaserConfig],
    ) -> dict[str, np.ndarray]:
        """Return the positions (m) at which chasers without a plan are expected.

        A chaser follows its reference and keeps its present offset from it; the offset
        changes at its present rate. A straight line would be wrong next to a turning
        target.
        Outputs: one row per horizon node by chaser ID.
        """
        reference, q = self.scenario.reference, state.anomaly
        count = reference.horizon_steps_for_phase(phase)
        dynamics = OrbitalDragDynamics.from_parameters(
            belief.dynamics_params(self.scenario.truth)
        )
        elapsed = self.config.anom_step * np.arange(count)[:, None]
        paths = {}
        for chaser in chasers:
            center = np.asarray(state.centers[chaser.chaser_id], dtype=float)
            goal = reference.phase_reference_state(phase, chaser, center, q)
            nodes = reference.phase_reference_preview(
                phase, chaser, goal, q, count, dynamics
            )[0].T
            offset = center - nodes[0]
            paths[chaser.chaser_id] = nodes[:, :3] + offset[:3] + elapsed * offset[3:]
        return paths

    def plan(
        self,
        state: CoupledMissionState,
        belief: ParameterBelief,
        phase: MissionPhase,
        chasers: Sequence[ChaserConfig],
        previous_plans: dict[str, ChaserPlan],
        peer_paths: dict[str, np.ndarray] | None = None,
    ) -> PlanningStep:
        """Solve one coupled update, planning chasers in order with shared peer paths.

        Each chaser is planned against the already planned or previous plan of every
        peer, continued at constant velocity past its last node, or against the
        peer's expected path when none exists. It is warm started from its
        own previous plan. Planning stops at the first failed chaser, which is recorded
        in the attempts and messages and clears success. A ValueError,
        FloatingPointError or OverflowError raised by the controller's solve_step
        becomes a failed attempt. The same errors raised while building a chaser's tube
        specification, bounds, references or costs propagate, and the attempts already
        made in this call are lost. After all plans succeed, the planned tube separation
        check may add messages and clear success.
        Inputs: state, belief, phase, chasers; previous_plans by chaser ID;
            peer_paths, the expected paths of every chaser without a previous plan,
            which are computed for ``chasers`` when omitted.
        """
        scenario, cfg = self.scenario, self.config
        q = state.anomaly
        count = scenario.reference.horizon_steps_for_phase(phase)
        params = belief.dynamics_params(scenario.truth)
        dynamics = OrbitalDragDynamics.from_parameters(params)
        outcome = PlanningStep(dynamics=dynamics, parameters=params)
        ids = self.planning_peer_ids(chasers, state)
        lam = np.asarray(cfg.tube.sliding_gains)
        if peer_paths is None:
            unplanned = [c for c in chasers if c.chaser_id not in previous_plans]
            peer_paths = self.expected_paths(state, belief, phase, unplanned)
        for chaser in chasers:
            key = chaser.chaser_id
            spec = self.tube_spec(
                belief,
                params,
                q,
                count,
                state.phi[key],
                state.omega[key],
                state.bandwidth[key],
                chaser_id=key,
                center=state.centers[key],
            )
            problem_bounds = self.problem_bounds(chaser, state, spec)
            goal = scenario.reference.phase_reference_state(
                phase, chaser, state.centers[key], q
            )
            references, feedforward = scenario.reference.phase_reference_preview(
                phase, chaser, goal, q, count, dynamics
            )
            target = scenario.target.collision_params(phase.operation, q)
            rotation_at = getattr(scenario.target, "rotation_matrix_at", None)
            if callable(rotation_at):
                target["rotation_matrices"] = [
                    rotation_at(q + k * cfg.anom_step).tolist() for k in range(count)
                ]
            else:
                target["orientations"] = [
                    scenario.target.orientation_at(q + k * cfg.anom_step).tolist()
                    for k in range(count)
                ]
            target.update(
                robust_side_corridor=phase.operation == "docking"
                and target.get("shape") == "cylinder",
                docking_normal_body=chaser.docking_normal_body,
                safety_reserve=cfg.mission.target_barrier_clearance
                + scenario.safety.chaser_body_radius,
            )
            if target.get("shape") == "composite":
                target.update(
                    attachment_patch_id=chaser.attachment_patch_id,
                    attachment_component_id=chaser.attachment_component_id,
                    robust_attachment_corridor=phase.operation == "docking",
                    orientation_matrix_errors=self.target_rotation_errors(count),
                )
            if phase.operation == "rendezvous" and target.get("shape") != "composite":
                target["rendezvous_radius"] += target["safety_reserve"]
            # Arm an explicit terminal set only near the final approach.
            # Completion always checks that set, including the current tube.
            self.configure_terminal(spec, phase, state, goal, key)
            pairwise = []
            for other in ids:
                if other == key:
                    continue
                prior = outcome.plans.get(other, previous_plans.get(other))
                if prior is not None:
                    path = np.asarray(prior.result.state_trajectory).T
                    rad = np.asarray(prior.profile.position_radius)
                    node = np.arange(count) + (0 if other in outcome.plans else 1)
                    last = np.minimum(node, len(path) - 1)
                    beyond = cfg.anom_step * (node - last)[:, None]
                    path = path[last, :3] + beyond * path[last, 3:]
                    rad = rad[last]
                else:
                    path = peer_paths[other]
                    rad = np.full(count, np.linalg.norm(state.omega[other]))
                pairwise.append(
                    {
                        "other_chaser": other,
                        "reference_positions": path,
                        "tube_radius": rad,
                        "min_separation": scenario.safety.min_chaser_separation,
                    }
                )
            kwargs = {
                "state_cost_matrix": scenario.reference.phase_state_weights(phase),
                "input_cost_matrix": cfg.mpc.R,
                "dynamic_tube": spec.to_extra_params(),
                "target_params": target,
                "pairwise_constraints": pairwise,
            }
            if self.path_limits is not None:
                kwargs["path_half_spaces"] = self.path_limits.half_spaces(
                    peer_paths,
                    key,
                    target["rotation_matrices"],
                    target["orientation_matrix_errors"],
                )
            prior = previous_plans.get(key)
            if prior is not None:
                path = np.asarray(prior.result.state_trajectory)
                commands = np.asarray(prior.result.control_trajectory)
                kwargs["state_initial_guess"] = path[
                    :, np.minimum(np.arange(count) + 1, path.shape[1] - 1)
                ]
                kwargs["control_initial_guess"] = commands[
                    :, np.minimum(np.arange(count - 1) + 1, commands.shape[1] - 1)
                ]
            if cfg.mpc.reference_preview_enabled or spec.enforce_terminal:
                kwargs.update(state_reference=references, input_reference=feedforward)
            if cfg.mpc.terminal_cost_enabled:
                kwargs["terminal_cost_matrix"] = local_terminal_cost(
                    dynamics.state_matrix(q),
                    dynamics.input_matrix,
                    kwargs["state_cost_matrix"],
                    kwargs["input_cost_matrix"],
                    cfg.anom_step,
                )
            solve_started = time.perf_counter()
            try:
                result = self.controller.solve_step(
                    initial_state=state.centers[key],
                    final_state=goal,
                    control_input_0=feedforward[:, 0],
                    start_anom=q,
                    anom_step=cfg.anom_step,
                    num_steps=count,
                    dynamics=dynamics,
                    bounds=problem_bounds,
                    **kwargs,
                )
            except (ValueError, FloatingPointError, OverflowError) as error:
                # Unsupported numeric setup or a non-finite initial iterate is
                # a recorded failed attempt, never an infeasibility theorem or
                # an unrecorded mission exit. Programming errors still surface.
                result = SolverResult(
                    success=False,
                    solve_time=time.perf_counter() - solve_started,
                    message=f"Coupled MPC numeric setup failed: {error}",
                    solver_info={
                        "failure_stage": "numeric_problem_setup",
                        "exception_type": type(error).__name__,
                    },
                )
            outcome.attempts[key] = result
            if not result.success:
                outcome.success = False
                outcome.messages.append(f"{key}: {result.message}")
                break
            tube = result.solver_info["dynamic_tube"]
            profile = TubeProfile(
                phi=np.asarray(tube["phi"]),
                omega=np.asarray(tube["omega"]),
                time_grid=q + cfg.anom_step * np.arange(count),
                lambda_gain=lam,
                alpha=np.asarray(tube["alpha"]),
                input_reserve=np.asarray(tube["input_reserve"]),
                assumptions=self.tube_profile_assumptions(spec),
                tube_model_version=tube.get("tube_model_version", TUBE_MODEL_VERSION),
                hold_width=spec.hold_width,
                forcing={
                    name: np.asarray(tube[name])
                    for name in (
                        "base_forcing",
                        "hold_forcing",
                        "disturbance_bound",
                        "nominal_enclosure",
                        "phi_peak",
                        "omega_peak",
                        "velocity_peak",
                        "error_peak",
                        "velocity_derivative_bound",
                        "error_derivative_bound",
                        "sliding_derivative_bound",
                        "A_variation",
                        "nominal_reset_forcing_phi",
                        "nominal_reset_forcing_omega",
                    )
                    if name in tube
                }
                | (
                    {"measurement_forcing": np.asarray(tube["measurement_forcing"])}
                    if "measurement_forcing" in tube
                    else {}
                ),
            )
            outcome.plans[key] = ChaserPlan(
                result=result,
                profile=profile,
                spec=spec,
                tube=tube,
            )
        if outcome.success:
            outcome.messages.extend(
                scenario.safety.planned_separation_messages(outcome.plans)
            )
            outcome.success = not outcome.messages
        return outcome
