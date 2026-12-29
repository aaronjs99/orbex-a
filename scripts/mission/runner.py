"""runner.py: Observation-driven nonlinear ADTMPC mission orchestration.

Physical truth, sensors, set navigation, nominal planning, operational fallback
and evidence recording have separate interfaces. Expensive planning/proof work
is an offline simulation; recorded wall time does not claim a flight deadline.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from fractions import Fraction

import numpy as np
from orbexa.common.host import host_error
from orbexa.common.intervals import IntervalBox
from orbexa.common.serialization import fingerprint
from orbexa.control.actuation import BusActuatorRealization
from orbexa.control.fallback.records import PerformanceAttempt
from orbexa.control.last_burn import ShortBurn
from orbexa.control.terminal.contact import (
    ContactReachPolicy,
    ContactReferenceKinematics,
    contact_goal_speed_bound,
)
from orbexa.control.tubes.sensed import restart_tube
from orbexa.control.tubes.specification import ProspectiveContactConstraint
from orbexa.estimation.adaptation.nonlinear import NonlinearMissionAdaptation
from orbexa.estimation.navigation.allowance import NavigationAllowance
from orbexa.estimation.navigation.filter import BoundedNavigationFilter
from orbexa.estimation.navigation.sensors import SensorSuite
from orbexa.estimation.navigation.visibility import VisibilityGate
from orbexa.mission.ahead import AheadPlanner
from orbexa.mission.approach.physical.flight import BusAttitudeFlight
from orbexa.mission.approach.planning import PlanningStep
from orbexa.mission.approach.state import CoupledMissionState
from orbexa.mission.arrival import ArrivalAttempts
from orbexa.mission.drift_end import DriftEnd, fleet_coast_clearance
from orbexa.mission.drift_flight import DriftFlight
from orbexa.mission.execution.collection import UpdateCollections
from orbexa.mission.execution.coordinator import (
    AffineActuatorRealization,
    CommandDependentActuationPrior,
    NonlinearDenseExecutor,
)
from orbexa.mission.execution.rehearsal import (
    BlindRehearsal,
    OutageRehearsal,
    RehearsedSuccessors,
)
from orbexa.mission.lifecycle.nonlinear.observers import (
    PastNavigationAttitudeObserver,
)
from orbexa.mission.outage import OutageRetreat
from orbexa.mission.planning import (
    NonlinearMissionPlanner,
    NonlinearPlanningContext,
    outward_upper,
)
from orbexa.mission.profile import (
    IndependentTruthCase,
    NonlinearStudyOptions,
    compose_deployment,
    controller_prior,
    declared_position_limit_m,
    initial_target_state,
    reference_clock,
    reference_environment,
)
from orbexa.mission.records.recorder import NonlinearMissionRecorder
from orbexa.mission.safety.planner import NonlinearSafetyPlanner
from orbexa.mission.safety.setting import SafetySetting
from orbexa.mission.safety.target_bounds import (
    exact_norm_upper,
    observed_point_goal_bounds,
    preview_error_bounds,
)
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.targets.nonlinear import NonlinearTargetPreview, NonlinearTargetTruth
from orbexa.proofs.attitude import AttitudeFlowEncloser
from orbexa.proofs.nonlinear import NonlinearFlowEncloser
from orbexa.proofs.reachability import ReachabilityConfig


@dataclass
class UpdateLoopState:
    """Values one committed update hands to the next.

    The runner replaces it after every committed update, so a pickled runner can
    continue in another process.

    Attributes:
        phase: mission phase selected in the last update.
        previous: accepted plans, used only as the next NLP's initial guess.
        messages: failure messages collected so far.
        completed: whether the arrival requirement was met.
        valid: whether every update so far succeeded.
        next_update: index of the first update not yet attempted.
        wall_s: wall time (s) spent in the loop so far, over all processes.
    """

    phase: object
    previous: dict = field(default_factory=dict)
    messages: list = field(default_factory=list)
    completed: bool = False
    valid: bool = True
    next_update: int = 0
    wall_s: float = 0.0


class NonlinearMissionRunner:
    """Run one prospective case/arm; retain failed solves and actual backup motion."""

    def __init__(
        self,
        config,
        design,
        *,
        case: IndependentTruthCase,
        certificate_sink,
        options=None,
        adaptation_mode="adaptive",
        bandwidth_mode="dynamic",
        progress_sink=None,
        checkpoint_sink=None,
        snapshot_sink=None,
        controller_factory=None,
        initial_target_spin_prior=None,
    ):
        """Build every component of one case/arm run.

        Constructs the reference clock, model and truth model, flow enclosers, target
        preview, deployment scenario, navigation filter, adaptation, planner, recorder,
        dense executor and safety planner from config, design, case and options, and
        records the initial navigation estimate.
        Inputs: adaptation_mode is 'adaptive' or 'frozen' and bandwidth_mode is
        'dynamic' or 'fixed'; certificate_sink stores the full record of every hold,
        because the mission record keeps only an index of it; snapshot_sink receives this
        runner after every committed update, when ``loop`` holds all that the next update
        needs. Raises ValueError for an unknown arm, a missing certificate sink or an
        initial spin prior that does not cover the case, and TypeError for a non-case
        or non-callable controller_factory.
        """
        if adaptation_mode not in ("adaptive", "frozen") or bandwidth_mode not in (
            "dynamic",
            "fixed",
        ):
            raise ValueError(
                "Use the explicit adaptive/frozen and dynamic/fixed factorial arms"
            )
        if not isinstance(case, IndependentTruthCase):
            raise TypeError(
                "Supply an independently selected physical truth/noise case"
            )
        options = options or NonlinearStudyOptions()
        self.options = replace(options, sensor=replace(options.sensor, seed=case.seed))
        self.config = self.options.controller_config(config)
        self.design, self.case = design, case
        self.adaptation_mode, self.bandwidth_mode = adaptation_mode, bandwidth_mode
        self.checkpoint_sink, self.certificate_sink = checkpoint_sink, certificate_sink
        self.snapshot_sink = snapshot_sink
        if certificate_sink is None:
            raise ValueError(
                "Lightweight hold indexes require a durable full certificate sink"
            )
        self.clock = reference_clock(self.config, self.options)
        # A prospective domain declaration, never a reachability claim. All
        # executed enclosures must still stay inside the selected domain.
        self.model = reference_environment(
            self.config,
            sigma_target=self.options.target_sigma_prior_m2_kg,
            sigma_chaser=self.options.chaser_sigma_prior_m2_kg,
            relative_position_limit_m=declared_position_limit_m(
                self.config, self.options
            ),
        )
        self.truth_model = replace(
            self.model,
            sigma_target=case.target_sigma_m2_kg,
            sigma_chaser=case.chaser_sigma_m2_kg,
        )
        self.encloser = NonlinearFlowEncloser(ReachabilityConfig(max_step="0.00025"))
        # A piece per outer update makes every planning node the end of a piece.
        self.attitude_encloser = AttitudeFlowEncloser(
            ReachabilityConfig(max_step=self.config.anom_step)
        )
        template = design.target(
            self.config,
            initial_body_spin_rad_s=self.options.nominal_spin_vector,
            anomaly_domain=tuple(map(float, self.clock.q_domain)),
        )
        belief = controller_prior(self.config, self.options)
        e0, e1 = belief.feasible_sets["eccentricity"]
        first, last = (
            initial_target_state(self.config, e0),
            initial_target_state(self.config, e1),
        )
        target_prior = IntervalBox(
            (min(first[i], last[i]) for i in range(6)),
            (max(first[i], last[i]) for i in range(6)),
        )
        # A declared initial orbital-plane/phase prior, independent of the
        # chosen case. Delivered own-GNSS/relative packets subsequently narrow it.
        pad = (100.0, 0.0, 100.0, 0.0, 0.1, 0.1)
        target_prior = IntervalBox(
            tuple(v - exact(p) for v, p in zip(target_prior.lower, pad)),
            tuple(v + exact(p) for v, p in zip(target_prior.upper, pad)),
        )
        self.preview = NonlinearTargetPreview(
            template, self.clock, self.model, target_prior, preview_width_q=".03"
        )
        self.deployment, self.scenario = compose_deployment(
            self.config, design, self.preview, self.options
        )
        self.scenario.adaptation_mode = adaptation_mode
        self.scenario.progress_sink = progress_sink
        if controller_factory is not None:
            if not callable(controller_factory):
                raise TypeError(
                    "controller_factory must construct the declared MPC controller"
                )
            self.scenario.controller_factory = controller_factory
        self.chasers = self.scenario.fleet.chasers("multi")
        self.state = CoupledMissionState.initialize(self.chasers, self.config)
        nu = self.clock.point(0).rate_s_inv
        initial_radius = np.r_[
            np.full(3, self.options.initial_position_radius_m),
            np.full(3, self.options.initial_velocity_radius_m_s / nu),
        ]
        initial_boxes = {
            c.chaser_id: IntervalBox.from_center_radius(c.initial_state, initial_radius)
            for c in self.chasers
        }
        spin_prior = (
            IntervalBox.from_center_radius(
                self.options.nominal_spin_vector, (0.002, 0.002, 0.008)
            )
            if initial_target_spin_prior is None
            else initial_target_spin_prior
        )
        if (
            not isinstance(spin_prior, IntervalBox)
            or spin_prior.dimension != 3
            or not spin_prior.contains(IntervalBox.point(case.spin_vector))
            or any(
                max(abs(lo), abs(hi)) > self.options.target_rate_bound_rad_s
                for lo, hi in zip(spin_prior.lower, spin_prior.upper)
            )
        ):
            raise ValueError(
                "Declared initial spin prior must cover the selected case inside the configured rate domain"
            )
        self.navigation = BoundedNavigationFilter(
            initial_boxes,
            target_prior,
            self.clock,
            self.model,
            initial_target_rotation=self.preview.rotation_matrix_at(0),
            initial_target_rotation_error=self.options.initial_target_orientation_error,
            target_rate_bound_rad_s=self.options.target_rate_bound_rad_s,
            target_acceleration_bound_rad_s2=self.options.target_acceleration_bound_rad_s2,
            initial_target_rate_box=spin_prior,
            sensor_fingerprints=(self.options.sensor.fingerprint,),
            persistent_range_error_m=self.options.sensor.range_bias_m,
        )
        for key in self.state.states:
            self.state.omega[key] = initial_radius[:3].copy()
            self.state.phi[key] = (
                initial_radius[3:] + self.config.tube.sliding_gains * initial_radius[:3]
            )
        realization_rng = np.random.default_rng(case.seed + 938921)
        truth_relative = {
            key: value + realization_rng.uniform(-0.25, 0.25, 6) * initial_radius
            for key, value in self.state.states.items()
        }
        physical_template = replace(
            template, initial_body_angular_velocity=case.spin_vector
        )
        self.truth_target = NonlinearTargetTruth(
            physical_template,
            self.clock,
            self.truth_model,
            initial_target_state(self.config, case.initial_eccentricity),
        )
        gain = np.diag(
            1
            + realization_rng.uniform(
                -self.options.actuator_gain_error, self.options.actuator_gain_error, 3
            )
        )
        from scipy.spatial.transform import Rotation

        axis = realization_rng.normal(size=3)
        axis /= np.linalg.norm(axis)
        tilt = Rotation.from_rotvec(
            axis
            * realization_rng.uniform(
                -self.options.actuator_axis_error_rad,
                self.options.actuator_axis_error_rad,
            )
        ).as_matrix()
        realization = (
            tuple(map(tuple, tilt @ gain)),
            tuple(
                realization_rng.uniform(
                    -self.options.actuator_bias_m_per_rad2,
                    self.options.actuator_bias_m_per_rad2,
                    3,
                )
            ),
        )
        self.pointing_allowance_rad = self._pointing_allowance_rad()
        self.bus_flight = (
            None
            if self.options.thrust_pointing is None
            else BusAttitudeFlight(
                design.attitude_tracker(),
                PastNavigationAttitudeObserver(
                    self.model,
                    inertia_kg_m2=template.inertia,
                    gravity_gradient=template.gravity_gradient,
                    clock=self.clock,
                ),
                self.truth_target,
                self.clock,
                {c.chaser_id: c.docking_normal_body for c in self.chasers},
            )
        )
        actuator = (
            AffineActuatorRealization(*realization)
            if self.bus_flight is None
            else BusActuatorRealization(
                *realization,
                pointing_rad=self.pointing_allowance_rad,
                bus=self.bus_flight,
            )
        )
        self.adaptation = NonlinearMissionAdaptation(
            self.model,
            self.scenario.initial_belief.copy(),
            self.clock,
            initial_boxes,
            mode=adaptation_mode,
            encloser=self.encloser,
            initial_orbit_conditioning=self.options.initial_orbit_conditioning,
            membership_policy=self.options.membership_policy,
            membership_window_holds=self.options.membership_window_holds,
            membership_max_nuisance_cells=self.options.membership_max_nuisance_cells,
            membership_max_flow_evaluations_per_candidate=self.options.membership_max_flow_evaluations_per_candidate,
        )
        self.planner = NonlinearMissionPlanner(
            self.scenario,
            self.scenario.create_controller(),
            encloser=self.encloser,
            planning_workers=self.options.planning_workers,
            nominal_endpoint_error_abs=np.r_[
                np.full(3, self.options.nominal_position_transfer_budget_m),
                np.full(3, self.options.nominal_velocity_transfer_budget_m_per_rad),
            ],
            stage_peak_padding_abs=np.r_[
                np.full(3, self.options.sliding_peak_padding_m_per_rad),
                np.full(3, self.options.position_peak_padding_m),
            ],
        )
        self.recorder = NonlinearMissionRecorder(
            self.scenario,
            self.chasers,
            self.state,
            self.adaptation.belief,
            truth_target=self.truth_target,
            truth_relatives=truth_relative,
            model_bounds=self.model,
            truth_model=self.truth_model,
            clock=self.clock,
            study_options=self.options,
            case=case,
        )
        self.executor = NonlinearDenseExecutor(
            self.scenario,
            navigation=self.navigation,
            truth_target=self.truth_target,
            truth_relative_by_agent=truth_relative,
            clock=self.clock,
            model_bounds=self.model,
            point_truth=self.truth_model,
            sensor_suite=SensorSuite(
                self.options.sensor,
                visibility=(
                    None
                    if self.options.sensor_visibility is None
                    else VisibilityGate(
                        design.geometry,
                        self.options.sensor_visibility,
                        {c.chaser_id: c.docking_normal_body for c in self.chasers},
                    )
                ),
            ),
            actuator_realization=actuator,
            actuation_prior=CommandDependentActuationPrior(
                gain_error=self.options.actuator_gain_error,
                tilt_rad=self.options.actuator_axis_error_rad,
                bias_abs=self.options.actuator_bias_m_per_rad2,
                pointing_rad=self.pointing_allowance_rad,
                command_abs_limit=max(
                    abs(float(bound[key]))
                    for bound in self.config.mpc.input_bounds
                    for key in ("lower", "upper")
                ),
            ),
            encloser=self.encloser,
            certificate_sink=certificate_sink,
            maximum_blackout_q=".0005",
            planning_model_validator=self._validate_contracted_model,
            completed_hold_sink=self.recorder.record_completed_hold,
        )
        self.safety = NonlinearSafetyPlanner(
            SafetySetting(
                self.scenario,
                self.model,
                self.clock,
                design,
                self.options,
                near_feedback_subdivisions=self.options.near_feedback_subdivisions,
            ),
            encloser=self.encloser,
            attitude_encloser=self.attitude_encloser,
        )
        rehearsal = OutageRehearsal(self.executor)
        self.executor.successor_preparer = RehearsedSuccessors(
            self.safety.prepare_successor, rehearsal
        )
        self.outage = OutageRetreat(self.safety, rehearsal, self.config.anom_step)
        self.drift_end = (
            DriftEnd(
                self.safety.forecaster,
                rehearsal,
                self.navigation,
                fleet_coast_clearance(self.model, self.clock, design),
                self._last_burn(),
                orbits=self.options.drift_end_orbits,
                update=self.config.anom_step,
                room=self.options.planning_ahead_updates,
            )
            if self.options.drift_end_orbits
            else None
        )
        self.ahead = (
            AheadPlanner(
                self.scenario,
                self.safety,
                self.planner,
                self.navigation,
                rehearsal,
                updates=self.options.planning_ahead_updates,
            )
            if self.options.planning_ahead_updates
            else None
        )
        self.allowance = NavigationAllowance(
            self.options.sensor,
            self.options.observation_position_floor_m,
            self.options.observation_velocity_floor_m_per_rad,
        )
        self._record_navigation(self.navigation.estimate())
        self.arrival = ArrivalAttempts(self.options.arrival_attempts)
        self.blind_rehearsals = []
        self.failure_events = []
        self.update_wall_timing = []
        self._attempt_timing = None
        self.loop = None

    def _record_navigation(self, estimate):
        """Record a navigation estimate and show it to the attitude feedback."""
        self.recorder.record_navigation(estimate)
        if self.bus_flight is not None:
            self.bus_flight.observe(self.recorder.navigation[-1])

    def _pointing_allowance_rad(self):
        """Return the thrust direction error (rad) charged for the bus attitude.

        It covers the longest hold at any clock rate of the mission, and is zero when
        the study declares no pointing limits.
        """
        if self.options.thrust_pointing is None:
            return 0
        rate = self.clock.interval_bounds(self.clock.q_domain)["rate_s_inv"]
        hold = exact(self.config.anom_step) / self.config.tube.feedback_substeps
        return self.options.thrust_pointing.allowance_rad(
            hold / rate.lower[0], rate.upper[0]
        )

    def _fallback_window_s(self):
        """Return the time (s) that the stored fallback plan still covers from now.

        A lower bound on the physical time to the end of the proved plan, or None
        before the first plan.
        """
        if self.executor.runtime is None:
            return None
        end = self.executor.runtime.active_fallback.certificate.end
        return float(
            self.clock.elapsed_bounds(exact(self.truth_target.current_q), end).lower[0]
        )

    def _rehearse_blind(self, update):
        """Record how long the stored plan is proved if all sensors fail now."""
        started = time.perf_counter()
        flight = BlindRehearsal(
            self.executor.runtime.active_fallback, self.executor.actuation_prior
        )(self.executor.observations())
        start = Fraction(flight["exact_start"])
        proved, planned = (
            float(self.clock.elapsed_bounds(start, Fraction(flight[key])).lower[0])
            for key in ("exact_end", "exact_plan_end")
        )
        self.blind_rehearsals.append(
            {
                "update": update,
                "proved_s": proved,
                "plan_s": planned,
                **flight,
                "wall_s": time.perf_counter() - started,
            }
        )

    def _last_burn(self):
        """Return the ShortBurn that the thrusters of a chaser can make in any direction."""
        limit = min(
            abs(float(bound[key]))
            for bound in self.config.mpc.input_bounds
            for key in ("lower", "upper")
        )
        error = self.executor.actuation_prior.error_for_component_limits((limit, 0, 0))
        return ShortBurn(limit, float(max(error)) / limit)

    def _engines_stopped(self, estimate):
        """Return whether the fleet stops its engines now, and record the event."""
        with self.executor.stages.during("DRIFT_PROOF"):
            stop = self.drift_end(self.executor.runtime, estimate)
        if stop is None:
            return False
        rate = self.clock.point(stop.q).rate_s_inv
        hold = exact(self.config.anom_step) / self.config.tube.feedback_substeps
        self.executor.actuator.begin_hold(stop.q, hold)
        flight = DriftFlight(
            self.executor.point_truth,
            self.truth_target,
            self.executor.actuator,
            self.drift_end.proof.body.parts,
        )
        self.failure_events.append(
            {
                "stage": "ENGINES_STOPPED",
                "actual_exact_q": str(self.truth_target.current_q),
                "reason": "No chaser is measured, and no later update is known after "
                "which the fleet is proved to drift without contact",
                "last_burn_m_s": {
                    key: (rate * burn).tolist() for key, burn in stop.burns.items()
                },
                "drift": stop.drift.as_dict(),
                "simulated_drift": flight(self.executor.truth_relative_by_agent, stop),
            }
        )
        return True

    def _finish_attempt_timing(self, status, used_fallback=None):
        """Include refused tails, execution proofs and durable checkpoints."""
        row = self._attempt_timing
        if row is None:
            return
        now = time.perf_counter()
        start = row["started"]
        planned = row.get("planned")
        period = self.clock.elapsed_bounds(
            row["q"], row["q"] + exact(self.config.anom_step)
        )
        lower, upper = float(period.lower[0]), float(period.upper[0])
        full = now - start
        ready = None if planned is None else planned - start
        classification = (
            "MISS" if full > upper else "WITHIN" if full <= lower else "UNKNOWN"
        )
        self.update_wall_timing.append(
            {
                "update": row["update"],
                "status": status,
                "exact_start_q": str(row["q"]),
                "actual_end_exact_q": str(self.truth_target.current_q),
                "planning_and_proof_wall_s": ready,
                "execution_qualification_wall_s": None
                if planned is None
                else now - planned,
                "full_attempt_wall_s": full,
                "fallback_window_at_start_s": row["fallback_window_s"],
                "physical_outer_duration_s": (lower + upper) / 2,
                "physical_outer_duration_bounds_s": (lower, upper),
                "actual_committed_physical_duration_s": float(
                    self.truth_target.physical_time_at(self.truth_target.current_q)
                    - row["physical_start"]
                ),
                "used_fallback": used_fallback,
                **self.executor.stages.record(),
                "ready_within_physical_outer_period": None
                if ready is None
                else ready <= lower,
                "deadline_miss_full_update": classification == "MISS",
                "full_update_deadline_status": classification,
                "scope": "Offline sequential attempted update through durable checkpoint; includes refused physical tails",
            }
        )
        self._attempt_timing = None

    def _record_failure(self, stage, error):
        """Retain the physical tail even if downstream bookkeeping refuses.

        An error caused by the computer, such as a full disk, is raised again. It
        stops the process and is not an outcome of the mission.
        """
        if host_error(error) is not None:
            raise error
        self._finish_attempt_timing(stage)
        from orbexa.control.fallback.refuge import exact_record

        event = {
            "stage": stage,
            "error_type": type(error).__name__,
            "reason": str(error),
            "actual_exact_q": str(self.truth_target.current_q),
            "actual_truth_relative": {
                key: value.tolist()
                for key, value in self.executor.truth_relative_by_agent.items()
            },
            "actual_target_state": self.truth_target._current_state.tolist(),
            "execution_event": exact_record(getattr(error, "event", None)),
            "recorded_outer_endpoint_q": self.recorder.arrays.q_history[-1],
            "remaining_safe_q": None
            if self.executor.runtime is None
            else str(
                self.executor.runtime.active_fallback.certificate.end
                - self.executor.runtime.q
            ),
        }
        self.failure_events.append(event)
        self.recorder.all_certified = False
        return stage + ": " + str(error)

    def _validate_contracted_model(self, model, global_model):
        """Return whether a contracted model is consistent with the runner.

        True when the global model matches the runner's model, the contracted model
        matches the adaptation's active model and the adaptation has candidates.
        """
        return (
            global_model.fingerprint == self.model.fingerprint
            and model.fingerprint == self.adaptation.active_model.fingerprint
            and bool(self.adaptation.candidates)
        )

    def _planning_context(self, estimate, phase, initial=None):
        """Build the planning context and its record for a navigation estimate.

        Encloses the observed target forecast and its preview error, derives the
        observation allowance and, for docking, prospective contact constraints.
        Inputs: the horizon starts at the estimate, or at the later FleetInitialSet
        ``initial`` when one is given.
        Outputs: the (NonlinearPlanningContext, record) pair. Raises ValueError when a
        forecast is unresolved, navigation is not valid for docking or the contact
        sources change during construction.
        """
        cfg = self.config
        event = estimate if initial is None else initial
        q = exact(event.exact_event_q)
        count = self.scenario.reference.horizon_steps_for_phase(phase)
        width = (count - 1) * exact(cfg.anom_step)
        future = self.safety.forecaster.target(event, width)
        span = q + width - exact(estimate.exact_event_q)
        attitude = self.safety.forecaster.attitude(
            estimate,
            future
            if initial is None
            else self.safety.forecaster.target(estimate, span),
        )
        acceleration = self.navigation.verify_angular_acceleration_bound(attitude)
        bounds = preview_error_bounds(
            attitude,
            self.preview,
            self.clock,
            self.chasers,
            [q + i * exact(cfg.anom_step) for i in range(count)],
        )
        serialized_bounds = {
            k: (str(v) if isinstance(v, Fraction) else v) for k, v in bounds.items()
        }
        forecast_witness = {
            "kind": "moving_goal_forecast",
            "exact_q": str(q),
            "target_flow": future,
            "attitude_flow": attitude,
            "preview_error": serialized_bounds,
        }
        forecast_witness["identity"] = fingerprint(forecast_witness)
        forecast_sink = getattr(self, "certificate_sink", None)
        if forecast_sink is not None:
            forecast_sink(forecast_witness)
        retained_bounds = serialized_bounds
        if forecast_sink is not None:
            # The record of every node was acknowledged by the archive.
            # The retained mission context carries only their exact identity
            # and the bound actually charged to the planning formulation.
            retained_bounds = {
                key: value
                for key, value in serialized_bounds.items()
                if key != "records"
            }
        observation, allowance_record = self.allowance(
            estimate,
            span=span,
            step=self.config.anom_step,
            rate_s_inv=self.clock.point(q).rate_s_inv,
        )
        model = self.adaptation.active_model
        residual_target = future
        if model.fingerprint != self.model.fingerprint:
            residual_target = self.encloser.enclose_target(
                event.target_ephemeris_box,
                (q, q),
                (width, width),
                model,
                self.clock,
                event.physical_time_box,
            )
            if not residual_target.proven:
                raise ValueError(
                    "Adaptive physical forecast unresolved: " + residual_target.reason
                )

        contact_by_agent = contact_forecast = navigation_id = None
        if phase.operation == "docking":
            if estimate.status != "VALID":
                raise ValueError(
                    "Prospective contact forecast requires the current valid navigation event"
                )
            navigation_id = estimate.fingerprint
            global_target_id = future.fingerprint
            attitude_id = attitude.fingerprint
            source = {
                "kind": "current-navigation-future-contact-forecast-v1",
                "exact_start_q": str(q),
                "exact_step_q": str(exact(cfg.anom_step)),
                "navigation_q": str(exact(estimate.exact_event_q)),
                "navigation_fingerprint": navigation_id,
                "clock_fingerprint": self.clock.fingerprint,
                "global_model_fingerprint": self.model.fingerprint,
                "global_target_flow_fingerprint": global_target_id,
                "attitude_flow_fingerprint": attitude_id,
                "moving_goal_forecast_id": forecast_witness["identity"],
                "residual_model_fingerprint": model.fingerprint,
                "residual_target_flow_fingerprint": residual_target.fingerprint,
                "frame": "reference-orbit-frame-v1",
            }
            contact_by_agent = {}
            for chaser in self.chasers:
                key = chaser.chaser_id
                nodes = []
                for index, point_record in enumerate(bounds["records"]):
                    node_q = exact(point_record["exact_q"])
                    if node_q != q + index * exact(cfg.anom_step):
                        raise ValueError(
                            "Future contact node differs from the declared exact prediction grid"
                        )
                    goal = tuple(
                        map(
                            exact,
                            self.preview.docking_state(
                                chaser.docking_point_body, float(node_q)
                            ),
                        )
                    )
                    goal_id = fingerprint(
                        {
                            "kind": "future-contact-goal-v1",
                            "agent_id": key,
                            "exact_q": str(node_q),
                            "moving_goal_forecast_id": forecast_witness["identity"],
                            "point_record_id": fingerprint(point_record),
                            "observed_goal": tuple(map(str, goal)),
                        }
                    )
                    reference = ContactReferenceKinematics(
                        point_record["numerical_preview_rotation"],
                        point_record["numerical_preview_body_rate"],
                        point_record["rotation_operator_error_upper"],
                        goal_id,
                        self.clock.fingerprint,
                        node_q,
                    )
                    rate = point_record["body_rate"]
                    error = point_record["goals"][key]
                    speed = contact_goal_speed_bound(
                        goal,
                        error["position_norm_upper"],
                        error["velocity_norm_upper"],
                        self.clock.interval_bounds((node_q, node_q))["rate_s_inv"],
                        IntervalBox(rate["exact_lower"], rate["exact_upper"]),
                        reference_kinematics=reference,
                    )
                    nodes.append(
                        {
                            "index": index,
                            "exact_q": str(node_q),
                            "goal_bound_id": goal_id,
                            "goal_speed_bound": speed.as_dict(),
                        }
                    )
                # These are the unchanged capture/vehicle declarations also
                # used by the independent same-event and lifecycle gates.
                reach_policy = ContactReachPolicy(
                    chaser.docking_standoff, self.design.arm_reach_m, 0.01
                )
                contact_by_agent[key] = ProspectiveContactConstraint.from_dict(
                    {
                        "schema": "orbexa.prospective-contact-terminal.v1",
                        "source": dict(source, agent_id=key),
                        "nodes": nodes,
                        "limits": {
                            "max_spin_error_rad_s": 0.001,
                            "gripper_offset_m": self.design.chaser.gripper_offset_m,
                            "max_relative_speed_m_s": 0.01,
                        },
                        "reach_policy": reach_policy.as_dict(),
                    }
                )
            if (
                future.fingerprint != global_target_id
                or attitude.fingerprint != attitude_id
                or estimate.fingerprint != navigation_id
            ):
                raise ValueError(
                    "Prospective contact forecast sources changed during construction"
                )
            contact_forecast = {
                "kind": "prospective_contact_forecast",
                "exact_q": str(q),
                "navigation_fingerprint": navigation_id,
                "moving_goal_forecast_id": forecast_witness["identity"],
                "constraints": {
                    key: value.as_dict() for key, value in contact_by_agent.items()
                },
            }
            contact_forecast["identity"] = fingerprint(contact_forecast)
            if forecast_sink is not None:
                forecast_sink(contact_forecast)
        context = NonlinearPlanningContext(
            q,
            model,
            self.clock,
            residual_target,
            observation,
            np.full(3, self.options.fallback_actuator_error_m_per_rad2),
            tuple(
                outward_upper(Fraction(row["rotation_operator_error_upper"]))
                for row in bounds["records"]
            ),
            # The arrival may be lost before a plan made ahead starts.
            cfg.mpc.terminal_dwell_updates
            - (self.recorder.dwell if initial is None else 0),
            self.bandwidth_mode == "fixed",
            outward_upper(bounds["position_error_norm_upper"]),
            outward_upper(bounds["velocity_error_norm_upper"]),
            contact_terminal_by_agent=contact_by_agent,
            navigation_fingerprint=navigation_id,
            path_limits=None
            if initial is None
            else self.safety.path_limits(initial, estimate),
        )
        record = dict(
            exact_q=str(q),
            plant_fingerprint=model.fingerprint,
            global_plant_fingerprint=self.model.fingerprint,
            target_flow_fingerprint=residual_target.fingerprint,
            attitude_flow_fingerprint=attitude.fingerprint,
            observation_error_abs=observation.tolist(),
            actuator_error_abs=[self.options.fallback_actuator_error_m_per_rad2] * 3,
            observation_planning_allowance={
                **allowance_record,
                "scope": "Prospective planning budget; per-hold navigation-support gate remains authoritative",
            },
            preview_error=retained_bounds,
            moving_goal_forecast_id=forecast_witness["identity"],
            moving_goal_forecast_archived=forecast_sink is not None,
            **(
                {}
                if forecast_sink is not None
                else {
                    "moving_goal_forecast_witness": dict(
                        forecast_witness,
                        target_flow=future.as_dict(),
                        attitude_flow=attitude.as_dict(),
                    )
                }
            ),
            angular_acceleration_check=acceleration,
        )
        if contact_forecast is not None:
            record.update(
                prospective_contact_forecast_id=contact_forecast["identity"],
                prospective_contact_forecast_archived=forecast_sink is not None,
                contact_terminal_ids={
                    key: value.identity for key, value in contact_by_agent.items()
                },
                **(
                    {}
                    if forecast_sink is not None
                    else {"prospective_contact_forecast_witness": contact_forecast}
                ),
            )
        return context, record

    def _plan(self, update, estimate, phase, previous):
        """Plan from the current estimate and record the outcome.

        The first update only acquires measurements, and a planning period above one
        leaves updates without a plan. Inputs: ``previous`` holds the accepted plans of
        the last update, the optimizer's initial guess.
        Outputs: the PlanningStep and the PerformanceAttempt that explains why this
        update has no plan, or None.
        """
        planning = None
        context_record = {}
        failed = None
        try:
            context, context_record = self._planning_context(estimate, phase)
            self.planner.install_context(context)
            if update == 0:
                failed = PerformanceAttempt(
                    "SENSOR_PRIMING",
                    "Initial delayed observations are acquired during certified holding",
                    solver_id=self.scenario.solver_id,
                )
            elif (update - 1) % self.options.planning_period_updates:
                failed = PerformanceAttempt(
                    "BETWEEN_PLANS",
                    "The declared planning period keeps this update on the stored fallback plan",
                    solver_id=self.scenario.solver_id,
                )
            else:
                planning = self.planner.plan(
                    self.state,
                    self.adaptation.belief,
                    phase,
                    self.chasers,
                    previous,
                )
                if not planning.success:
                    failed = PerformanceAttempt(
                        "SOLVER_FAILED",
                        "; ".join(planning.messages),
                        solver_id=self.scenario.solver_id,
                    )
        except (ValueError, ArithmeticError) as error:
            failed = PerformanceAttempt(
                "PLANNING_REFUSED", str(error), solver_id=self.scenario.solver_id
            )
        if planning is None:
            planning = PlanningStep(
                dynamics=None,
                parameters={},
                success=False,
                messages=[] if failed is None else [failed.message],
            )
        self.recorder.record_planning(planning, self.state, phase, context_record)
        return planning, failed

    def _plan_ahead(self, update, estimate, phase):
        """Start the next ahead job when none runs; the stored plan flies the update.

        Outputs: a PlanningStep without plans and the PerformanceAttempt that says so.
        """
        flown = PlanningStep(dynamics=None, parameters={}, success=False)
        planning, state, context_record = flown, self.state, {}
        if update and self.ahead.job is None:
            self.executor.stages.enter("PLANNING")
            job = self.ahead.start(
                update,
                self.executor.runtime,
                estimate,
                phase,
                state=self.state,
                belief=self.adaptation.belief,
                chasers=self.chasers,
                context_for=self._planning_context,
                certificate_sink=self.certificate_sink,
            )
            planning, state, context_record = job.planning, job.state, job.context
        self.recorder.record_planning(planning, state, phase, context_record)
        return flown, PerformanceAttempt(
            "PLANNED_AHEAD",
            "The fleet flies its stored plan while the next one is computed",
            solver_id=self.scenario.solver_id,
        )

    def _restart_tubes(self):
        """Take the tubes of the controller state from the current navigation boxes.

        A carried tube covers the worst errors of all past holds. The boxes prove a much
        smaller one. State change: ``phi`` and ``omega`` of each chaser whose box proves
        a tube that is no larger on any axis. The nominal centers stay.
        """
        boxes = self.navigation.estimate().relative_state_box_by_agent
        for key, box in boxes.items():
            with self.executor.stages.own(key):
                self.state.phi[key], self.state.omega[key] = restart_tube(
                    box,
                    self.state.centers[key],
                    self.state.phi[key],
                    self.state.omega[key],
                    self.config.tube.sliding_gains,
                )

    def _terminal(self, estimate, phase):
        """Evaluate whole-tube terminal admission for the current estimate.

        Bounds each chaser's position and velocity against its observed goal, applies
        the docking tolerances and contact-speed admission, lets the present arrival
        attempt judge the endpoint, and records the result.
        Outputs: True when the entry of this attempt was by its deadline and the dwell
        reaches the configured terminal dwell updates.
        """
        bounds = {}
        observed_goals = {}
        valid = (
            phase.operation == "docking"
            and estimate.status == "VALID"
            and self.arrival.deadline is not None
        )
        exact_q = exact(estimate.exact_event_q)
        q = float(exact_q)
        goal_bounds = observed_point_goal_bounds(
            estimate, self.preview, self.clock, self.chasers
        )
        physical_rate_upper = self.clock.interval_bounds(
            (estimate.exact_event_q, estimate.exact_event_q)
        )["rate_s_inv"].upper[0]
        for chaser in self.chasers:
            key = chaser.chaser_id
            goal = self.preview.docking_state(chaser.docking_point_body, q)
            observed_goals[key] = list(map(float, goal))
            p = exact_norm_upper(
                abs(exact(c) - exact(g)) + exact(o)
                for c, g, o in zip(
                    self.state.centers[key][:3], goal[:3], self.state.omega[key]
                )
            )
            v = exact_norm_upper(
                abs(exact(c) - exact(g)) + exact(f) + exact(l) * exact(o)
                for c, g, f, l, o in zip(
                    self.state.centers[key][3:],
                    goal[3:],
                    self.state.phi[key],
                    self.config.tube.sliding_gains,
                    self.state.omega[key],
                )
            )
            p += goal_bounds["goals"][key]["position_error_norm_upper"]
            v += goal_bounds["goals"][key]["velocity_error_norm_upper"]
            bounds[key] = (outward_upper(p), outward_upper(v))
            saved_p, saved_v = map(exact, bounds[key])
            valid &= saved_p <= exact(
                self.config.mpc.docking_position_tolerance
            ) and saved_v <= exact(self.config.mpc.docking_velocity_tolerance)
            # Inertial relative velocity error is nu*C*(ev+Z*ep).
            # Keep the physical contact admission stricter than 10 mm/s.
            valid &= physical_rate_upper * (saved_p + saved_v) <= exact(".01")
        deadline = self.arrival.deadline
        contact_record = None
        from orbexa.control.fallback.refuge import exact_record

        goal_record = exact_record(goal_bounds)
        eligible = phase.operation == "docking" and deadline is not None
        if eligible:
            from orbexa.mission.lifecycle.nonlinear.boundary import (
                terminal_contact_speed_record,
            )

            contact_record = terminal_contact_speed_record(
                navigation=self.recorder.navigation[-1],
                observed_goal_states=observed_goals,
                goal_bounds=goal_record,
                centers=self.state.centers,
                phi=self.state.phi,
                omega=self.state.omega,
                lambda_gain=self.config.tube.sliding_gains,
                docking_points={
                    c.chaser_id: c.docking_point_body for c in self.chasers
                },
                docking_standoffs={
                    c.chaser_id: c.docking_standoff for c in self.chasers
                },
                clock=self.clock,
                expected_model_fingerprint=self.model.fingerprint,
                vehicle_design=self.design.as_dict(),
                approach_bounds={
                    key: {"position_m": float(p), "velocity_m_per_rad": float(v)}
                    for key, (p, v) in bounds.items()
                },
            )
            valid &= contact_record["admissible"]
        admitted = self.arrival.judge(exact_q, bool(valid))
        self.planner.absolute_deadline_q = self.arrival.deadline
        self.recorder.record_terminal(bounds, admissible=admitted, phase=phase)
        self.recorder.terminal_records[-1].update(
            moving_goal_bound=goal_record,
            exact_q=str(exact_q),
            arrival_deadline=None if deadline is None else str(deadline),
            observed_goal_states=observed_goals if eligible else None,
            contact_speed_admission=contact_record,
        )
        return (
            self.arrival.entered
            and self.recorder.dwell >= self.config.mpc.terminal_dwell_updates
        )

    def run(self, *, mission="multi", steps=None):
        """Run the update loop and return the mission result.

        Each update navigates, selects the phase, prepares or reuses a fallback runtime,
        plans, executes and records. The loop stops on completion, an invalid update,
        a refusal, stopped engines or the update budget; the result metadata gains
        timing, planning schedule and arrival state. A runner restored from a snapshot
        continues at ``loop.next_update``.
        Inputs: mission must be 'multi'; steps overrides the update budget.
        Raises ValueError for another mission or a budget below 1.
        """
        if mission != "multi":
            raise ValueError(
                "This profile qualifies the complete multi-chaser deployment"
            )
        maximum = self.options.maximum_updates if steps is None else int(steps)
        if maximum < 1:
            raise ValueError("A positive finite update budget is required")
        if self.loop is None:
            self.loop = UpdateLoopState(self.scenario.reference.initial_phase())
            self.recorder.emit_progress("start")
        loop = self.loop
        phase, previous, messages = loop.phase, loop.previous, loop.messages
        completed, valid = loop.completed, loop.valid
        wall_start = time.perf_counter() - loop.wall_s
        collections = UpdateCollections() if self.ahead is not None else None
        for update in range(loop.next_update, maximum):
            if completed or not valid:
                break
            started = time.perf_counter()
            self.executor.stages.restart("UPDATE_START")
            self._attempt_timing = {
                "update": update,
                "started": started,
                "q": exact(self.truth_target.current_q),
                "physical_start": self.truth_target.physical_time_at(
                    self.truth_target.current_q
                ),
                "fallback_window_s": self._fallback_window_s(),
            }
            estimate = self.navigation.estimate()
            self.preview.update_observation(estimate)
            if self.ahead is None:
                self.scenario.reference.rejoin(phase, self.state, self.chasers)
            phase = self.scenario.reference.select_phase(
                phase, self.state, self.chasers
            )
            if phase.operation == "docking" and self.arrival.deadline is None:
                distances = [
                    np.linalg.norm(
                        self.state.centers[c.chaser_id][:3]
                        - self.preview.docking_state(
                            c.docking_point_body, self.state.anomaly
                        )[:3]
                    )
                    for c in self.chasers
                ]
                if max(distances) <= self.config.mission.terminal_activation_distance:
                    self.arrival.anchor(
                        update,
                        estimate.exact_event_q
                        + (self.scenario.reference.horizon_steps_for_phase(phase) - 1)
                        * exact(self.config.anom_step),
                        max(distances),
                    )
                    self.planner.absolute_deadline_q = self.arrival.deadline
            if self.executor.runtime is not None:
                ahead, changes = self.ahead is not None, []
                if ahead:
                    admit = None if self.drift_end is None else self.drift_end.admit
                    changes.append(
                        self.ahead.exchange(self.executor.runtime, estimate, admit)
                    )
                stopped = self.drift_end is not None and self._engines_stopped(estimate)
                if not stopped:
                    with self.executor.stages.during("PLANNING"):
                        changes.append(
                            self.outage(
                                self.executor.runtime,
                                estimate,
                                certificate_sink=self.certificate_sink,
                                last=ahead,
                            )
                        )
                self.recorder.install_records.extend(
                    change for change in changes if change is not None
                )
                if stopped:
                    messages.append(
                        "ENGINES_STOPPED: " + self.failure_events[-1]["reason"]
                    )
                    self._finish_attempt_timing("ENGINES_STOPPED")
                    break
            try:
                reused = False
                if self.executor.runtime is not None:
                    try:
                        retained = self.safety.retain_runtime(
                            self.executor.runtime,
                            estimate,
                            width=exact(self.config.anom_step),
                            flow_provider=self.executor.flow_provider,
                            certificate_sink=self.certificate_sink,
                        )
                        self.recorder.install_records.append(retained)
                        reused = True
                    except (ValueError, ArithmeticError) as error:
                        self.recorder.install_records.append(
                            {
                                "exact_start": str(estimate.exact_event_q),
                                "status": "REUSE_REFUSED",
                                "reason": str(error),
                            }
                        )
                if not reused:
                    if self.ahead is None or self.executor.runtime is None:
                        self.executor.stages.enter("PLANNING")
                    remaining = (
                        None
                        if self.executor.runtime is None
                        else self.executor.runtime.remaining_fuel
                    )
                    runtime, installed = self.safety.prepare(
                        estimate,
                        flow_provider=self.executor.flow_provider,
                        remaining_fuel=remaining,
                        certificate_sink=self.certificate_sink,
                    )
                    self.executor.install_runtime(runtime)
                    self.recorder.install_records.append(installed)
            except (ValueError, ArithmeticError) as error:
                if self.executor.runtime is None:
                    messages.append(
                        self._record_failure("INITIAL_REFUGE_REFUSED", error)
                    )
                    valid = False
                    break
                refusal = {
                    "exact_start": str(estimate.exact_event_q),
                    "status": "REPLACEMENT_REFUSED",
                    "reason": str(error),
                }
                if getattr(error, "event", None) is not None:
                    from orbexa.control.fallback.refuge import exact_record

                    refusal["proof_refusal_event"] = exact_record(error.event)
                self.recorder.install_records.append(refusal)
            if self.ahead is None:
                self.executor.stages.enter("PLANNING")
                planning, failed = self._plan(update, estimate, phase, previous)
            else:
                planning, failed = self._plan_ahead(update, estimate, phase)
            planned = time.perf_counter()
            self._attempt_timing["planned"] = planned
            try:
                outcome = self.executor.advance(
                    self.state,
                    planning,
                    planner=self.planner,
                    failed_attempt=failed,
                )
            except Exception as error:  # noqa: BLE001 - the mission stops and records the failure
                messages.append(self._record_failure("EXECUTION_REFUSED", error))
                valid = False
                break
            if not outcome.committed:
                self._finish_attempt_timing(
                    "EXECUTION_UNCOMMITTED", outcome.used_fallback
                )
                valid = False
                messages.extend(outcome.messages)
                break
            if self.executor.blackout_holds:
                # Terminal admission needs navigation at the tube's own event.
                try:
                    self.executor.recover_navigation()
                except Exception as error:  # noqa: BLE001 - the mission stops and records the failure
                    messages.append(
                        self._record_failure("NAVIGATION_RECOVERY_REFUSED", error)
                    )
                    valid = False
                    break
            self.outage.flown(outcome)
            self.executor.stages.enter("CONTROLLER_STATE_UPDATE")
            self._restart_tubes()
            self.executor.stages.enter("RECORDING")
            self.recorder.record_execution(
                self.state,
                outcome,
                planning,
                phase,
                truth_relatives=outcome.actual_truth_relative,
                hold_records=outcome.journal,
            )
            self.executor.stages.enter("MEMBERSHIP")
            accepted = self.navigation.estimate()
            self.adaptation.consume_delivered(
                outcome.delivered_packets,
                accepted_packet_ids=accepted.packet_ids,
                sensor_fingerprints=accepted.sensor_fingerprints,
            )
            self.adaptation.retain_transitions(
                tuple(item for _, item in outcome.membership_transitions)
            )
            if update > 0 and update % 20 == 0:
                # All agents contribute; no failed NLP is a negative truth label.
                self.executor.stages.enter("IDENTIFICATION")
                consistent = self.adaptation.contract(update=update)
                if not consistent:
                    failure = {
                        "stage": "MODEL_MEMBERSHIP_REFUTED",
                        "actual_exact_q": str(self.truth_target.current_q),
                        "reason": "The observations exclude every declared physical model, so no hold certificate applies",
                    }
                    self.failure_events.append(failure)
                    self.recorder.all_certified = False
                    messages.append(failure["stage"] + ": " + failure["reason"])
                    valid = False
            self.executor.stages.enter("TERMINAL_CHECK")
            if self.ahead is not None:
                self.ahead.charge(self.executor.stages.wall_s.get("IDENTIFICATION", 0))
            self.recorder.arrays.record_belief(self.adaptation.belief)
            estimate = self.navigation.estimate()
            self._record_navigation(estimate)
            self.preview.update_observation(estimate)
            completed = self._terminal(estimate, phase)
            valid &= outcome.success
            if self.arrival.failed:
                failure = {
                    "stage": "ARRIVAL_DEADLINE_MISSED",
                    "actual_exact_q": str(estimate.exact_event_q),
                    "exact_deadline": str(self.arrival.deadline),
                    "reason": "Whole-set terminal entry or continuous endpoint dwell missed the fixed arrival requirement",
                }
                self.failure_events.append(failure)
                messages.append(failure["stage"] + ": " + failure["reason"])
                valid = False
            period = self.options.blind_rehearsal_updates
            if period and valid and not completed and update % period == 0:
                self.executor.stages.enter("BLIND_REHEARSAL")
                self._rehearse_blind(update)
            # A shifted trajectory is only a fresh NLP initial guess. A
            # fallback does not authorize replay of an old command, but need
            # not discard useful optimizer initialization.
            previous = planning.plans if planning.success else {}
            self.executor.stages.enter("CHECKPOINT")
            if collections is not None:
                collections.end_update()
            self.recorder.emit_progress("committed")
            if self.checkpoint_sink is not None:
                self.checkpoint_sink(update, self, outcome)
            self._finish_attempt_timing("COMMITTED", outcome.used_fallback)
            self.loop = UpdateLoopState(
                phase,
                previous,
                messages,
                completed,
                valid,
                update + 1,
                time.perf_counter() - wall_start,
            )
            if self.snapshot_sink is not None:
                self.snapshot_sink(self)
        if collections is not None:
            collections.close()
        if not completed:
            messages.append(
                "nonlinear_approach_not_complete_within_declared_update_budget"
            )
        result = self.recorder.result(
            valid=valid,
            completed=completed,
            messages=messages,
            adaptation=self.adaptation,
        )
        result.metadata.update(
            adaptation_mode=self.adaptation_mode,
            bandwidth_mode=self.bandwidth_mode,
            execution_wall_s=time.perf_counter() - wall_start,
            update_wall_timing=self.update_wall_timing,
            observed_deadline_misses=sum(
                v["deadline_miss_full_update"] for v in self.update_wall_timing
            ),
            observed_deadline_unknown_updates=sum(
                v["full_update_deadline_status"] == "UNKNOWN"
                for v in self.update_wall_timing
            ),
            planner_ready_deadline_misses=sum(
                v["ready_within_physical_outer_period"] is False
                for v in self.update_wall_timing
            ),
            attempted_updates=len(self.update_wall_timing),
            thrust_pointing=(
                None
                if self.options.thrust_pointing is None
                else self.options.thrust_pointing.as_dict()
                | {
                    "allowance_rad": float(self.pointing_allowance_rad),
                    "flight": self.bus_flight.as_dict(),
                }
            ),
            sensor_visibility=(
                None
                if self.options.sensor_visibility is None
                else {
                    "options": self.options.sensor_visibility.as_dict(),
                    "outages": self.executor.sensors.outages.as_dict(),
                }
            ),
            blind_rehearsals=self.blind_rehearsals,
            drift_trials=None if self.drift_end is None else self.drift_end.trials,
            planning_schedule={
                "method": (
                    "Jacobi-prior-fleet-preview-with-joint-admission"
                    if self.planner.planning_workers > 1
                    else "serial-Gauss-Seidel-with-joint-admission"
                ),
                "native_gekko_workers": self.planner.planning_workers,
                "planning_period_updates": self.options.planning_period_updates,
                "planning_ahead_updates": self.options.planning_ahead_updates,
                "ahead_jobs": [] if self.ahead is None else self.ahead.records,
            },
            timing_scope="Offline sequential qualification through execution proofs and durable checkpoint, including refused attempts; no flight deadline claim",
            arrival_state=self.arrival.as_dict()
            | {
                "terminal_dwell_updates": self.config.mpc.terminal_dwell_updates,
                "final_dwell": self.recorder.dwell,
            },
            failure_events=self.failure_events,
            actual_physical_end_exact_q=str(self.truth_target.current_q),
        )
        self.recorder.emit_progress("complete", result)
        self.result = result
        return result
