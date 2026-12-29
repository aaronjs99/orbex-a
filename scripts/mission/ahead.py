"""ahead.py: Planning ahead of the motion while the fleet flies its stored plan.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time
from contextlib import suppress
from dataclasses import dataclass, field
from fractions import Fraction

import numpy as np
from orbexa.control.fallback.plan import FleetFallbackPlan
from orbexa.mission.approach.planning import PlanningStep
from orbexa.mission.approach.state import CoupledMissionState
from orbexa.mission.safety.endpoint import FleetInitialSet
from orbexa.mission.safety.path import PlannedFleetPath
from orbexa.models.dynamics.reference_frame import exact


@dataclass(frozen=True)
class AheadJob:
    """One plan that was computed while the fleet flew its stored plan.

    ``state`` is the forecast fleet state at ``start_q`` (rad), where the plan begins.
    ``plan`` is None when the optimizer or the proof refused, and ``record`` then holds
    the reason. The job occupies the computer until ``end_q``: the start of the plan, or
    the update after an earlier refusal. ``planning`` and ``context`` are the optimizer's
    outcome and the record of its forecasts.
    """

    start_q: Fraction
    end_q: Fraction
    state: CoupledMissionState
    plan: FleetFallbackPlan | None
    record: dict
    planning: PlanningStep
    context: dict = field(default_factory=dict)


class AheadPlanner:
    """Give each plan the flight time of several updates to be computed.

    A job uses the observations of one update. It plans and proves a route that begins
    ``updates`` updates later at the state to which the stored plan leads. The fleet
    flies the stored plan meanwhile. At that time it changes to the new plan if the job
    took no longer than the flight to that point and the observations lie in the entry
    region. Otherwise it stays on the stored plan. A retreat may leave the new path only
    after the next plan can take over. When the optimized route is refused and the stored
    plan is too short for another job, the job proves a retreat that starts at once, so
    that the stored plan does not run out. One job runs at a time.

    ``records`` holds the time and the outcome of every job, so a mission in this mode
    depends on the speed of the computer. Every chaser rehearses its own part of a plan,
    so the ``wall_s`` of a job counts only the longest part of each rehearsal. Its
    ``saved_wall_s`` is the measured time of the other parts of the rehearsals in the job.
    The stored plan is rehearsed before the job, and only the wait for its longest part
    counts, as a part of ``charged_wall_s``.

    For a chaser that gets no measurements a job starts from the box to which the stored
    plan leads without them, and the new plan must last without them. The fleet does not
    change to a plan that was made before that chaser lost its measurements.

    A job leaves out the optimizer and only proves a retreat when a new plan is urgent:
    if the stored plan would not last without measurements, or ends too soon for a usual
    job, or for two of them and a retreat without measurements. A retreat gets the time
    of a usual job, or a quarter more than the last one took if that is longer, but it
    starts before that end. After a late job with the optimizer, the planner waits until
    a retreat is urgent if a chaser gets no measurements.

    Every job whose start the stored plan reaches proves the rotation of the target until
    after the next job. The navigation needs this proof in every hold, also when a job
    never gets to the optimizer.
    """

    def __init__(self, scenario, safety, planner, navigation, rehearsal, *, updates):
        """Store the services and the number of updates that one job may last.

        Inputs: ``safety`` is the NonlinearSafetyPlanner and ``planner`` the
        NonlinearMissionPlanner of the ``scenario``; ``navigation`` is the filter, whose
        reference clock gives the time of a job, and ``rehearsal`` the OutageRehearsal of
        the mission.
        """
        self.scenario, self.safety, self.planner = scenario, safety, planner
        self.navigation, self.rehearsal, self.updates = navigation, rehearsal, updates
        self.job, self.records, self._charged_s = None, [], 0.0
        # The anomaly (rad) of the last start, which has charged every older rehearsal.
        self._started_q = -math.inf
        self._slow, self._retreat_updates = False, updates

    def charge(self, wall_s):
        """Add the time of a computation whose result only the next job uses (s)."""
        self._charged_s += wall_s

    def exchange(self, runtime, estimate, admit=None):
        """Offer a finished plan to the runtime when its start is reached.

        Inputs: ``admit(runtime, estimate)`` may refuse it with a ValueError.
        Outputs: the record of the exchange, or None when no plan starts now. A late or
        refused plan is dropped and leaves the runtime unchanged. A job is dropped at
        once when a chaser loses its measurements that had them when the job began.
        """
        job, q = self.job, exact(estimate.exact_event_q)
        silent = set(self.rehearsal.silent(q))
        lost = job is not None and not silent <= set(job.record["rehearsed"])
        if job is None or (q < job.end_q and not lost):
            return None
        self.job = None
        if job.plan is None:
            return None
        started, reason = time.perf_counter(), None
        try:
            if lost:
                raise ValueError("A chaser lost its measurements after the job began")
            if not job.record["in_time"]:
                raise ValueError("The plan was ready only after its start")
            if admit is not None:
                admit(runtime, estimate)
            runtime.exchange(job.plan, self.safety.setting.observations(estimate))
        except ValueError as error:
            reason = str(error)
        job.record.update(
            entered=reason is None, exchange_wall_s=time.perf_counter() - started
        )
        return {
            "exact_start": str(job.start_q),
            "status": "EXCHANGED" if reason is None else "EXCHANGE_REFUSED",
            "reason": reason,
            "plan_id": job.plan.fingerprint,
        }

    def start(
        self,
        update,
        runtime,
        estimate,
        phase,
        *,
        state,
        belief,
        chasers,
        context_for,
        certificate_sink=None,
    ):
        """Compute the next job from the observations of this update.

        Inputs: ``runtime`` holds the stored plan and ``state`` the current
        CoupledMissionState. ``context_for(estimate, phase, initial)`` returns the
        planning context and its record. ``certificate_sink`` receives the witnesses.
        Outputs: the AheadJob, which is also kept until its plan starts. Its time
        includes the charged time. A job that only waits lasts one update, is not
        recorded, and its unused time pays for the charged time.
        """
        q, step = exact(estimate.exact_event_q), exact(self.scenario.config.anom_step)
        active, silent = runtime.active_fallback, self.rehearsal.silent(q)
        boxes, end = estimate.relative_state_box_by_agent, active.certificate.end
        proved = end
        if silent:
            flight = self.rehearsal.flight(active, q, boxes, silent)
            proved = flight.end
            if flight.start > self._started_q:
                self._charged_s += self.rehearsal.wait_s(flight, q)
        self._started_q = q
        started, saved_s = time.perf_counter(), self.rehearsal.saved_s
        reference = self.scenario.reference
        count = reference.horizon_steps_for_phase(phase)
        left, updates, urgent = (proved - q) // step, self.updates, None
        retreat = self._retreat_updates
        if proved < end:
            urgent = "The stored plan does not last without measurements"
            updates = max(1, min(retreat, left))
        elif left < (2 * updates + retreat if silent else updates):
            urgent = "The stored plan ends too soon for a usual job"
            updates = max(1, min(retreat, left - 1))
        planning, context_record = PlanningStep(None, {}, success=False), {}
        if silent and self._slow and urgent is None:
            with suppress(ValueError, ArithmeticError):
                self._prove_rotation(estimate, (1 + self.updates) * step)
            self._charged_s += time.perf_counter() - started - self._flight_s(q, step)
            self._charged_s = max(0.0, self._charged_s)
            waiting = {"rehearsed": silent}
            self.job = AheadJob(q + step, q + step, state, None, waiting, planning)
            return self.job
        start_q = q + updates * step
        record = {
            "update": update,
            "exact_start_q": str(start_q),
            "available_s": self._flight_s(q, start_q - q),
            "charged_wall_s": self._charged_s,
            "rehearsed": silent,
            "entered": False,
        }
        plan = initial = expected = None
        try:
            initial = FleetInitialSet.ahead(
                active,
                estimate,
                self.safety.forecaster.target(estimate, start_q - q),
                runtime.acceleration_disturbance,
                self.rehearsal.forecast(active, start_q, silent) if silent else {},
            )
            self._prove_rotation(estimate, start_q - q + self.updates * step)
            if urgent is not None:
                raise ValueError(urgent)
            centers = {key: np.array(value) for key, value in initial.centers.items()}
            expected = CoupledMissionState(
                float(start_q),
                centers,
                centers,
                state.phi,
                state.omega,
                state.bandwidth,
            )
            reference.rejoin(phase, expected, chasers)
            context, context_record = context_for(estimate, phase, initial)
            self.planner.install_context(context)
            planning = self.planner.plan(expected, belief, phase, chasers, {})
            record["planning_wall_s"] = time.perf_counter() - started
            if not planning.success:
                raise ValueError("; ".join(planning.messages))
            plan = self._prove(
                record,
                runtime,
                initial,
                estimate,
                PlannedFleetPath.from_plans(
                    start_q,
                    step,
                    planning.plans,
                    range(count - 1, self.updates - 1, -1),
                ),
                certificate_sink,
            )
        except (ValueError, ArithmeticError) as error:
            record["reason"] = str(error)
        short = urgent is not None or end < start_q + self.updates * step
        if plan is None and initial is not None and short:
            try:
                plan = self._prove(
                    record,
                    runtime,
                    initial,
                    estimate,
                    None,
                    certificate_sink,
                    enough=start_q + (self.updates + retreat) * step,
                    beyond=proved + step,
                )
            except (ValueError, ArithmeticError) as error:
                record["renewal_reason"] = str(error)
        record["saved_wall_s"] = self.rehearsal.saved_s - saved_s
        record["wall_s"] = self._charged_s + time.perf_counter() - started
        record["wall_s"] -= record["saved_wall_s"]
        self._charged_s = 0.0
        used = record["wall_s"] / record["available_s"]
        record["in_time"] = used <= 1
        self._slow = used > 1 and urgent is None
        if urgent is not None:
            needed = math.ceil(1.25 * used * updates)
            self._retreat_updates = max(self.updates, needed)
        self.records.append(record)
        free = plan is None and used < 1
        busy = math.ceil(used * updates) if free else updates
        self.job = AheadJob(
            start_q,
            q + busy * step,
            state if expected is None else expected,
            plan,
            record,
            planning,
            context_record,
        )
        return self.job

    def _flight_s(self, q, width):
        """Return the proved lower bound (s) of the time from q to ``width`` (rad) later."""
        return float(self.navigation.clock.elapsed_bounds(q, q + width).lower[0])

    def _prove_rotation(self, estimate, width):
        """Prove the rotation of the target over ``width`` (rad) for the navigation.

        Raises ValueError when the enclosure stays unresolved or needs a larger angular
        acceleration than the navigation assumes.
        """
        forecaster = self.safety.forecaster
        self.navigation.verify_angular_acceleration_bound(
            forecaster.attitude(estimate, forecaster.target(estimate, width))
        )

    def _prove(
        self,
        record,
        runtime,
        initial,
        estimate,
        path,
        certificate_sink,
        enough=None,
        beyond=None,
    ):
        """Return a proved plan from the initial set and add its preparation to a record.

        ``path`` is the PlannedFleetPath to follow first, or None for a retreat at once.
        The search stops at a plan that every chaser without measurements can fly to its
        end or to the anomaly ``enough`` (rad). Otherwise it returns the plan that they
        can fly longest, if that is beyond the anomaly ``beyond``. Raises ValueError
        when no such plan is proved.
        """
        plan, preparation = self.safety.prepare_ahead(
            runtime,
            initial,
            estimate,
            planned_path=path,
            certificate_sink=certificate_sink,
            accept=self.rehearsal.condition(
                initial.exact_event_q,
                initial.relative_state_box_by_agent,
                record["rehearsed"],
                enough=enough,
            ),
            beyond=beyond,
        )
        record["preparation"] = preparation
        if record["rehearsed"]:
            flight = self.rehearsal.known(plan, record["rehearsed"])
            record["proved_until_q"] = str(flight.end)
        return plan
