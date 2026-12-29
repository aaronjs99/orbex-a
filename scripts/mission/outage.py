"""outage.py: Change to a stored plan that lasts when measurements are missing.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import time

from orbexa.mission.safety.endpoint import FleetInitialSet
from orbexa.models.dynamics.reference_frame import exact


class OutageRetreat:
    """Keep the fleet on a stored plan that lasts while measurements are missing.

    A plan that was accepted with measurements may end early without them. When a chaser
    has had no measured position for one update, the active plan is rehearsed. If it is
    not proved to its end, or has less than two updates left, the fleet changes to a
    retreat that starts now and is proved for longer. The errors are still small then, so
    one that is proved to its end usually exists. The check is repeated after every
    update in which the optimizer flew. Without a longer proof the fleet keeps its plan,
    and the next update tries again.
    """

    def __init__(self, safety, rehearsal, update):
        """Store the NonlinearSafetyPlanner, the OutageRehearsal and one update (rad)."""
        self.safety, self.rehearsal, self.update = safety, rehearsal, exact(update)

    def flown(self, outcome):
        """Drop the rehearsals if an update did not fly as they predict.

        Inputs: ``outcome`` is the NonlinearExecutionStep of the update. The rehearsals
        do not predict the commands of the optimizer. If the proof for the commanded input
        fails in a hold, the navigation uses that for all admitted inputs, or none. Its
        boxes are then wider than the rehearsed ones.
        """
        if "PERFORMANCE" in outcome.control_sources or any(
            hold["navigation_flow_ids"] == hold["flow_ids"] for hold in outcome.journal
        ):
            self.rehearsal.forget()

    def __call__(self, runtime, estimate, *, certificate_sink=None, last=False):
        """Check the active plan of a runtime and exchange it if necessary.

        Inputs: ``estimate`` is the navigation estimate at the runtime clock.
        ``certificate_sink`` receives the witness of a new plan. With ``last`` the plan
        is exchanged only if its proof ends within one update. That is the last resort
        when the plans are made ahead of the motion and none was in time. The fleet needs
        the new plan at once, so the time of this search counts as feedback.
        Outputs: the record of the change or of its refusal, or None when the fleet is
        measured or the active plan lasts long enough.
        """
        q = exact(estimate.exact_event_q)
        silent = self.rehearsal.silent(q)
        if not silent:
            return None
        plan, boxes = runtime.active_fallback, estimate.relative_state_box_by_agent
        if last:
            needed, flight = q + self.update, self.rehearsal.known(plan, silent)
        else:
            needed, flight = max(plan.certificate.end, q + 2 * self.update), None
        if flight is None:
            flight = self.rehearsal.flight(plan, q, boxes, silent)
        end = flight.end
        if end >= needed:
            return None
        record = {
            "kind": "outage_retreat",
            "exact_start": str(q),
            "unmeasured": silent,
            "previous_plan_id": plan.fingerprint,
            "previous_plan_proved_until_q": str(end),
        }
        started, stages = time.perf_counter(), self.rehearsal.executor.stages
        try:
            with stages.during("UPDATE_START" if last else stages.stage):
                retreat, preparation = self.safety.prepare_ahead(
                    runtime,
                    FleetInitialSet.observed(estimate),
                    estimate,
                    certificate_sink=certificate_sink,
                    accept=self.rehearsal.condition(q, boxes, silent),
                    beyond=end + self.update,
                )
                runtime.exchange(retreat, self.safety.setting.observations(estimate))
        except (ValueError, ArithmeticError) as error:
            return dict(
                record,
                status="RETREAT_REFUSED",
                reason=str(error),
                wall_s=time.perf_counter() - started,
            )
        return dict(
            record,
            status="RETREAT_INSTALLED",
            plan_id=retreat.fingerprint,
            exact_end=str(retreat.certificate.end),
            proved_until_q=str(self.rehearsal.known(retreat, silent).end),
            preparation=preparation,
            wall_s=time.perf_counter() - started,
        )
