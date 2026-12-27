"""rehearsal.py: Proved flight of the stored plan after a loss of all sensors.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from fractions import Fraction

from orbexa.common.intervals import IntervalBox, _ProofUnresolved
from orbexa.control.fallback.refuge import RefugeObservation
from orbexa.mission.execution.blackout import held_box
from orbexa.models.dynamics.reference_frame import exact


def _observed(context, q, box):
    """Return the observation of a box alone: its midpoint stands for the state."""
    return RefugeObservation(
        q,
        tuple((low + high) / 2 for low, high in zip(box.lower, box.upper)),
        box,
        context.sensor_id,
        context.frame,
        context.clock_id,
    )


class BlindRehearsal:
    """Fly the stored plan in advance as if no measurement arrived any more.

    Without measurements every command follows from the last navigation boxes, so the
    flight can be computed before it happens. Each hold uses the plan's own feedback at
    the midpoints of the boxes, the declared thruster errors at that command and the
    nonlinear drift on the box of each chaser. While the boxes stay within the sensing
    budget of the plan, its proofs of the tube and of the clearance apply. The
    rehearsal reads the plan and changes nothing.
    """

    def __init__(self, plan, actuation):
        """Store the fallback plan and the actuation prior that bounds each command."""
        self.plan, self.actuation = plan, actuation

    def __call__(self, observations):
        """Return how far the plan is proved from these observations.

        Inputs: observations: agent to RefugeObservation at one shared q.
        Outputs: a dictionary with the exact start, the exact end of the proved flight
        and of the plan, the number of holds, the largest position half-width (m) of
        each chaser at that end, and the reason for the stop. The reason is None when
        the whole plan is proved.
        """
        q = start = next(iter(observations.values())).q
        end, holds, reason = self.plan.segments[-1].end, 0, None
        while q < end:
            try:
                observations = self._hold(observations, q)
            except (ValueError, ArithmeticError, _ProofUnresolved) as error:
                reason = str(error)
                break
            q, holds = next(iter(observations.values())).q, holds + 1
        return {
            "exact_start": str(start),
            "exact_end": str(q),
            "exact_plan_end": str(end),
            "holds": holds,
            "position_error_m": {
                key: max(
                    float(high - low) / 2
                    for low, high in zip(
                        value.state_enclosure.lower[:3], value.state_enclosure.upper[:3]
                    )
                )
                for key, value in observations.items()
            },
            "reason": reason,
        }

    def _hold(self, observations, q):
        """Return the observations after one hold of the plan from q.

        Raises ValueError when a box exceeds the sensing budget of the law at the end of
        the hold, or when a command exceeds the input limits.
        """
        segment = self.plan.segment_at(q)
        h = min(
            segment.end - q,
            *(c.certificate.spec.maximum_hold for _, c in segment.controllers),
        )
        applied, swept = {}, {}
        for key, controller in segment.controllers:
            command = controller.command(
                observations[key], q=q, hold_width=h, admitted_invariant=True
            )
            applied[key] = self.actuation.support(command.float_command()).applied_input
            swept[key] = self._swept(
                observations[key].state_enclosure,
                applied[key],
                controller.certificate.drift_bounds.mismatch_abs,
                h,
            )
        source = segment.controllers[0][1].builder.drift_bounds_provider
        drift = source.on_boxes(swept, (q, q + h))
        following = dict(self.plan.segment_at(q + h).controllers)
        result = {}
        for key, controller in segment.controllers:
            context = controller.certificate.spec.context
            box = held_box(
                observations[key].state_enclosure,
                tuple(a + d for a, d in zip(applied[key].lower, drift[key].lower)),
                tuple(a + d for a, d in zip(applied[key].upper, drift[key].upper)),
                h,
            )
            # Outward rounding keeps the exact numbers short.
            box = IntervalBox(*box.float_bounds())
            result[key] = _observed(context, q + h, box)
            following[key].observation_box(result[key], q + h)
        return result

    @staticmethod
    def _swept(box, applied, mismatch, h):
        """Return a box of all states during a hold, from the drift bound of the tube."""
        least = tuple(min(0, a - m) for a, m in zip(applied.lower, mismatch))
        most = tuple(max(0, a + m) for a, m in zip(applied.upper, mismatch))
        slow = tuple(v + h * a for v, a in zip(box.lower[3:], least))
        fast = tuple(v + h * a for v, a in zip(box.upper[3:], most))
        return IntervalBox(
            tuple(p + min(0, h * v) for p, v in zip(box.lower[:3], slow)) + slow,
            tuple(p + max(0, h * v) for p, v in zip(box.upper[:3], fast)) + fast,
        )


class RehearsedSuccessors:
    """Prepare new stored plans that last without measurements while none arrive.

    A new plan starts with narrow tubes that allow for errors just above the present
    ones. With measurements that is enough. Without them the errors grow, and the plan
    in use may be proved for much longer than a new one. After a whole update without a
    measurement a new plan is therefore accepted only if its rehearsal is proved to the
    end of the plan. A refused plan leaves the fleet on the plan in use.

    The rehearsal starts from boxes that are wider by the fraction ``reserve``. The
    optimizer may fly several updates before the plan is needed, and the thruster errors
    of its commands are not those of the rehearsal.
    """

    reserve = Fraction(1, 20)

    def __init__(self, prepare, executor):
        """Store the preparation of a plan and the executor that knows the sensors."""
        self.prepare, self.executor = prepare, executor

    def __call__(self, projection, **request):
        """Return the plan and the record of ``prepare`` for the same request.

        Raises ValueError when no measurement arrived during the last update and the
        plan is not proved to its end without one.
        """
        plan, record = self.prepare(projection, **request)
        update = exact(self.executor.config.anom_step)
        if not self.executor.measured_since(projection.start_q - update):
            reason = self._rehearse(plan, projection)["reason"]
            if reason is not None:
                raise ValueError(
                    "The new plan is not proved to its end without measurements: "
                    + reason
                )
        return plan, record

    def _rehearse(self, plan, projection):
        """Return the rehearsal of a plan from the widened end of a projected hold."""
        q, boxes = projection.end_q, projection.endpoint_boxes
        observations = {}
        for key, controller in plan.segment_at(q).controllers:
            lower, upper = boxes[key].lower, boxes[key].upper
            margin = [self.reserve * (b - a) / 2 for a, b in zip(lower, upper)]
            observations[key] = _observed(
                controller.certificate.spec.context,
                q,
                IntervalBox(
                    tuple(a - m for a, m in zip(lower, margin)),
                    tuple(b + m for b, m in zip(upper, margin)),
                ),
            )
        return BlindRehearsal(plan, self.executor.actuation_prior)(observations)
