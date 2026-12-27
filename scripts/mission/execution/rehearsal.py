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
    rehearsal covers the chasers of the given observations, reads the plan and changes
    nothing.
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
        start, end = next(iter(observations.values())).q, self.plan.segments[-1].end
        observations, holds, reason = self.fly(observations, end)
        return {
            "exact_start": str(start),
            "exact_end": str(next(iter(observations.values())).q),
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

    def fly(self, observations, end):
        """Fly the plan to the anomaly end, or as far as it is proved.

        Outputs: the observations there, the number of holds and the reason for an
        earlier stop, which is None at the end.
        """
        q, holds = next(iter(observations.values())).q, 0
        while q < end:
            try:
                observations = self._hold(observations, q)
            except (ValueError, ArithmeticError, _ProofUnresolved) as error:
                return observations, holds, str(error)
            q, holds = next(iter(observations.values())).q, holds + 1
        return observations, holds, None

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
        flown = [item for item in segment.controllers if item[0] in observations]
        applied, swept = {}, {}
        for key, controller in flown:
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
        for key, controller in flown:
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


class OutageRehearsal:
    """Accept a new stored plan only if chasers without measurements can fly it.

    A new plan starts with narrow tubes that allow for errors just above the present
    ones. With measurements that is enough. Without them the errors grow, and the plan
    in use may be proved for much longer than a new one. A new plan must therefore pass a
    rehearsal to its end for every chaser whose position was not measured during a whole
    update. A refused plan leaves the fleet on the plan in use.
    """

    def __init__(self, executor):
        """Store the executor, which knows the navigation and the thruster errors."""
        self.executor = executor

    def silent(self, q):
        """Return the chasers without a measured position in the update before q (rad)."""
        update = exact(self.executor.config.anom_step)
        return self.executor.navigation.unmeasured_since(q - update)

    def forecast(self, plan, q, chasers):
        """Return the boxes of some chasers at q if they fly the plan unmeasured.

        The flight starts from the present observations. Raises ValueError when the plan
        is not proved until q.
        """
        present = self.executor.observations()
        observations, _, reason = self._flight(plan).fly(
            {key: present[key] for key in chasers}, q
        )
        if reason is not None:
            raise ValueError("The stored plan ends without measurements: " + reason)
        return {key: value.state_enclosure for key, value in observations.items()}

    def require(self, plan, q, boxes, chasers, *, reserve=0):
        """Raise ValueError unless some chasers can fly the plan to its end unmeasured.

        The rehearsal starts at anomaly q from their boxes, widened by the fraction
        ``reserve``.
        """
        observations = {}
        for key, controller in plan.segment_at(q).controllers:
            if key not in chasers:
                continue
            lower, upper = boxes[key].lower, boxes[key].upper
            margin = [reserve * (b - a) / 2 for a, b in zip(lower, upper)]
            observations[key] = _observed(
                controller.certificate.spec.context,
                q,
                IntervalBox(
                    tuple(a - m for a, m in zip(lower, margin)),
                    tuple(b + m for b, m in zip(upper, margin)),
                ),
            )
        reason = self._flight(plan)(observations)["reason"]
        if reason is not None:
            raise ValueError(
                "The new plan is not proved to its end without measurements: " + reason
            )

    def _flight(self, plan):
        """Return the rehearsal of a plan with the thruster errors of the executor."""
        return BlindRehearsal(plan, self.executor.actuation_prior)


class RehearsedSuccessors:
    """Prepare the stored plans that follow a hold, and rehearse them if necessary.

    The rehearsal starts from boxes that are wider by the fraction ``reserve``. The
    optimizer may fly several updates before the plan is needed, and the thruster errors
    of its commands are not those of the rehearsal.
    """

    reserve = Fraction(1, 20)

    def __init__(self, prepare, rehearsal):
        """Store the preparation of a plan and the OutageRehearsal that checks it."""
        self.prepare, self.rehearsal = prepare, rehearsal

    def __call__(self, projection, **request):
        """Return the plan and the record of ``prepare`` for the same request.

        Raises ValueError when a chaser was not measured during the last update and
        cannot fly the plan to its end without a measurement.
        """
        plan, record = self.prepare(projection, **request)
        silent = self.rehearsal.silent(projection.start_q)
        if silent:
            self.rehearsal.require(
                plan,
                projection.end_q,
                projection.endpoint_boxes,
                silent,
                reserve=self.reserve,
            )
        return plan, record
