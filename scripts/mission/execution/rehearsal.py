"""rehearsal.py: Proved flight of the stored plan after a loss of all sensors.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from contextlib import contextmanager, suppress
from fractions import Fraction
from functools import partial

from orbexa.common.intervals import IntervalBox, _ProofUnresolved
from orbexa.control.fallback.refuge import RefugeObservation
from orbexa.mission.execution.blackout import held_box
from orbexa.mission.safety.search import PlanRefusal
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


class RehearsalStop(ValueError):
    """The hold of a plan that a chaser cannot be proved to fly.

    ``chaser`` is None if the reason concerns the whole fleet.
    """

    def __init__(self, reason, chaser=None):
        """Store the reason as the message, and the chaser."""
        super().__init__(reason)
        self.chaser = chaser

    @classmethod
    @contextmanager
    def naming(cls, chaser):
        """Turn the errors in one chaser's part of a hold into stops of that chaser."""
        try:
            yield
        except (ValueError, ArithmeticError) as error:
            raise cls(str(error), chaser) from error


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
        each chaser at that end, and the reason and the chaser of the RehearsalStop.
        Both are None when the whole plan is proved.
        """
        start, end = next(iter(observations.values())).q, self.plan.segments[-1].end
        observations, holds, stop = self.fly(observations, end)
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
            "reason": None if stop is None else str(stop),
            "chaser": None if stop is None else stop.chaser,
        }

    def fly(self, observations, end):
        """Fly the plan to the anomaly end, or as far as it is proved.

        Outputs: the observations there, the number of holds and the RehearsalStop,
        which is None at the end.
        """
        q, holds = next(iter(observations.values())).q, 0
        while q < end:
            try:
                observations = self._hold(observations, q)
            except RehearsalStop as stop:
                return observations, holds, stop
            except (ValueError, ArithmeticError, _ProofUnresolved) as error:
                return observations, holds, RehearsalStop(str(error))
            q, holds = next(iter(observations.values())).q, holds + 1
        return observations, holds, None

    def _hold(self, observations, q):
        """Return the observations after one hold of the plan from q.

        Raises RehearsalStop when a box exceeds the sensing budget of the law at the end
        of the hold, or when a command exceeds the input limits.
        """
        segment = self.plan.segment_at(q)
        h = min(
            segment.end - q,
            *(c.certificate.spec.maximum_hold for _, c in segment.controllers),
        )
        flown = [item for item in segment.controllers if item[0] in observations]
        applied, swept = {}, {}
        for key, controller in flown:
            with RehearsalStop.naming(key):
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
            with RehearsalStop.naming(key):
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
    """Check how long chasers without measurements can fly a stored plan.

    A plan starts with narrow tubes that allow for errors just above the present ones.
    With measurements that is enough. Without them the errors grow, and a plan may end
    long before its last hold. A plan must therefore pass a rehearsal for every chaser
    whose position was not measured during a whole update. It covers the whole plan, or
    the part that the caller needs.

    The plan that the fleet flies and the plans rehearsed after it are remembered with
    their chasers and the end of the proof. The proof of a plan stays valid while the
    fleet flies the feedback of that plan, those chasers get no measurement and every
    hold is proved. ``epoch`` counts how often these proofs were dropped.
    """

    def __init__(self, executor):
        """Store the executor, which knows the navigation and the thruster errors."""
        self.executor, self._proved, self.epoch = executor, [], 0

    def silent(self, q):
        """Return the chasers without a measured position in the update before q (rad).

        The proofs of the remembered plans end for every other chaser.
        """
        update = exact(self.executor.config.anom_step)
        chasers = self.executor.navigation.unmeasured_since(q - update)
        self._proved = [
            (segment, known.intersection(chasers), end)
            for segment, known, end in self._proved
        ]
        return chasers

    def forget(self):
        """Drop the remembered plans, because their proofs do not hold any more."""
        self._proved = []
        self.epoch += 1

    def proved_end(self, plan, q, boxes, chasers):
        """Return the anomaly (rad) until which the fleet's plan is proved unmeasured.

        Inputs: ``boxes`` are the present state boxes at anomaly q and ``chasers`` the
        ones without measurements. The end is that of the plan if it lasts. A
        remembered plan is not rehearsed again, and every other one is forgotten.
        """
        end = self.known_end(plan, chasers)
        if end is None or end <= q:
            with suppress(PlanRefusal):
                self.require(plan, q, boxes, chasers)
            end = self._proved[-1][2]
        self._proved = [(plan.segments[-1], set(chasers), end)]
        return end

    def known_end(self, plan, chasers):
        """Return the remembered end (rad) of a plan's proof for some chasers, or None."""
        for segment, known, end in self._proved:
            if segment is plan.segments[-1] and known.issuperset(chasers):
                return end
        return None

    def forecast(self, flights, chasers):
        """Return the boxes of some chasers after they flew stored plans unmeasured.

        Inputs: ``flights`` lists the plans in the order of the flight, each with the
        anomaly (rad) at which it ends. The first one starts from the present
        observations. Raises ValueError when a plan is not proved that long.
        """
        present, start = self.executor.observations(), None
        observations = {key: present[key] for key in chasers}
        for plan, end in flights:
            if start is not None:
                boxes = {key: x.state_enclosure for key, x in observations.items()}
                observations = self._observations(plan, start, boxes)
            observations, _, stop = self._flight(plan).fly(observations, end)
            if stop is not None:
                raise ValueError(f"The stored plan ends without measurements: {stop}")
            start = end
        return {key: value.state_enclosure for key, value in observations.items()}

    @staticmethod
    def _observations(plan, q, boxes):
        """Return the observations of state boxes for the feedback of a plan at q (rad)."""
        return {
            key: _observed(controller.certificate.spec.context, q, boxes[key])
            for key, controller in plan.segment_at(q).controllers
            if key in boxes
        }

    def require(self, plan, q, boxes, chasers, *, reserve=0, enough=None):
        """Raise PlanRefusal unless some chasers can fly the plan long enough unmeasured.

        The rehearsal starts at anomaly q from their boxes, widened by the fraction
        ``reserve``. It must reach the end of the plan, or the anomaly ``enough`` (rad)
        if that is given. The refusal names the end of the last proved hold and the
        chaser that stopped there. The plan is remembered in both cases.
        """
        boxes = {key: boxes[key].widened(reserve) for key in chasers}
        flight = self._flight(plan)(self._observations(plan, q, boxes))
        end = Fraction(flight["exact_end"])
        self._proved.append((plan.segments[-1], set(chasers), end))
        if flight["reason"] is not None and (enough is None or end < enough):
            raise PlanRefusal(
                "The plan is not proved long enough without measurements: "
                + flight["reason"],
                end,
                flight["chaser"],
            )

    def condition(self, q, boxes, chasers, **limits):
        """Return ``require`` as the condition of a search for plans from q, or None.

        ``limits`` are the ``reserve`` and ``enough`` of ``require``. None means that
        every chaser is measured.
        """
        if not chasers:
            return None
        return partial(self.require, q=q, boxes=boxes, chasers=chasers, **limits)

    def _flight(self, plan):
        """Return the rehearsal of a plan with the thruster errors of the executor."""
        return BlindRehearsal(plan, self.executor.actuation_prior)


class RehearsedSuccessors:
    """Prepare the stored plans that follow a hold, and rehearse them if necessary.

    A search for chasers without measurements returns only a plan that they can fly to
    its end. The rehearsal starts from boxes that are wider by the fraction
    ``reserve``. The optimizer may fly several updates before the plan is needed, and the
    thruster errors of its commands are not those of the rehearsal.
    """

    reserve = Fraction(1, 20)

    def __init__(self, prepare, rehearsal):
        """Store the preparation of a plan and the OutageRehearsal that checks it."""
        self.prepare, self.rehearsal = prepare, rehearsal

    def __call__(self, projection, **request):
        """Return the plan and the record of ``prepare`` for the same request.

        Raises ValueError when no plan is proved, or none that every chaser without a
        measurement during the last update can fly to its end.
        """
        return self.prepare(
            projection,
            accept=self.rehearsal.condition(
                projection.end_q,
                projection.endpoint_boxes,
                self.rehearsal.silent(projection.start_q),
                reserve=self.reserve,
            ),
            **request,
        )
