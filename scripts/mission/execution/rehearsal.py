"""rehearsal.py: Proved flight of the stored plan after a loss of all sensors.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import time
from contextlib import contextmanager
from dataclasses import dataclass, replace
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
                observations = self._hold(observations, q, end)
            except RehearsalStop as stop:
                return observations, holds, stop
            except (ValueError, ArithmeticError, _ProofUnresolved) as error:
                return observations, holds, RehearsalStop(str(error))
            q, holds = next(iter(observations.values())).q, holds + 1
        return observations, holds, None

    def _hold(self, observations, q, end):
        """Return the observations after one hold of the plan from q, at most until end.

        Raises RehearsalStop when a box exceeds the sensing budget of the law at the end
        of the hold, or when a command exceeds the input limits.
        """
        segment = self.plan.segment_at(q)
        h = min(
            segment.end - q,
            end - q,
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


@dataclass(frozen=True)
class RehearsedFlight:
    """The flight of some chasers on a stored plan without measurements.

    ``segment`` is the last segment of the plan and stands for it. The flight begins at
    the anomaly ``start`` (rad) and is proved until ``end``, where ``stop`` is the
    RehearsalStop, or None at the end of the plan. ``boxes`` maps every update from the
    start to the end to the state box of each of the ``chasers`` there. ``wall_s`` is the
    computing time (s) for which a use at the start still has to wait.
    """

    segment: object
    chasers: frozenset
    start: Fraction
    end: Fraction
    stop: RehearsalStop | None
    boxes: dict
    wall_s: float


class OutageRehearsal:
    """Check how long chasers without measurements can fly a stored plan.

    A plan starts with narrow tubes that allow for errors just above the present ones.
    With measurements that is enough. Without them the errors grow, and a plan may end
    long before its last hold. A plan must therefore pass a rehearsal for every chaser
    whose position was not measured during a whole update. It covers the whole plan, or
    the part that the caller needs.

    The flight of a chaser does not depend on the others, so each chaser can rehearse its
    own part on its own computer. This class computes the parts one after the other. The
    ``wall_s`` of a flight is the time of its longest part, and ``saved_s`` is the sum of
    the time (s) of all other parts. A caller that measures a whole computation subtracts
    the increase of ``saved_s`` to count the longest parts only.

    The plan that the fleet flies and the plans rehearsed after it are remembered as
    RehearsedFlight. Without measurements the boxes of the navigation follow the same
    steps, so one rehearsal gives them for every later update. The proof of a plan stays
    valid while the fleet flies the feedback of that plan, those chasers get no
    measurement and every hold is proved. ``epoch`` counts how often these proofs were
    dropped.
    """

    def __init__(self, executor):
        """Store the executor, which knows the navigation and the thruster errors."""
        self.executor, self._flights, self.epoch = executor, [], 0
        self.saved_s, self._newest = 0.0, {}

    def silent(self, q):
        """Return the chasers without a measured position in the update before q (rad).

        The proofs of the remembered plans end for every other chaser. A position from
        before that update can arrive late. Its chaser still counts as unmeasured, but its
        box has left the rehearsal, so all remembered plans are dropped.
        """
        update = exact(self.executor.config.anom_step)
        navigation = self.executor.navigation
        chasers = navigation.unmeasured_since(q - update)
        rehearsed = set().union(*(flight.chasers for flight in self._flights))
        newest = {
            key: fixes[-1]
            for key, fixes in navigation.position_observations.items()
            if fixes
        }
        if any(
            newest.get(key) != self._newest.get(key)
            for key in rehearsed.intersection(chasers)
        ):
            self.forget()
        self._newest = newest
        self._flights = [
            replace(flight, chasers=flight.chasers.intersection(chasers))
            for flight in self._flights
        ]
        return chasers

    def forget(self):
        """Drop the remembered plans, because their proofs do not hold any more."""
        self._flights = []
        self.epoch += 1

    def flight(self, plan, q, boxes, chasers):
        """Return the RehearsedFlight of the plan that the fleet flies.

        Inputs: ``boxes`` are the present state boxes at anomaly q (rad) and ``chasers``
        the ones without measurements. A remembered plan is not rehearsed again before
        the end of its proof, and every other one is forgotten.
        """
        flight = self.known(plan, chasers)
        if flight is not None and flight.end <= q:
            self.forget()
            flight = None
        if flight is None:
            flight = self._rehearse(plan, q, boxes, chasers)
        self._flights = [replace(flight, chasers=frozenset(chasers))]
        return flight

    def known(self, plan, chasers):
        """Return the remembered RehearsedFlight of some chasers on a plan, or None."""
        for flight in self._flights:
            if flight.segment is plan.segments[-1] and flight.chasers.issuperset(
                chasers
            ):
                return flight
        return None

    def wait_s(self, flight, q):
        """Return how long (s) a use of a flight at the anomaly q (rad) has to wait.

        The rehearsal began at the start of the flight and goes on while the fleet flies.
        """
        elapsed = self.executor.navigation.clock.elapsed_bounds(flight.start, q)
        return max(0.0, flight.wall_s - float(elapsed.lower[0]))

    def forecast(self, plan, q, chasers):
        """Return the boxes of some chasers at the update q (rad) of a remembered plan.

        Raises ValueError when the plan is not proved until q.
        """
        flight = self.known(plan, chasers)
        if q > flight.end:
            raise ValueError(
                "The stored plan ends before the start of the new one"
                if flight.stop is None
                else f"The stored plan ends without measurements: {flight.stop}"
            )
        return {key: flight.boxes[q][key] for key in chasers}

    def require(self, plan, q, boxes, chasers, *, reserve=0, enough=None):
        """Raise PlanRefusal unless some chasers can fly the plan long enough unmeasured.

        The rehearsal starts at anomaly q from their boxes, widened by the fraction
        ``reserve``. It must reach the end of the plan, or the anomaly ``enough`` (rad)
        if that is given. The refusal names the end of the last proved hold and the
        chaser that stopped there. The plan is remembered in both cases, and its time
        belongs to the search that asked.
        """
        boxes = {key: boxes[key].widened(reserve) for key in chasers}
        flight = self._rehearse(plan, q, boxes, chasers)
        self._flights.append(replace(flight, wall_s=0.0))
        stop, end = flight.stop, flight.end
        if stop is not None and (enough is None or end < enough):
            raise PlanRefusal(
                f"The plan is not proved long enough without measurements: {stop}",
                end,
                stop.chaser,
            )

    def condition(self, q, boxes, chasers, **limits):
        """Return ``require`` as the condition of a search for plans from q, or None.

        ``limits`` are the ``reserve`` and ``enough`` of ``require``. None means that
        every chaser is measured.
        """
        if not chasers:
            return None
        return partial(self.require, q=q, boxes=boxes, chasers=chasers, **limits)

    def _rehearse(self, plan, q, boxes, chasers):
        """Return the RehearsedFlight of some chasers from their boxes at anomaly q (rad).

        A chaser flies no further than the ones before it, because the proof of the fleet
        ends with the first chaser that stops.
        """
        rehearsal = BlindRehearsal(plan, self.executor.actuation_prior)
        update = exact(self.executor.config.anom_step)
        end, stop, flown, parts_s = plan.segments[-1].end, None, {q: {}}, [0.0]
        for key, controller in plan.segment_at(q).controllers:
            if key not in chasers:
                continue
            started, now, refusal = time.perf_counter(), q, None
            context = controller.certificate.spec.context
            present = {key: _observed(context, q, boxes[key])}
            flown[q][key] = boxes[key]
            while now < end and refusal is None:
                later = min(end, now + update)
                present, _, refusal = rehearsal.fly(present, later)
                now = present[key].q
                flown.setdefault(now, {})[key] = present[key].state_enclosure
            if refusal is not None:
                end, stop = now, refusal
            parts_s.append(time.perf_counter() - started)
        self.saved_s += sum(parts_s) - max(parts_s)
        boxes = {at: row for at, row in flown.items() if len(row) == len(chasers)}
        return RehearsedFlight(
            plan.segments[-1], frozenset(chasers), q, end, stop, boxes, max(parts_s)
        )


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
