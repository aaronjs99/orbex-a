"""drift_end.py: Stop the engines of a fleet without measurements while its drift is safe.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from fractions import Fraction
from itertools import pairwise

from orbexa.common.intervals import IntervalBox
from orbexa.control.last_burn import LastBurn
from orbexa.models.dynamics.reference_frame import exact
from orbexa.proofs.clearance import FleetClearance, FleetCoastClearance
from orbexa.proofs.turning_body import TurningBody
from orbexa.solvers.linear import solve_linear_program


def fleet_coast_clearance(model, clock, design, *, disturbance_m_s2=1e-8):
    """Return the FleetCoastClearance for the bodies of a spacecraft design.

    Two spacecraft need the sum of the radii of the spheres around them. The sphere of the
    target is centered on its center of mass and contains every vertex of its body.

    Inputs: the ``NonlinearModelBounds``, the ``ReferenceClockFrame``, the
    ``SpacecraftMissionDesign`` and a bound on any acceleration that the plant leaves out.
    """
    chaser = design.chaser.body_radius_m
    parts = [component.vertices_body_m for component in design.geometry.components]
    target = max(math.hypot(*map(float, vertex)) for part in parts for vertex in part)
    return FleetCoastClearance(
        model,
        clock,
        target_distance_m=1.000001 * (target + chaser),
        peer_distance_m=2 * chaser,
        disturbance_m_s2=disturbance_m_s2,
        body=TurningBody(
            parts,
            design.geometry.metadata["mass_properties"]["inertia_kg_m2"],
            model,
            clock,
        ),
    )


@dataclass(frozen=True)
class DriftStop:
    """An update after which a fleet is proved to drift without contact.

    The FleetClearance ``drift`` starts at the anomaly ``q`` (rad) from the relative state
    ``boxes`` of the chasers and the inertial state box ``target``. There every chaser
    makes one of the ``burns`` (m/rad) with the ``acceleration`` (m/rad^2). The proof is
    ready at the update ``ready_q`` (rad), which is not after the stop.
    """

    q: Fraction
    ready_q: Fraction
    boxes: dict
    target: IntervalBox
    burns: dict
    acceleration: float
    drift: FleetClearance

    def covers(self, estimate):
        """Return whether the proof starts from boxes that contain an estimate.

        The rotation of the target needs no check, because no thruster changes it.
        """
        boxes = estimate.relative_state_box_by_agent
        return (
            self.q == estimate.exact_event_q
            and self.target.contains(estimate.target_ephemeris_box)
            and all(self.boxes[key].contains(box) for key, box in boxes.items())
        )


class StopTrials:
    """The updates of one stored plan that were tried as a stop.

    ``segment`` is the last segment of the plan and ``epoch`` the count of the
    OutageRehearsal. Together they name a flight as it was rehearsed. ``stops`` holds the
    DriftStop of every tried anomaly (rad), or None if no drift was proved there in time.
    """

    def __init__(self, plan, epoch):
        """Start without a trial for a plan in an epoch of the rehearsal."""
        self.segment, self.epoch, self.stops = plan.segments[-1], epoch, {}

    def latest(self, q):
        """Return the DriftStop with the latest stop, or None.

        Only the proofs that are ready at the anomaly ``q`` (rad) count.
        """
        found = [
            stop
            for stop in self.stops.values()
            if stop is not None and stop.ready_q <= q
        ]
        return max(found, key=lambda stop: stop.q, default=None)

    def choose(self, q, first, last, update):
        """Return the anomaly (rad) to try next, or None if nothing is left.

        Inputs: the present anomaly, the first and the last one that may be tried, and one
        update (rad). Stops before a proved one are left out. The last update comes first,
        and then the middle of the longest range without a trial.
        """
        proved = self.latest(q)
        if proved is not None:
            first = max(first, proved.q + update)
        if last < first:
            return None
        if last not in self.stops:
            return last
        tried = sorted(q for q in self.stops if first <= q <= last)
        marks = [first - update, *tried]
        gap, low = max(((b - a) // update, a) for a, b in pairwise(marks))
        return low + gap // 2 * update if gap > 1 else None


class DriftEnd:
    """Stop all engines of an unmeasured fleet at an update with a proved drift.

    Every chaser may make one short burn at the stop, if the drift is not clear without.

    A stored plan ends after some minutes, and without measurements the next one may not
    exist. A drift needs no plan. While no chaser has a measured position, this class looks
    on the stored plan for late updates after which a drift is proved to stay clear for
    the declared time. The proof starts from the forecast of the states at that update. The
    fleet flies on until the latest one that is known, because its sensors may return, and
    there the engines stop.

    The search has one process on the computer of every chaser. Each process tries one
    update at a time, while the fleet flies. Before the first trial every chaser rehearses
    its own part of the plan, and all processes wait for the longest part. A trial counts
    only from the update at which its process has finished it, and a new plan ends the
    trials of the last one. The class computes each trial at once and measures its time,
    so a mission with this search depends on the speed of the computer. ``trials`` records
    all of them. One that was ended early, or that takes longer than the rest of the plan,
    has the ``ready_q`` None.

    Once a stop is known, the fleet stays on its plan, and the search goes on for a later
    one. If the measurements never return and the states stay in the forecast, the flight
    ends in a proved drift. If they do not stay there, the search starts again and the fleet
    needs a new plan. A stop therefore leaves ``room`` for the computation of one. A stop
    without this room is used if there is no better one, but it does not refuse a new plan.
    """

    # The forecast boxes get wider by this share, because the thruster errors of the flight
    # are not those of the rehearsal.
    reserve = Fraction(1, 20)

    def __init__(
        self, forecaster, rehearsal, navigation, proof, burn, *, orbits, update, room
    ):
        """Store the parts.

        Inputs: the FallbackForecaster of the target, the OutageRehearsal, the navigation
        filter, the FleetCoastClearance, the ShortBurn of the chasers, the number of orbits
        for which a drift must stay clear, one update (rad), and the number of updates that
        a stop leaves of a plan.
        """
        self.forecaster, self.rehearsal = forecaster, rehearsal
        self.navigation, self.proof, self.burn = navigation, proof, burn
        self.duration_s, self.update = float(orbits * proof.period_s), exact(update)
        self.room = room * self.update
        # The time (s) for which each process is still busy.
        self._busy_s = []
        self.trials, self._known = [], None

    def __call__(self, runtime, estimate):
        """Return the DriftStop if the engines stop now, or None.

        Inputs: the runtime with the stored plan and the navigation estimate at its clock.
        Without a stop the processes then work for the flight time of one update.
        """
        q, plan = exact(estimate.exact_event_q), runtime.active_fallback
        if not self._unmeasured(q, estimate):
            self._end_trials(q)
            return None
        later = self._trials(plan).latest(q)
        stop = None if self._known is None else self._known.stops.get(q)
        if stop is not None and (later is None or later.q == q):
            covered = stop.covers(estimate)
            self._end_trials(q)
            if covered:
                return stop
            self.rehearsal.forget()
        trials = self._trials(plan)
        if trials is not self._known:
            self._end_trials(q)
            self._known = trials
            boxes = estimate.relative_state_box_by_agent
            flight = self.rehearsal.known(plan, boxes)
            if flight is None:
                flight = self.rehearsal.flight(plan, q, boxes, tuple(boxes))
            self._busy_s = [self.rehearsal.wait_s(flight, q)] * len(boxes)
        self._work(plan, estimate, q)
        return None

    def admit(self, runtime, estimate):
        """Raise ValueError if a change of the plan now would give up a proved drift.

        That is a drift that starts later and leaves the room for another plan. Inputs: the
        runtime with the present plan and the navigation estimate.
        """
        q = exact(estimate.exact_event_q)
        if not self._unmeasured(q, estimate):
            return
        plan, boxes = runtime.active_fallback, estimate.relative_state_box_by_agent
        stop = self._trials(plan).latest(q)
        if stop is None or stop.q == q:
            return
        if self.rehearsal.known(plan, boxes).end - stop.q >= self.room:
            raise ValueError(
                "A drift is proved after a later update of the present plan"
            )

    def _unmeasured(self, q, estimate):
        """Return whether no chaser had a measured position in the update before q (rad)."""
        silent = self.rehearsal.silent(q)
        return set(silent) == set(estimate.relative_state_box_by_agent)

    def _trials(self, plan):
        """Return the StopTrials of a plan as it is rehearsed now, empty for a new one."""
        known, epoch = self._known, self.rehearsal.epoch
        if known and known.segment is plan.segments[-1] and known.epoch == epoch:
            return known
        return StopTrials(plan, epoch)

    def _end_trials(self, q):
        """Forget the known stops and end the trials that still run at anomaly q (rad)."""
        self._known = None
        for trial in self.trials:
            if not self._finished(trial, q):
                trial["ready_q"] = None

    @staticmethod
    def _finished(trial, q):
        """Return whether a recorded trial has its result at anomaly q (rad)."""
        return trial["ready_q"] is not None and Fraction(trial["ready_q"]) <= q

    def _work(self, plan, estimate, q):
        """Try stops until all processes are busy for the update that starts at q (rad)."""
        update_s = float(
            self.navigation.clock.elapsed_bounds(q, q + self.update).lower[0]
        )
        flight = self.rehearsal.known(plan, estimate.relative_state_box_by_agent)
        end = plan.segments[-1].end
        longest_s = max(
            (trial["wall_s"] for trial in self.trials if self._finished(trial, q)),
            default=0.0,
        )
        while min(self._busy_s) < update_s:
            start_s = min(self._busy_s)
            process = self._busy_s.index(start_s)
            started = time.perf_counter()
            soon = self._reached(q, start_s + longest_s, end)
            later = self._choose(
                flight.end, q, end + self.update if soon is None else soon
            )
            if later is None:
                self._busy_s = [max(busy, update_s) for busy in self._busy_s]
                break
            stop = self._proved(plan, estimate, q, later)
            wall_s = time.perf_counter() - started
            self._busy_s[process] = start_s + wall_s
            ready_q = self._reached(q, start_s + wall_s, end)
            self._known.stops[later] = (
                DriftStop(later, ready_q, *stop)
                if stop is not None and ready_q is not None and ready_q <= later
                else None
            )
            self.trials.append(
                {
                    "exact_start": str(q),
                    "process": process,
                    "tried_q": str(later),
                    "proved": stop is not None,
                    "ready_q": None if ready_q is None else str(ready_q),
                    "start_s": start_s,
                    "wall_s": wall_s,
                }
            )
        self._busy_s = [busy - update_s for busy in self._busy_s]

    def _reached(self, q, wall_s, end):
        """Return the first update (rad) after q that starts at least wall_s (s) later.

        If none up to the anomaly end (rad) does, this is None.
        """
        later, elapsed = q + self.update, self.navigation.clock.elapsed_bounds
        while later <= end:
            wall_s -= elapsed(later - self.update, later).lower[0]
            if wall_s <= 0:
                return later
            later += self.update
        return None

    def _choose(self, end, q, soon):
        """Return the next update (rad) of a plan to try as a stop, or None.

        The search covers the part of the plan that is proved without measurements and in
        which the rotation of the target is proved, if it is known. The updates that leave
        the room come first. The others follow if no drift is proved after one of those.

        Inputs: the anomaly (rad) until which the plan is proved without measurements, the
        present one and the update ``soon`` (rad) at which the next proof may be ready.
        """
        rotation = self.navigation.attitude_flow
        limit = end if rotation is None else min(end, rotation.segments[-1].anomaly[1])
        roomy, last = (
            q + (anomaly - q) // self.update * self.update
            for anomaly in (min(limit, end - self.room), limit)
        )
        known = self._known.latest(q)
        later = self._known.choose(q, soon, roomy, self.update)
        if later is None and (known is None or known.q > roomy):
            later = self._known.choose(q, soon, last, self.update)
            if later is None:
                # Trials are not all equally long, so a proof may still be ready in time.
                later = self._known.choose(q, q + self.update, last, self.update)
        return later

    def _proved(self, plan, estimate, q, later):
        """Return the fields of a DriftStop from its ``boxes`` on, or None.

        Inputs: the plan, the estimate at anomaly q (rad) and the anomaly of the stop. None
        means that no drift is proved, not even after a last burn.
        """
        chasers = tuple(estimate.relative_state_box_by_agent)
        try:
            boxes = {
                key: box.widened(self.reserve)
                for key, box in self.rehearsal.forecast(plan, later, chasers).items()
            }
            target = self.forecaster.target(estimate, later - q).endpoint
            rotation = self.navigation.attitude_flow
            pose = None if rotation is None else rotation.pose_at(later)

            def prove(burns):
                """Return the FleetClearance after changes of the velocities (m/rad)."""
                starts = {
                    key: self.burn(boxes[key], burn)
                    for key, burn in zip(chasers, burns)
                }
                return self.proof(later, target, starts, self.duration_s, pose)

            search = LastBurn(solve_linear_program, self.burn)
            burns, drift = search(chasers, prove, self.duration_s)
        except (ValueError, ArithmeticError):
            return None
        if drift.windows_s != ((0.0, self.duration_s),):
            return None
        burns = dict(zip(chasers, burns))
        return boxes, target, burns, self.burn.acceleration, drift
