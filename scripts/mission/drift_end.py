"""drift_end.py: Stop the engines of a fleet without measurements while its drift is safe.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from fractions import Fraction
from itertools import pairwise

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import acceleration
from orbexa.proofs.clearance import TARGET, FleetClearance, FleetCoastClearance
from scipy.integrate import solve_ivp


def fleet_coast_clearance(model, clock, design, *, disturbance_m_s2=1e-8):
    """Return the FleetCoastClearance for the bodies of a spacecraft design.

    Two spacecraft need the sum of the radii of the spheres around them. The sphere of the
    target is centered on its center of mass and contains every vertex of its body.

    Inputs: the ``NonlinearModelBounds``, the ``ReferenceClockFrame``, the
    ``SpacecraftMissionDesign`` and a bound on any acceleration that the plant leaves out.
    """
    chaser = design.chaser.body_radius_m
    target = max(
        math.hypot(*map(float, vertex))
        for component in design.geometry.components
        for vertex in component.vertices_body_m
    )
    return FleetCoastClearance(
        model,
        clock,
        target_distance_m=1.000001 * (target + chaser),
        peer_distance_m=2 * chaser,
        disturbance_m_s2=disturbance_m_s2,
    )


class DriftFlight:
    """Simulate the true drift of a fleet and compare its distances with the proof."""

    # Times per interval between two output times of the proof.
    samples = 20

    def __init__(self, truth):
        """Store the ``NonlinearRelativeDynamics`` of the simulated spacecraft."""
        self.truth = truth

    def __call__(self, q, target_state, relative_states, fleet):
        """Return the smallest distance (m) of every pair and its least excess (m).

        The excess is the simulated distance minus the proved one in the same interval.

        Inputs: the anomaly (rad) of the stop, the true inertial state of the target, the
        true relative state of every chaser there, and the FleetClearance of the drift.
        """
        chasers = np.array(list(relative_states.values()))
        starts = [target_state, *self.truth.clock.to_inertial(chasers, q, target_state)]
        times = np.array(fleet.times_s)
        times = np.linspace(times[:-1], times[1:], self.samples + 1, axis=1)
        sigma = (
            self.truth.parameters["sigma_target"],
            self.truth.parameters["sigma_chaser"],
        )
        places = {
            key: self._path(start, sigma[index > 0], times)
            for index, (key, start) in enumerate(
                zip((TARGET, *relative_states), starts)
            )
        }
        result = []
        for pair in fleet.pairs:
            distance = np.linalg.norm(places[pair.second] - places[pair.first], axis=2)
            smallest = distance.min(axis=1)
            result.append(
                {
                    "spacecraft": (pair.first, pair.second),
                    "smallest_m": float(smallest.min()),
                    "least_excess_m": float((smallest - pair.proved_m).min()),
                }
            )
        return result

    def _path(self, start, sigma, times):
        """Return the inertial positions (m) at an array of times (s) after the stop.

        Inputs: the inertial state at the stop and the drag parameter (m^2/kg).
        """
        truth = self.truth

        def rhs(_, state):
            """Return the derivative of the inertial state with respect to time."""
            force = acceleration(
                state, truth.model, truth.parameters, truth.arithmetic, sigma
            )
            return [*state[3:], *force]

        path = solve_ivp(
            rhs,
            (0.0, times[-1, -1]),
            start,
            method="DOP853",
            dense_output=True,
            rtol=1e-13,
            atol=1e-9,
        )
        if not path.success:
            raise RuntimeError("The simulated drift failed: " + str(path.message))
        return np.moveaxis(path.sol(times.ravel())[:3].reshape(3, *times.shape), 0, 2)


@dataclass(frozen=True)
class DriftStop:
    """An update after which a fleet is proved to drift without contact.

    The FleetClearance ``drift`` starts at the anomaly ``q`` (rad) from the relative state
    ``boxes`` of the chasers and the inertial state box ``target``. The proof is ready at
    the update ``ready_q`` (rad), which is not after the stop.
    """

    q: Fraction
    ready_q: Fraction
    boxes: dict
    target: IntervalBox
    drift: FleetClearance

    def covers(self, estimate):
        """Return whether the proof starts from boxes that contain an estimate."""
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

    def latest(self, q=None):
        """Return the DriftStop with the latest stop, or None.

        With an anomaly ``q`` (rad), only the proofs that are ready there count.
        """
        found = [
            stop
            for stop in self.stops.values()
            if stop is not None and (q is None or stop.ready_q <= q)
        ]
        return max(found, key=lambda stop: stop.q, default=None)

    def choose(self, first, last, update):
        """Return the anomaly (rad) to try next, or None if nothing is left.

        Inputs: the first and the last anomaly that may be tried and one update (rad).
        Stops before a proved one are left out. The last update comes first, and then the
        middle of the longest range without a trial.
        """
        proved = self.latest()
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

    A stored plan ends after some minutes, and without measurements the next one may not
    exist. A drift needs no plan. While no chaser has a measured position, this class looks
    on the stored plan for late updates after which a drift is proved to stay clear for
    the declared time. The proof starts from the forecast of the states at that update. The
    fleet flies on until the latest one that is known, because its sensors may return, and
    there the engines stop.

    The search has a process of its own and tries one update at a time, while the fleet
    flies. A proof counts only from the update at which the process has finished it. The
    class computes each trial at once and measures its time, so a mission with this
    search depends on the speed of the computer. ``trials`` records all of them.

    Once a stop is known, the fleet changes only to a plan with a proved stop that is not
    earlier. The process therefore tries the next plan as soon as that plan is computed, if
    the fleet will reach its start. If the measurements never return and the states stay in
    the forecast, the flight ends in a proved drift. If they do not stay there, the search
    starts again.
    """

    # Shares of the declared time that are proved one after the other. A drift past the
    # target fails at the first one already.
    shares = (0.04, 0.2, 1.0)
    # The forecast boxes get wider by this share, because the thruster errors of the flight
    # are not those of the rehearsal.
    reserve = Fraction(1, 20)

    def __init__(self, forecaster, rehearsal, navigation, proof, *, orbits, update):
        """Store the parts.

        Inputs: the FallbackForecaster of the target, the OutageRehearsal, the navigation
        filter, the FleetCoastClearance, the number of orbits for which a drift must stay
        clear, and one update (rad).
        """
        self.forecaster, self.rehearsal = forecaster, rehearsal
        self.navigation, self.proof = navigation, proof
        self.duration_s, self.update = float(orbits * proof.period_s), exact(update)
        # The time (s) for which the process is still busy, and its longest trial.
        self._busy_s = self._longest_s = 0.0
        self.trials, self._plans = [], []

    def __call__(self, runtime, estimate, job=None):
        """Return the FleetClearance of the drift if the engines stop now, or None.

        Inputs: the runtime with the stored plan, the navigation estimate at its clock,
        and the AheadJob with the next plan. Without a stop the process then works for the
        flight time of one update.
        """
        q = exact(estimate.exact_event_q)
        if not self._unmeasured(q, estimate):
            self._plans, self._busy_s = [], 0.0
            return None
        plan = runtime.active_fallback
        stop = self._trials(plan).latest(q)
        if stop is not None and stop.q <= q:
            if stop.covers(estimate):
                return stop.drift
            self._plans = []
        following = None if job is None or job.plan is None else job
        self._plans = [self._trials(plan)] + (
            [] if following is None else [self._trials(following.plan)]
        )
        self._work(plan, estimate, q, following)
        return None

    def admit(self, runtime, plan, estimate):
        """Raise ValueError if a change to a plan would give up a proved drift.

        Inputs: the runtime with the present plan, the new plan that starts now, and the
        navigation estimate.
        """
        q = exact(estimate.exact_event_q)
        if not self._unmeasured(q, estimate):
            return
        present = self._trials(runtime.active_fallback).latest(q)
        if present is None or (present.q == q and not present.covers(estimate)):
            return
        stop = self._trials(plan).latest(q)
        if stop is None or stop.q < present.q:
            raise ValueError(
                "A drift is proved after a later update of the present plan"
            )

    def _unmeasured(self, q, estimate):
        """Return whether no chaser had a measured position in the update before q (rad)."""
        silent = self.rehearsal.silent(q)
        return set(silent) == set(estimate.relative_state_box_by_agent)

    def _trials(self, plan):
        """Return the StopTrials of a plan as it is rehearsed now, empty for a new one."""
        epoch = self.rehearsal.epoch
        for known in self._plans:
            if known.segment is plan.segments[-1] and known.epoch == epoch:
                return known
        return StopTrials(plan, epoch)

    def _work(self, plan, estimate, q, job):
        """Try stops until the process is busy for the update that starts at q (rad).

        Inputs: the present plan, the estimate at q and the AheadJob of the next plan or
        None.
        """
        update_s = self.navigation.clock.elapsed_bounds(q, q + self.update).lower[0]
        while self._busy_s < update_s:
            started = time.perf_counter()
            after = math.ceil((self._busy_s + self._longest_s) / update_s)
            choice = self._choose(
                plan, estimate, q, q + max(1, after) * self.update, job
            )
            if choice is None:
                self._busy_s = float(update_s)
                break
            trials, later, flights = choice
            proved = self._proved(flights, estimate, q, later)
            wall_s = time.perf_counter() - started
            self._busy_s += wall_s
            self._longest_s = max(self._longest_s, wall_s)
            ready_q = q + math.ceil(self._busy_s / update_s) * self.update
            trials.stops[later] = (
                DriftStop(later, ready_q, *proved)
                if proved is not None and ready_q <= later
                else None
            )
            self.trials.append(
                {
                    "exact_start": str(q),
                    "next_plan": flights[-1][0] is not plan,
                    "tried_q": str(later),
                    "proved": proved is not None,
                    "ready_q": str(ready_q),
                    "wall_s": wall_s,
                }
            )
        self._busy_s -= float(update_s)

    def _choose(self, plan, estimate, q, soon, job):
        """Return the StopTrials, the anomaly (rad) and the flight to try, or None.

        The next plan comes first if it starts before the proved stop of the present one and
        a proof can be ready by then. The search covers the part of a plan that is proved
        without measurements and in which the rotation of the target is proved.

        Inputs: the present plan, the estimate at q (rad), the update ``soon`` (rad) at
        which the next proof may be ready, and the AheadJob of the next plan or None.
        Outputs: the flight is a list of plans, each with the anomaly at which it ends.
        """
        present = self._plans[0]
        proved = present.latest()
        if proved and job and job.ready_q <= q and soon <= job.start_q <= proved.q:
            following = self._plans[1]
            last = self._last(q, Fraction(job.record["proved_until_q"]))
            first = max(proved.q, job.start_q + self.update)
            later = following.choose(first, last, self.update)
            if later is not None:
                return following, later, [(plan, job.start_q), (job.plan, later)]
        boxes = estimate.relative_state_box_by_agent
        end = self.rehearsal.known_end(plan, boxes)
        if end is None:
            end = self.rehearsal.proved_end(plan, q, boxes, tuple(boxes))
        later = present.choose(soon, self._last(q, end), self.update)
        return None if later is None else (present, later, [(plan, later)])

    def _last(self, q, end):
        """Return the last update (rad) from q up to the end of a plan's proof (rad)."""
        rotation = self.navigation.attitude_flow
        if rotation is not None:
            end = min(end, rotation.segments[-1].anomaly[1])
        return q + (end - q) // self.update * self.update

    def _proved(self, flights, estimate, q, later):
        """Return the boxes, the target box and the FleetClearance of a stop, or None.

        Inputs: the flight as ``_choose`` returns it, the estimate at anomaly q (rad) and
        the anomaly of the stop. None means that no drift is proved.
        """
        try:
            boxes = {
                key: box.widened(self.reserve)
                for key, box in self.rehearsal.forecast(
                    flights, tuple(estimate.relative_state_box_by_agent)
                ).items()
            }
            target = self.forecaster.target(estimate, later - q).endpoint
            for share in self.shares:
                duration_s = share * self.duration_s
                drift = self.proof(later, target, boxes, duration_s)
                if drift.windows_s != ((0.0, duration_s),):
                    return None
        except (ValueError, ArithmeticError):
            return None
        return boxes, target, drift
