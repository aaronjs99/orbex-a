"""drift_end.py: Stop the engines of a fleet without measurements while its drift is safe.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from fractions import Fraction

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


def _widened(box, share):
    """Return a box whose half-widths are larger by a share."""
    margin = [share * (b - a) / 2 for a, b in zip(box.lower, box.upper)]
    return IntervalBox(
        tuple(a - m for a, m in zip(box.lower, margin)),
        tuple(b + m for b, m in zip(box.upper, margin)),
    )


@dataclass(frozen=True)
class DriftStop:
    """The update of a stored plan at which a fleet stops its engines or looks again.

    ``segment`` is the last segment of the plan and ``epoch`` the count of the
    OutageRehearsal. Together they name a flight as it was rehearsed. The FleetClearance
    ``drift`` starts at the anomaly ``q`` (rad) from the relative state ``boxes`` of the
    chasers and the inertial state box ``target``. Without a proved drift these are None,
    and ``q`` is the time to look again.
    """

    segment: object
    epoch: int
    q: Fraction
    boxes: dict | None = None
    target: IntervalBox | None = None
    drift: FleetClearance | None = None

    def covers(self, estimate):
        """Return whether a proved drift starts from boxes that contain an estimate."""
        boxes = estimate.relative_state_box_by_agent
        return (
            self.drift is not None
            and self.q == estimate.exact_event_q
            and self.target.contains(estimate.target_ephemeris_box)
            and all(self.boxes[key].contains(box) for key, box in boxes.items())
        )


class DriftEnd:
    """Stop all engines of an unmeasured fleet at an update with a proved drift.

    A stored plan ends after some minutes, and without measurements the next one may not
    exist. A drift needs no plan. While no chaser has a measured position, this class looks
    on the stored plan for a late update after which a drift is proved to stay clear for
    the declared time. The proof starts from the forecast of the states at that update. The
    fleet flies on until then, because its sensors may return. At that update the class
    looks for a later one, and if there is none, the engines stop. As long as it knows no
    such update, it looks again after a quarter of the time in which it looked.

    Once such an update is known, the fleet changes only to a plan that has one too, and not
    an earlier one. If the measurements never return and the states stay in the forecast, it
    therefore ends in a proved drift. If they do not and no drift is proved from the present
    states either, the search goes on.
    """

    # Shares of the declared time that are proved one after the other. A drift past the
    # target fails at the first one already.
    shares = (0.04, 0.2, 1.0)
    # The search ends when the found update is at most this share of the searched time away
    # from a later one without a proved drift.
    accuracy = 1 / 8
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
        self.searches, self._stops = [], []

    def __call__(self, runtime, estimate):
        """Return the FleetClearance of the drift if the engines must stop now, or None.

        Inputs: the runtime with the stored plan, and the navigation estimate at its clock.
        ``searches`` gets a record of every search with the anomalies (rad) that it tried.
        """
        q = exact(estimate.exact_event_q)
        if not self._unmeasured(q, estimate):
            self._stops = []
            return None
        stop = self._current(runtime.active_fallback, estimate, q)
        return stop.drift if stop.q == q else None

    def admit(self, runtime, plan, estimate):
        """Raise ValueError if a change to a plan would give up a proved drift.

        Inputs: the runtime with the present plan, the new plan that starts now, and the
        navigation estimate.
        """
        q = exact(estimate.exact_event_q)
        if not self._unmeasured(q, estimate):
            return
        present = self._current(runtime.active_fallback, estimate, q)
        if present.drift is None:
            return
        stop = self._search(plan, estimate, q)
        if stop.drift is None or stop.q < present.q:
            raise ValueError(
                "A drift is proved after a later update of the present plan"
            )
        self._stops.append(stop)

    def _unmeasured(self, q, estimate):
        """Return whether no chaser had a measured position in the update before q (rad)."""
        silent = self.rehearsal.silent(q)
        return set(silent) == set(estimate.relative_state_box_by_agent)

    def _current(self, plan, estimate, q):
        """Return the DriftStop of the plan that the fleet flies at anomaly q (rad).

        The remembered one holds until its update, if the plan is flown as rehearsed.
        """
        segment, epoch, stop = plan.segments[-1], self.rehearsal.epoch, None
        for known in self._stops:
            if known.segment is segment and known.epoch == epoch:
                stop = known
        if stop is None or q >= stop.q:
            stop = self._search(plan, estimate, q, stop)
        self._stops = [stop]
        return stop

    def _search(self, plan, estimate, q, present=None):
        """Return the DriftStop for a late update of a plan from anomaly q (rad).

        The search covers the part of the plan that is proved without measurements and in
        which the rotation of the target is proved. It halves the time from its end until
        a drift is proved, and then goes back toward the end. ``present`` is a DriftStop
        for q. It is used if it covers the estimate.
        """
        started, tried = time.perf_counter(), []
        boxes, rotation = (
            estimate.relative_state_box_by_agent,
            self.navigation.attitude_flow,
        )
        end = self.rehearsal.known_end(plan, boxes)
        if end is None:
            end = self.rehearsal.proved_end(plan, q, boxes, tuple(boxes))
        if rotation is not None:
            end = min(end, rotation.segments[-1].anomaly[1])
        last = at = max(0, (end - q) // self.update)
        good, bad = 0, last + 1
        found = present if present is not None and present.covers(estimate) else None
        while bad and (found is None or bad - good > max(1, self.accuracy * last)):
            later = q + at * self.update
            stop = self._proved(plan, estimate, q, later)
            if stop is None:
                bad = at
            else:
                good, found = at, stop
            tried.append(str(later))
            at = (good + bad) // 2
        self.searches.append(
            {
                "exact_start": str(q),
                "tried_q": tried,
                "proved_q": None if found is None else str(found.q),
                "wall_s": time.perf_counter() - started,
            }
        )
        if found is not None:
            return found
        again = q + max(1, last // 4) * self.update
        return DriftStop(plan.segments[-1], self.rehearsal.epoch, again)

    def _proved(self, plan, estimate, q, later):
        """Return the DriftStop for an update of a plan, or None without a proved drift.

        Inputs: the plan, the estimate at anomaly q (rad) and the anomaly of the update.
        """
        boxes, target = (
            estimate.relative_state_box_by_agent,
            estimate.target_ephemeris_box,
        )
        try:
            if later > q:
                boxes = {
                    key: _widened(box, self.reserve)
                    for key, box in self.rehearsal.forecast(
                        plan, later, tuple(boxes)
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
        return DriftStop(
            plan.segments[-1], self.rehearsal.epoch, later, boxes, target, drift
        )
