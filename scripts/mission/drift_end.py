"""drift_end.py: Stop the engines of a fleet without measurements while its drift is safe.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time

import numpy as np
from orbexa.models.dynamics.reference_frame import exact
from orbexa.models.dynamics.relative import acceleration
from orbexa.proofs.clearance import TARGET, FleetCoastClearance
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


class DriftEnd:
    """Stop all engines of an unmeasured fleet at an update with a proved drift.

    A stored plan ends after some minutes, and without measurements the next one may not
    exist. A drift needs no plan. While no chaser has a measured position, this class looks
    in every new stored plan for a late update after which a drift is proved to stay clear
    for the declared time. The proof starts from the forecast of the states at that update,
    so it is ready before the fleet gets there. The fleet flies on, because its sensors may
    return or a new plan may come. If neither has happened when it reaches the update, the
    engines stop. Without such an update the class looks again after a quarter of the part
    of the plan that is proved without measurements.
    """

    # Shares of the declared time that are proved one after the other. A drift past the
    # target fails at the first one already.
    shares = (0.04, 0.2, 1.0)
    # The search ends when the found update is at most this share of the proved part of the
    # plan away from a later one without a proved drift.
    accuracy = 1 / 8

    def __init__(self, forecaster, rehearsal, proof, *, orbits, update):
        """Store the parts.

        Inputs: the FallbackForecaster of the target, the OutageRehearsal, the
        FleetCoastClearance, the number of orbits for which a drift must stay clear, and
        one update (rad).
        """
        self.forecaster, self.rehearsal, self.proof = forecaster, rehearsal, proof
        self.duration_s, self.update = float(orbits * proof.period_s), exact(update)
        self.searches = []
        self._forget()

    def _forget(self):
        """Drop the last search. Its proof holds only while its plan is flown."""
        self._segment = self._epoch = self._until = self._drift = None

    def __call__(self, runtime, estimate):
        """Return the FleetClearance of the drift if the engines must stop now, or None.

        Inputs: the runtime with the stored plan, and the navigation estimate at its clock.
        ``searches`` gets a record of every search with the anomalies (rad) that it tried.
        """
        q, plan = exact(estimate.exact_event_q), runtime.active_fallback
        silent = self.rehearsal.silent(q)
        if set(silent) != set(estimate.relative_state_box_by_agent):
            self._forget()
            return None
        # The forecast holds while the fleet flies this plan as rehearsed.
        same = (
            self._segment is plan.segments[-1] and self._epoch == self.rehearsal.epoch
        )
        if same and q < self._until:
            return None
        if not same or self._drift is None or q > self._until:
            self._search(plan, estimate, q, silent)
        return self._drift if q == self._until else None

    def _search(self, plan, estimate, q, silent):
        """Look for a late update of the plan with a proved drift, and store it.

        The search halves the time from the end of the part of the plan that is proved
        without measurements, until a drift is proved. It then goes back toward the end.
        """
        started, tried = time.perf_counter(), []
        end = self.rehearsal.known_end(plan, silent)
        if end is None:
            boxes = estimate.relative_state_box_by_agent
            end = self.rehearsal.proved_end(plan, q, boxes, silent)
        self._segment, self._epoch = plan.segments[-1], self.rehearsal.epoch
        last = at = max(0, (end - q) // self.update)
        good, bad, self._drift = 0, last + 1, None
        while True:
            later = q + at * self.update
            tried.append(str(later))
            drift = self._proved(plan, estimate, later, silent)
            if drift is None:
                bad = at
            else:
                good, self._drift = at, drift
            if bad == 0 or bad - good <= max(1, self.accuracy * last) and self._drift:
                break
            at = (good + bad) // 2
        self._until = q + (good if self._drift else max(1, last // 4)) * self.update
        self.searches.append(
            {
                "exact_start": str(q),
                "tried_q": tried,
                "proved_q": str(self._until) if self._drift else None,
                "wall_s": time.perf_counter() - started,
            }
        )

    def _proved(self, plan, estimate, later, silent):
        """Return the proof of a drift from an anomaly (rad), or None without one."""
        width = later - exact(estimate.exact_event_q)
        boxes, target = (
            estimate.relative_state_box_by_agent,
            estimate.target_ephemeris_box,
        )
        drift = None
        try:
            if width:
                boxes = self.rehearsal.forecast(plan, later, silent)
                target = self.forecaster.target(estimate, width).endpoint
            for share in self.shares:
                duration_s = share * self.duration_s
                drift = self.proof(later, target, boxes, duration_s)
                if drift.windows_s != ((0.0, duration_s),):
                    return None
        except (ValueError, ArithmeticError):
            return None
        return drift
