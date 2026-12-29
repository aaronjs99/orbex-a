"""passive.py: How long a recorded fleet stays clear when all its engines stop.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import fields

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.control.last_burn import LastBurn
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame, exact
from orbexa.models.dynamics.relative import ExponentialAtmosphere, NonlinearModelBounds
from orbexa.proofs.clearance import FleetCoastClearance
from orbexa.solvers.linear import solve_linear_program


def _declared(kind, record):
    """Return a dataclass from the record of its fields, which may hold more."""
    return kind(**{field.name: record[field.name] for field in fields(kind)})


class RecordedPassiveSafety:
    """Prove the drift of a fleet from the navigation states of a saved approach.

    At each chosen update all engines are taken to stop. The start is then the box that the
    navigation of the mission had proved. Two spacecraft are clear when they cannot touch
    in any attitude: their centres are farther apart than the sum of the radii of the
    spheres around them. The grippers of the chasers are stowed inside these spheres, as
    during the approach. Nothing is proved about spacecraft whose spheres overlap.

    Inputs:
        metadata: ``result.metadata`` of ``mission_data.json``.
        design: ``SpacecraftMissionDesign`` of the mission; it gives the size of the bodies.
        disturbance_m_s2: bound on any acceleration that the plant leaves out.
        burn_error: bound on the error of a last burn as a share of its length.
    """

    def __init__(self, metadata, design, *, disturbance_m_s2=1e-8, burn_error=0.005):
        """Rebuild the declared plant and the reference clock of the approach.

        Raises ValueError unless ``burn_error`` lies between 0 and 1.
        """
        if not 0 <= burn_error < 1:
            raise ValueError("The error of a last burn must be a share of its length")
        plant = metadata["nonlinear_physical_bounds"]
        atmosphere = _declared(ExponentialAtmosphere, plant["atmosphere"])
        model = _declared(NonlinearModelBounds, plant | {"atmosphere": atmosphere})
        clock = _declared(ReferenceClockFrame, metadata["reference_clock"])
        self.clock, self.burn_error = clock, float(burn_error)
        self.history = metadata["navigation_history"]
        self.period_s = (
            2 * math.pi * math.sqrt(clock.semi_major_axis_m**3 / clock.mu_m3_s2)
        )
        chaser = design.chaser.body_radius_m
        target = max(
            math.hypot(*map(float, vertex))
            for component in design.geometry.components
            for vertex in component.vertices_body_m
        )
        self.proof = FleetCoastClearance(
            model,
            clock,
            target_distance_m=1.000001 * (target + chaser),
            peer_distance_m=2 * chaser,
            disturbance_m_s2=disturbance_m_s2,
        )

    def __call__(self, update, orbits, *, last_burn=False):
        """Return the record of engines that stop at the start of an update.

        Inputs: the index of the update and the number of orbits to prove. With
        ``last_burn`` also the smallest burns that keep the fleet clear are searched. A
        burn changes the velocity at once.
        Outputs: ``FleetClearance.as_dict`` with the update and its time (s), and
        ``last_burn`` with the velocity changes (m/s) in the reference frame and the proof
        after them, or the reason why there is none. Raises ValueError when the navigation
        has no valid state then or the first step cannot be proved.
        """
        state = self.history[update]
        if state["status"] != "VALID":
            raise ValueError("The navigation has no valid state at this update")
        boxes = state["relative_state_boxes"]
        duration_s, proofs = orbits * self.period_s, []

        def prove(burns):
            """Return the FleetClearance after a change of the velocities (m/rad)."""
            errors = self.burn_error * np.linalg.norm(burns, axis=1, keepdims=True)
            chasers = {
                key: self._burned(box, burn - error, burn + error)
                for (key, box), burn, error in zip(boxes.items(), burns, errors)
            }
            target = state["target_ephemeris_box"]
            proofs.append(
                self.proof(
                    exact(state["exact_q"]),
                    IntervalBox(tuple(target["lower"]), tuple(target["upper"])),
                    chasers,
                    duration_s,
                )
            )
            return proofs[-1]

        record = {"update": update, "time_s": state["physical_time_box"]["lower"][0]}
        if not last_burn:
            return record | prove(np.zeros((len(boxes), 3))).as_dict()
        try:
            search = LastBurn(solve_linear_program, self.burn_error)
            burns, fleet = search(list(boxes), prove, duration_s)
        except ValueError as error:
            if not proofs:
                raise
            return record | proofs[0].as_dict() | {"last_burn": {"refused": str(error)}}
        q = exact(state["exact_q"])
        rate = self.clock.interval_bounds((q, q))["rate_s_inv"].upper[0]
        changes = float(rate) * burns
        burn = {
            "velocity_change_m_s": dict(zip(boxes, changes.tolist())),
            "largest_m_s": float(np.linalg.norm(changes, axis=1).max()),
        }
        return record | proofs[0].as_dict() | {"last_burn": burn | fleet.as_dict()}

    @staticmethod
    def _burned(box, least, most):
        """Return a recorded box after a velocity change between two vectors (m/rad)."""
        lower, upper = np.array(box["lower"], float), np.array(box["upper"], float)
        if np.any(most):
            lower[3:] = np.nextafter(lower[3:] + least, -np.inf)
            upper[3:] = np.nextafter(upper[3:] + most, np.inf)
        return IntervalBox(tuple(lower.tolist()), tuple(upper.tolist()))

    def line(self, stop):
        """Return one line of text about a record of ``__call__`` or its refusal."""
        if "refused" in stop:
            return f"update {stop['update']}: {stop['refused']}"
        nearest = min(pair["smallest_proved_m"] for pair in stop["pairs"])
        text = (
            f"update {stop['update']} at {stop['time_s']:.0f} s: {self._windows(stop)}, "
            f"centres at least {nearest:.2f} m apart"
        )
        burn = stop.get("last_burn")
        if burn is None:
            return text
        if "refused" in burn:
            return f"{text}; {burn['refused']}"
        size = 100 * burn["largest_m_s"]
        return f"{text}; after burns up to {size:.2f} cm/s {self._windows(burn)}"

    def _windows(self, proof):
        """Return the clear time windows of a recorded proof as text, in orbits."""
        windows = ", ".join(
            f"{start / self.period_s:.3f} to {end / self.period_s:.3f}"
            for start, end in proof["clear_windows_s"]
        )
        return f"clear {windows or 'never'} of {proof['proved_s'] / self.period_s:.3f} orbits"
