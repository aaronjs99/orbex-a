"""passive.py: How long a recorded fleet stays clear when all its engines stop.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import fields

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.control.last_burn import LastBurn, ShortBurn
from orbexa.mission.drift_end import fleet_coast_clearance
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame, exact
from orbexa.models.dynamics.relative import ExponentialAtmosphere, NonlinearModelBounds
from orbexa.proofs.attitude import TargetPose
from orbexa.solvers.linear import solve_linear_program


def _declared(kind, record):
    """Return a dataclass from the record of its fields, which may hold more."""
    return kind(**{field.name: record[field.name] for field in fields(kind)})


class RecordedPassiveSafety:
    """Prove the drift of a fleet from the navigation states of a saved approach.

    At each chosen update all engines are taken to stop. The start is then the box that the
    navigation of the mission had proved. Two spacecraft are clear when they cannot touch
    in any attitude: their centres are farther apart than the sum of the radii of the
    spheres around them. A chaser is also clear of the target when its sphere misses the
    body of the target, which turns with the rotation that the navigation had proved. The
    grippers of the chasers are stowed inside their spheres, as during the approach.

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
        limits = [min(-row["lower"], row["upper"]) for row in metadata["input_bounds"]]
        plant = metadata["nonlinear_physical_bounds"]
        atmosphere = _declared(ExponentialAtmosphere, plant["atmosphere"])
        model = _declared(NonlinearModelBounds, plant | {"atmosphere": atmosphere})
        clock = _declared(ReferenceClockFrame, metadata["reference_clock"])
        self.clock, self.history = clock, metadata["navigation_history"]
        self.burn = ShortBurn(min(limits), burn_error, float(clock.eccentricity))
        self.proof = fleet_coast_clearance(
            model, clock, design, disturbance_m_s2=disturbance_m_s2
        )
        self.period_s = self.proof.period_s

    def __call__(self, update, orbits, *, last_burn=False):
        """Return the record of engines that stop at the start of an update.

        Inputs: the index of the update and the number of orbits to prove. With
        ``last_burn`` also the smallest burns that keep the fleet clear are searched. A
        burn starts at the stop and uses the thrust that every direction allows.
        Outputs: ``FleetClearance.as_dict`` with the update and its time (s), and
        ``last_burn`` with the velocity changes (m/s) in the reference frame and the proof
        after them, or the reason why there is none. Raises ValueError when the navigation
        has no valid state then or the first step cannot be proved.
        """
        state = self.history[update]
        if state["status"] != "VALID":
            raise ValueError("The navigation has no valid state at this update")
        q = exact(state["exact_q"])
        boxes = {
            key: self._box(box) for key, box in state["relative_state_boxes"].items()
        }
        target, rate = (
            self._box(state[name])
            for name in ("target_ephemeris_box", "target_angular_velocity_box")
        )
        pose = TargetPose(
            state["target_orientation_matrix"],
            state["target_orientation_operator_error"],
            rate,
        )
        duration_s, proofs = orbits * self.period_s, []

        def prove(burns):
            """Return the FleetClearance after a change of the velocities (m/rad)."""
            chasers = {
                key: self.burn(box, burn)
                for (key, box), burn in zip(boxes.items(), burns)
            }
            proofs.append(self.proof(q, target, chasers, duration_s, pose))
            return proofs[-1]

        record = {"update": update, "time_s": state["physical_time_box"]["lower"][0]}
        if not last_burn:
            return record | prove(np.zeros((len(boxes), 3))).as_dict()
        try:
            search = LastBurn(solve_linear_program, self.burn)
            burns, fleet = search(list(boxes), prove, duration_s)
        except ValueError as error:
            if not proofs:
                raise
            return record | proofs[0].as_dict() | {"last_burn": {"refused": str(error)}}
        rate = self.clock.interval_bounds((q, q))["rate_s_inv"].upper[0]
        changes = float(rate) * burns
        burn = {
            "velocity_change_m_s": dict(zip(boxes, changes.tolist())),
            "largest_m_s": float(np.linalg.norm(changes, axis=1).max()),
        }
        return record | proofs[0].as_dict() | {"last_burn": burn | fleet.as_dict()}

    @staticmethod
    def _box(record):
        """Return the IntervalBox of a record."""
        return IntervalBox(tuple(record["lower"]), tuple(record["upper"]))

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
