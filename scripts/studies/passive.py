"""passive.py: How long a recorded fleet stays clear when all its engines stop.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import fields

from orbexa.common.intervals import IntervalBox
from orbexa.models.dynamics.reference_frame import ReferenceClockFrame, exact
from orbexa.models.dynamics.relative import ExponentialAtmosphere, NonlinearModelBounds
from orbexa.proofs.clearance import FleetCoastClearance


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
    """

    def __init__(self, metadata, design, *, disturbance_m_s2=1e-8):
        """Rebuild the declared plant and the reference clock of the approach."""
        plant = metadata["nonlinear_physical_bounds"]
        atmosphere = _declared(ExponentialAtmosphere, plant["atmosphere"])
        model = _declared(NonlinearModelBounds, plant | {"atmosphere": atmosphere})
        clock = _declared(ReferenceClockFrame, metadata["reference_clock"])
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

    def __call__(self, update, orbits):
        """Return the record of engines that stop at the start of an update.

        Inputs: the index of the update and the number of orbits to prove.
        Outputs: ``FleetClearance.as_dict`` with the update and its time (s). Raises
        ValueError when the navigation has no valid state then or the first step cannot be
        proved.
        """
        state = self.history[update]
        if state["status"] != "VALID":
            raise ValueError("The navigation has no valid state at this update")

        def box(record):
            """Return a recorded box."""
            return IntervalBox(tuple(record["lower"]), tuple(record["upper"]))

        relatives = state["relative_state_boxes"]
        fleet = self.proof(
            exact(state["exact_q"]),
            box(state["target_ephemeris_box"]),
            {key: box(value) for key, value in relatives.items()},
            orbits * self.period_s,
        )
        start = state["physical_time_box"]["lower"][0]
        return {"update": update, "time_s": start} | fleet.as_dict()

    def line(self, stop):
        """Return one line of text about a record of ``__call__`` or its refusal."""
        if "refused" in stop:
            return f"update {stop['update']}: {stop['refused']}"
        windows = ", ".join(
            f"{start / self.period_s:.3f} to {end / self.period_s:.3f}"
            for start, end in stop["clear_windows_s"]
        )
        nearest = min(pair["smallest_proved_m"] for pair in stop["pairs"])
        return (
            f"update {stop['update']} at {stop['time_s']:.0f} s: clear {windows or 'never'}"
            f" of {stop['proved_s'] / self.period_s:.3f} orbits, "
            f"centres at least {nearest:.2f} m apart"
        )
