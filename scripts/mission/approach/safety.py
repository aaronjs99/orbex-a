# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu, Brett T. Lopez                *
# * Contact: {aaronjs, btlopez}@ucla.edu                    *
# *                                                         *
# ***********************************************************/

"""safety.py: Measured physical safety and matched-tube planning margins.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:
    from orbexa.models.configuration.model import SimulationConfig
    from orbexa.models.targets.contracts import TargetGeometry


class MissionSafety:
    """Physical target margins, pairwise spacing and actuator feasibility."""

    def __init__(
        self,
        config: SimulationConfig,
        target: TargetGeometry,
        *,
        chaser_body_radius: float = 0.0,
    ):
        """Store the config and target and derive the spacing and tolerance values.

        chaser_body_radius is the chaser bounding radius (m). Raises ValueError if it
        is not finite and nonnegative, or if the minimum pair separation is below
        twice that radius.
        """
        self.config = config
        self.target = target
        if not np.isfinite(chaser_body_radius) or chaser_body_radius < 0:
            raise ValueError("chaser_body_radius must be finite and nonnegative")
        self.chaser_body_radius = float(chaser_body_radius)
        self.min_chaser_separation = float(config.mpc.min_chaser_separation)
        if self.min_chaser_separation < 2 * self.chaser_body_radius:
            raise ValueError(
                "Minimum pair separation must accommodate both finite chaser bodies"
            )
        self.target_safety_tolerance = float(config.mission.target_safety_tolerance)

    def clip_control(self, control: np.ndarray) -> np.ndarray:
        """Return a copy of control clipped to the configured input bounds.

        Only the first len(control) bounds are used; a bound given as the string
        "-Inf" or "+Inf" is skipped.
        """
        clipped = np.asarray(control, dtype=float).copy()
        for idx, bound in enumerate(self.config.mpc.input_bounds[: len(clipped)]):
            lower = bound.get("lower", -np.inf)
            upper = bound.get("upper", np.inf)
            if lower != "-Inf":
                clipped[idx] = max(float(lower), clipped[idx])
            if upper != "+Inf":
                clipped[idx] = min(float(upper), clipped[idx])
        return clipped

    def composite_margin(self, position, anomaly, expansion=0.0):
        """Numerical union distance in the declared moving target frame."""
        collision = self.target.collision_params("docking", anomaly)
        if collision.get("shape") != "composite":
            raise ValueError(
                "Geometry-bearing targets must declare composite collision data"
            )
        center = np.asarray(collision.get("center"), dtype=float)
        point = np.asarray(position, dtype=float)
        if (
            center.shape != (3,)
            or point.shape != (3,)
            or not np.all(np.isfinite(center))
            or not np.all(np.isfinite(point))
        ):
            raise ValueError("Composite margin needs a finite point and target center")
        if not np.isfinite(expansion) or expansion < 0:
            raise ValueError(
                "Composite margin expansion must be finite and nonnegative"
            )
        body = self.target.rotation_matrix_at(anomaly).T @ (point - center)
        return float(self.target.geometry.signed_distance(body) - expansion)

    def safety_margins(
        self,
        actual: dict[str, list[list[float]]],
        anom_history: Sequence[float],
        tube_radius_history: Sequence[float],
    ) -> tuple[dict[str, list[float]], dict[str, list[float]]]:
        """Compute physical safety margins separately from tube-tightened margins.

        Physical margins answer whether the actual chaser is outside the solid
        target.  Tightened margins include the dynamic tube radius and are a
        robust-planning diagnostic, so they can be negative while the physical
        margin remains safe.
        Outputs: the physical and the tightened margins in m by chaser ID.
        """
        physical, tightened = {}, {}
        for chaser_id, states in actual.items():
            physical[chaser_id], tightened[chaser_id] = [], []
            for idx, state in enumerate(states):
                anom = anom_history[min(idx, len(anom_history) - 1)]
                tube_radius = tube_radius_history[
                    min(idx, len(tube_radius_history) - 1)
                ]
                position = np.asarray(state[:3], dtype=float)
                physical[chaser_id].append(
                    self.composite_margin(position, anom, self.chaser_body_radius)
                )
                tightened[chaser_id].append(
                    self.composite_margin(
                        position, anom, tube_radius + self.chaser_body_radius
                    )
                )
        return physical, tightened

    def active_target_margins_safe(
        self, active_margins: dict[str, Sequence[float]]
    ) -> bool:
        """Return True unless some margin is below minus the target safety tolerance.

        NaN values are ignored and empty sequences are accepted.
        """
        for values in active_margins.values():
            arr = np.asarray(values, dtype=float)
            if arr.size and float(np.nanmin(arr)) < -self.target_safety_tolerance:
                return False
        return True

    def pairwise_spacing_safe(
        self, pairwise_spacing: Sequence[dict[str, float]]
    ) -> bool:
        """Return True if every finite pair spacing is at least the minimum separation.

        A tolerance equal to the target safety tolerance is allowed. Returns True when
        no finite spacing is present.
        """
        values = [
            float(value)
            for entry in pairwise_spacing
            for value in entry.values()
            if np.isfinite(value)
        ]
        if not values:
            return True
        return min(values) >= self.min_chaser_separation - self.target_safety_tolerance

    def spacing_history(
        self,
        actual: dict[str, list[list[float]]],
        anom_history: Sequence[float],
    ) -> list[dict[str, float]]:
        """Return, for each sample in anom_history, the pair distances between chasers.

        Keys are "<left_id>:<right_id>" in the order of actual; values are position
        distances (m). A chaser with fewer samples than anom_history repeats its last
        state.
        """
        chaser_ids = list(actual.keys())
        spacing = []
        for idx in range(len(anom_history)):
            entry: dict[str, float] = {}
            for left_idx, left_id in enumerate(chaser_ids):
                for right_id in chaser_ids[left_idx + 1 :]:
                    left = np.asarray(
                        actual[left_id][min(idx, len(actual[left_id]) - 1)][:3]
                    )
                    right = np.asarray(
                        actual[right_id][min(idx, len(actual[right_id]) - 1)][:3]
                    )
                    entry[f"{left_id}:{right_id}"] = float(np.linalg.norm(left - right))
            spacing.append(entry)
        return spacing

    def planned_separation_messages(self, plans: dict[str, Any]) -> list[str]:
        """Check both newly planned tubes before any fleet command is applied."""
        messages = []
        ids = list(plans)
        for i, key in enumerate(ids):
            for other in ids[i + 1 :]:
                first, second = plans[key], plans[other]
                distance = np.linalg.norm(
                    np.asarray(first.result.state_trajectory)[:3].T
                    - np.asarray(second.result.state_trajectory)[:3].T,
                    axis=1,
                )
                required = (
                    self.min_chaser_separation
                    + first.profile.position_radius
                    + second.profile.position_radius
                )
                if np.min(distance - required) < -self.target_safety_tolerance:
                    messages.append(
                        f"{key}/{other}: simultaneous planned tubes conflict"
                    )
        return messages
