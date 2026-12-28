"""samples.py: Recorded-sample alignment and saved target orientation.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from types import SimpleNamespace

import numpy as np
from orbexa.common.geometry.algebra import tait_bryan_to_rotation_matrix
from orbexa.evidence.records.results import ADTMPCMissionResult


def recorded_array(value) -> np.ndarray:
    """Read a numeric history without turning malformed optional data into states."""
    try:
        return np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        return np.empty(0)


class MissionSamples:
    """Aligned recorded states and saved target orientation for the Studio projection.

    Missing histories are never extrapolated or reconstructed. ``notes`` names what the
    record lacks.
    """

    def __init__(self, result: ADTMPCMissionResult):
        """Align a recorded result's anomaly, trajectory, phase and target histories.

        Inputs:
            result: mission result object, or a mapping whose missing fields default
                to empty values.
        Outputs:
            Sets the aligned arrays and metadata as attributes (``q``, ``states``,
            ``ids``, ``phases``, ``orientation``, ``rotations``, ``goals_body``,
            ``position_error``, ``notes``). Samples are cut at the first nonfinite
            value and at the shortest trajectory; ``notes`` records each truncation or
            omission.
        """
        if isinstance(result, Mapping):
            result = SimpleNamespace(
                **{
                    "metadata": {},
                    "anom_history": [],
                    "actual_trajectories": {},
                    "sample_phase_history": [],
                    "target_attitude_history": [],
                    "target": {},
                    "docking_points": {},
                    "nominal_trajectories": {},
                    "tube_diagnostics": {},
                    **result,
                }
            )
        self.result = result
        self.target = result.target or {}
        self.metadata = result.metadata or {}
        self.notes: list[str] = []
        q = recorded_array(result.anom_history).reshape(-1)
        if len(q) and not np.all(np.isfinite(q)):
            q = q[: int(np.flatnonzero(~np.isfinite(q))[0])]
            self.notes.append(
                "Views stop before the first nonfinite recorded anomaly sample."
            )
        trajectories = {}
        for identifier, values in result.actual_trajectories.items():
            values = recorded_array(values)
            if values.ndim == 2 and values.shape[1] >= 6 and len(values):
                values = values[:, :6]
                finite = np.all(np.isfinite(values), axis=1)
                if not np.all(finite):
                    values = values[: int(np.flatnonzero(~finite)[0])]
                    self.notes.append(
                        f"{identifier} stops before its first nonfinite recorded state."
                    )
                if len(values):
                    trajectories[identifier] = values
                else:
                    self.notes.append(
                        f"No usable recorded state trajectory for {identifier}."
                    )
            else:
                self.notes.append(
                    f"No usable recorded state trajectory for {identifier}."
                )
        count = (
            min([len(q)] + [len(values) for values in trajectories.values()])
            if trajectories
            else 0
        )
        self.ids = list(trajectories)
        self.q = q[:count]
        self.states = (
            np.stack([values[:count] for values in trajectories.values()], axis=1)
            if count
            else np.empty((0, len(self.ids), 6))
        )
        if count != len(q) or any(
            len(values) != count for values in trajectories.values()
        ):
            self.notes.append(
                f"Views use the {count} state samples shared by the saved anomaly and trajectory histories."
            )
        phases = list(
            result.sample_phase_history or self.metadata.get("sample_phase_history", [])
        )
        self.phases = (phases + ["unknown"] * count)[:count]
        self.orientation = self._target_history(result.target_attitude_history, count)
        self.rotations = (
            None
            if self.orientation is None
            else np.stack(
                [tait_bryan_to_rotation_matrix(value) for value in self.orientation]
            )
        )
        kinematics = self.metadata.get("target_kinematics", {})
        if isinstance(kinematics, Mapping) and kinematics:
            recorded_anomaly = recorded_array(kinematics.get("anomaly", []))
            rotations = recorded_array(kinematics.get("rotations", []))
            aligned = (
                recorded_anomaly.ndim == 1
                and len(recorded_anomaly) >= count
                and np.array_equal(recorded_anomaly[:count], self.q)
            )
            proper = (
                recorded_anomaly.ndim == 1
                and rotations.shape == (len(recorded_anomaly), 3, 3)
                and np.all(np.isfinite(rotations[:count]))
                and np.allclose(
                    rotations[:count].transpose(0, 2, 1) @ rotations[:count],
                    np.eye(3),
                    atol=1e-8,
                )
                and np.allclose(np.linalg.det(rotations[:count]), 1.0, atol=1e-8)
            )
            if aligned and proper:
                self.rotations = rotations[:count]
            else:
                self.notes.append(
                    "Stored target kinematics are invalid or unaligned; only usable saved Euler geometry is shown."
                )
        if self.rotations is None and count:
            self.notes.append(
                "Saved target orientation is unavailable; views omit the rotating target and docking geometry."
            )
        self.goals_body = {}
        for identifier in self.ids:
            value = recorded_array(
                (result.docking_points or {}).get(identifier, [])
            ).reshape(-1)
            if value.shape == (3,) and np.all(np.isfinite(value)):
                self.goals_body[identifier] = value
        self.position_error = None
        if (
            count
            and self.rotations is not None
            and len(self.goals_body) == len(self.ids)
        ):
            goals = np.stack([self.goals_body[identifier] for identifier in self.ids])
            positions = np.einsum("tij,cj->tci", self.rotations, goals)
            self.position_error = np.linalg.norm(
                self.states[:, :, :3] - positions, axis=2
            )

    @staticmethod
    def _target_history(history, count) -> np.ndarray | None:
        """Return the first ``count`` target orientations (rad), or None.

        Inputs:
            history: recorded per-sample rows of three angles.
            count: number of samples of the views.
        Outputs:
            A (count, 3) array; None when there is no sample or the recorded rows are
            too few, malformed or nonfinite.
        """
        values = recorded_array(history)
        if (
            count
            and values.ndim == 2
            and values.shape[1] == 3
            and len(values) >= count
            and np.all(np.isfinite(values[:count]))
        ):
            return values[:count]
        return None

    def matched_tube(self, identifier: str):
        """Return this chaser's aligned nominal center and component tube bounds."""
        entry = (self.result.tube_diagnostics or {}).get(identifier, {})
        if not isinstance(entry, Mapping):
            return None
        center, omega = (
            recorded_array(entry.get(key, [])) for key in ("nominal_center", "omega")
        )
        count = len(self.q)
        valid = (
            count > 0
            and center.ndim == 2
            and omega.ndim == 2
            and center.shape[1] >= 3
            and omega.shape[1] >= 3
        )
        if not valid or len(center) < count or len(omega) < count:
            return None
        center, omega = center[:count, :3], omega[:count, :3]
        if (
            not np.all(np.isfinite(center))
            or not np.all(np.isfinite(omega))
            or np.any(omega < 0)
        ):
            return None
        return center, omega
