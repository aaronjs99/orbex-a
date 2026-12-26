"""limits.py: Limits that let a stored plan follow the planned paths of the fleet.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PathLimits:
    """Room between the planned paths and the acceleration that a law can track.

    Two tubes with the half-width ``half_width_m`` per axis must stay ``distance_m``
    apart. ``stations`` maps each chaser to its docking point in the target's body frame
    (m). ``acceleration_m_per_rad2`` limits each axis of a path.
    """

    distance_m: float
    half_width_m: float
    stations: Mapping[str, np.ndarray]
    acceleration_m_per_rad2: tuple[float, float, float]
    slack_m: float = 0.01

    def input_bounds(self, bounds):
        """Return the input bounds (m/rad^2) without the values that no law can track.

        The nominal input of the optimizer is almost the acceleration of the path: near
        the target the free motion adds less than one percent of the limit.
        """
        return [
            {
                "lower": max(float(bound["lower"]), -limit),
                "upper": min(float(bound["upper"]), limit),
            }
            for bound, limit in zip(bounds, self.acceleration_m_per_rad2, strict=True)
        ]

    def half_spaces(self, paths, key):
        """Return the half-spaces that keep one chaser on its side of every peer.

        Inputs: ``paths`` maps each chaser to its expected positions, one row per node
        (m), and ``key`` names the chaser. Outputs: one pair (normals, offsets) per
        peer; the chaser has room at a node when ``normal @ position >= offset`` (m).
        """
        return [self._half_space(paths, key, other) for other in paths if other != key]

    def _half_space(self, paths, key, other):
        """Return the normals and offsets against one peer.

        The peer gets the opposite normals and the same middle. When both chasers stay
        in their half-spaces, the boxes of the half-width around them are at least
        ``distance_m`` apart, wherever each is planned to be. The distance asked for is
        never larger than the one between the expected positions or, less ``slack_m``,
        between the docking points.
        """
        own, peer = (np.asarray(paths[name], dtype=float) for name in (key, other))
        apart = own - peer
        gap = np.sign(apart) * np.maximum(np.abs(apart) - 2 * self.half_width_m, 0.0)
        overlap = np.linalg.norm(gap, axis=1) == 0
        gap[overlap] = apart[overlap]
        normals = gap / np.linalg.norm(gap, axis=1, keepdims=True)
        docked = np.linalg.norm(self.stations[key] - self.stations[other])
        needed = np.minimum(
            self.distance_m + 2 * self.half_width_m * np.abs(normals).sum(axis=1),
            np.maximum(np.sum(normals * apart, axis=1), docked - self.slack_m),
        )
        return normals, (np.sum(normals * (own + peer), axis=1) + needed) / 2
