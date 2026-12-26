"""limits.py: Limits that let a stored plan follow the planned paths of the fleet.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np
from orbexa.models.geometry.composite import SpacecraftGeometry


@dataclass(frozen=True)
class PathLimits:
    """Room around the planned paths and the acceleration that a law can track.

    Two tubes with the half-width ``half_width_m`` per axis must stay ``distance_m``
    apart, and each one ``target_distance_m`` from every component of ``geometry``.
    ``stations`` maps each chaser to its docking point in the target's body frame (m).
    ``acceleration_m_per_rad2`` limits each axis of a path.
    """

    distance_m: float
    target_distance_m: float
    half_width_m: float
    geometry: SpacecraftGeometry
    stations: Mapping[str, np.ndarray]
    acceleration_m_per_rad2: tuple[float, float, float]
    slack_m: float = 0.005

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

    def half_spaces(self, paths, key, rotations, rotation_errors):
        """Return the half-spaces that keep one chaser clear of its peers and the target.

        Inputs: ``paths`` maps each chaser to its expected positions, one row per node
        (m), and ``key`` names the chaser. ``rotations`` are the body-to-reference
        rotations of the target at the nodes and ``rotation_errors`` their bounds
        (operator norm). Outputs: one pair (normals, offsets) per peer and per component
        of the target; the chaser has room at a node when
        ``normal @ position >= offset`` (m).
        """
        path, turns = np.asarray(paths[key], dtype=float), np.asarray(rotations)
        return [
            self._peer(paths, key, other, turns) for other in paths if other != key
        ] + [
            self._component(component, path, turns, np.asarray(rotation_errors))
            for component in self.geometry.components
        ]

    def _component(self, component, path, rotations, rotation_errors):
        """Return the normals and offsets against one component of the target.

        A normal points from the nearest point of the component to the expected position.
        The component lies behind the plane through this point. The distance asked for is
        never larger than the expected one.
        """
        nearest = [
            rotation @ component.closest_point(rotation.T @ point)
            for rotation, point in zip(rotations, path, strict=True)
        ]
        apart = path - nearest
        distance = np.linalg.norm(apart, axis=1)
        normals = apart / np.maximum(distance, np.finfo(float).tiny)[:, None]
        extent = max(
            np.linalg.norm(np.array(vertex, dtype=float))
            for vertex in component.vertices_body_m
        )
        needed = (
            self.target_distance_m
            + self.half_width_m * np.abs(normals).sum(axis=1)
            + rotation_errors * extent
        )
        return normals, np.sum(normals * nearest, axis=1) + np.minimum(needed, distance)

    def _peer(self, paths, key, other, rotations):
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
        docked = rotations @ (self.stations[key] - self.stations[other])
        needed = np.minimum(
            self.distance_m + 2 * self.half_width_m * np.abs(normals).sum(axis=1),
            np.maximum(
                np.sum(normals * apart, axis=1),
                np.sum(normals * docked, axis=1) - self.slack_m,
            ),
        )
        return normals, (np.sum(normals * (own + peer), axis=1) + needed) / 2
