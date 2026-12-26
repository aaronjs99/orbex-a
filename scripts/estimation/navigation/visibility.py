"""visibility.py: Line-of-sight and field-of-view gating of the target-observing packets.

A chaser obtains range and bearing only when enough declared fiducial points on the
target are in view. A fiducial is in view when the straight segment from the
chaser to it misses every target component, dilated by its geometry
uncertainty, and when it lies inside the camera cone. The cone is centred on the
line to the target centre of mass, or on the axis along which the chaser docks. The
second is a camera fixed to a bus that holds its mounting attitude. The fleet shares one target pose measurement; it is available
while at least one chaser sees the target. The gate decides visibility from truth;
the filter only sees the resulting gaps.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np
from orbexa.models.geometry.composite import SpacecraftGeometry


@dataclass(frozen=True)
class VisibilityOptions:
    """Declared visibility model of the target-observing sensor.

    Inputs: ``minimum_visible_fiducials`` is the number of fiducials that must
    be in view; ``field_of_view_half_angle_rad`` is the cone half-angle, or None
    for no cone; ``surface_offset_m`` (m) lifts each fiducial off its dilated
    surface along the patch normal so its own component does not hide it;
    ``boresight`` is the cone axis, ``target-center`` or ``docking-axis``. Raises
    ValueError for a count below one, an angle outside (0, pi], a non-positive
    offset, another boresight or a docking-axis boresight without a cone.
    """

    minimum_visible_fiducials: int = 1
    field_of_view_half_angle_rad: float | None = None
    surface_offset_m: float = 0.01
    boresight: str = "target-center"

    def __post_init__(self):
        """Validate the declaration."""
        if (
            type(self.minimum_visible_fiducials) is not int
            or self.minimum_visible_fiducials < 1
        ):
            raise ValueError("Visibility needs a positive integer fiducial count")
        angle = self.field_of_view_half_angle_rad
        if angle is not None and not 0 < float(angle) <= math.pi:
            raise ValueError("Field-of-view half-angle must lie in (0, pi]")
        if not math.isfinite(self.surface_offset_m) or self.surface_offset_m <= 0:
            raise ValueError("Fiducial surface offset must be finite and positive")
        if self.boresight not in ("target-center", "docking-axis"):
            raise ValueError("Boresight must be target-center or docking-axis")
        if self.boresight == "docking-axis" and angle is None:
            raise ValueError("A docking-axis boresight needs a field of view")

    def as_dict(self) -> dict:
        """Return the declaration as a JSON-compatible dictionary.

        The default boresight is omitted, so older declarations keep their identity.
        """
        result = asdict(self)
        if self.boresight == "target-center":
            result.pop("boresight")
        return result


@dataclass(frozen=True)
class VisibilityRecord:
    """Outcome of one visibility decision.

    ``visible`` is the gate decision; ``in_view`` lists the fiducial ids in
    view; ``occluded`` and ``outside_cone`` count the fiducials lost to each
    cause, with occlusion checked first.
    """

    visible: bool
    in_view: tuple
    occluded: int
    outside_cone: int


class VisibilityGate:
    """Decide whether a chaser can observe the target from a relative position.

    Inputs: ``geometry`` supplies the component boxes and the attachment
    patches, whose points are the fiducials; ``options`` is a
    ``VisibilityOptions``; ``docking_normals`` maps each chaser id to the outward
    normal of its pad in the target body frame, and is used only by the
    docking-axis boresight. Raises TypeError for another geometry type and
    ValueError when the geometry has fewer patches than the required count.
    """

    def __init__(self, geometry, options, docking_normals):
        """Precompute the dilated boxes and the lifted fiducial points."""
        if not isinstance(geometry, SpacecraftGeometry):
            raise TypeError("Visibility requires an explicit SpacecraftGeometry")
        self.options = options
        self.docking_axes = {
            key: -np.asarray(normal, dtype=float) / np.linalg.norm(normal)
            for key, normal in docking_normals.items()
        }
        if len(geometry.attachment_patches) < self.options.minimum_visible_fiducials:
            raise ValueError("Geometry declares fewer fiducials than visibility needs")
        self.boxes = tuple(
            (
                np.asarray(component.rotation_component_to_body, dtype=float),
                np.asarray(component.center_m, dtype=float),
                np.asarray(component.half_extents_m, dtype=float)
                + float(component.uncertainty_m),
            )
            for component in geometry.components
        )
        self.fiducials = tuple(
            (
                patch.id,
                np.asarray(patch.point_body_m, dtype=float)
                + (
                    self.options.surface_offset_m
                    + float(geometry.component(patch.component_id).uncertainty_m)
                )
                * np.asarray(patch.normal_body, dtype=float),
            )
            for patch in geometry.attachment_patches
        )

    @staticmethod
    def segment_hits_box(start, end, box) -> bool:
        """Return True when the closed segment meets the oriented box.

        Inputs: ``start`` and ``end`` are body-frame points (m); ``box`` is
        ``(rotation_component_to_body, center_m, half_extents_m)``. Uses the
        slab test in the box frame.
        """
        rotation, center, half = box
        origin = rotation.T @ (start - center)
        step = rotation.T @ (end - start)
        enter, leave = 0.0, 1.0
        for axis in range(3):
            if step[axis] == 0.0:
                if abs(origin[axis]) > half[axis]:
                    return False
                continue
            first = (-half[axis] - origin[axis]) / step[axis]
            second = (half[axis] - origin[axis]) / step[axis]
            enter = max(enter, min(first, second))
            leave = min(leave, max(first, second))
            if enter > leave:
                return False
        return True

    def clear_between(self, first_m, second_m, target_rotation) -> bool:
        """Return True when no component of the target hides one chaser from another.

        Inputs: ``first_m`` and ``second_m`` are chaser positions relative to the target
        centre of mass in the reference-orbit frame (m); ``target_rotation`` is the 3x3
        rotation from the body to that frame. Other chasers are not obstacles.
        """
        rotation = np.asarray(target_rotation, dtype=float)
        start, end = (
            rotation.T @ np.asarray(point, dtype=float) for point in (first_m, second_m)
        )
        return not any(self.segment_hits_box(start, end, box) for box in self.boxes)

    def __call__(self, agent, relative_position_m, target_rotation) -> VisibilityRecord:
        """Return the visibility record of one chaser.

        Inputs: ``agent`` is the chaser id; ``relative_position_m`` is the chaser position relative to the
        target centre of mass in the reference-orbit frame (m); ``target_rotation``
        is the 3x3 rotation from the body to that frame. Raises ValueError for a non-finite or wrongly
        shaped input.
        """
        position = np.asarray(relative_position_m, dtype=float)
        rotation = np.asarray(target_rotation, dtype=float)
        if (
            position.shape != (3,)
            or rotation.shape != (3, 3)
            or not np.all(np.isfinite(position))
            or not np.all(np.isfinite(rotation))
        ):
            raise ValueError("Visibility needs a finite position and rotation")
        chaser = rotation.T @ position
        axis = (
            self.docking_axes[agent]
            if self.options.boresight == "docking-axis"
            else -chaser
        )
        reach = float(np.linalg.norm(axis))
        angle = self.options.field_of_view_half_angle_rad
        cosine = None if angle is None else math.cos(float(angle))
        in_view, occluded, outside = [], 0, 0
        for identifier, point in self.fiducials:
            if any(self.segment_hits_box(chaser, point, box) for box in self.boxes):
                occluded += 1
                continue
            sight = point - chaser
            length = float(np.linalg.norm(sight))
            if (
                cosine is not None
                and reach > 0.0
                and length > 0.0
                and float(sight @ axis) < cosine * length * reach
            ):
                outside += 1
                continue
            in_view.append(identifier)
        return VisibilityRecord(
            len(in_view) >= self.options.minimum_visible_fiducials,
            tuple(in_view),
            occluded,
            outside,
        )


class OutageLedger:
    """Accumulate visibility outages of each chaser and of the shared target pose."""

    def __init__(self):
        """Start with no outages and no open outage."""
        self.closed, self.open = {}, {}

    def record(self, agent, time_s, visible) -> None:
        """Record one decision at ``time_s`` (s) for ``agent`` or ``target_pose``.

        A hidden sample opens an outage if none is open; a visible sample
        closes the open one with ``[first hidden time, this time]``.
        """
        key = str(agent)
        if not visible:
            self.open.setdefault(key, float(time_s))
        elif key in self.open:
            self.closed.setdefault(key, []).append((self.open.pop(key), float(time_s)))

    def as_dict(self) -> dict:
        """Return closed outage intervals and open outage start times, in s."""
        return {
            "closed_s": {
                key: list(map(list, value)) for key, value in self.closed.items()
            },
            "open_since_s": dict(self.open),
        }
