"""geometry.py: Complete occupied geometry from declared target pose enclosures.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
from fractions import Fraction
from math import isqrt
from typing import Any

import numpy as np
from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _Arithmetic,
    _exact,
    _over_common_denominator,
)
from orbexa.control.fallback.geometry import OccupiedGeometryBounds, OccupiedProjection
from orbexa.control.fallback.refuge import _identity, _scope, fingerprint
from orbexa.proofs.rotation import all_rotation_component_bounds

_AXES = tuple(tuple(Fraction(int(i == j)) for j in range(3)) for i in range(3))


@dataclass(frozen=True)
class TargetPoseEnclosure:
    """Whole-window enclosure of the target rotation and center in one frame.

    rotation_entries holds nine row-major rotation entries and center the three center
    coordinates (m), both as boxes valid over [start, end]. At every time the physical
    rotation is at most error_angle (rad) away from a rotation in the box. The remaining
    fields identify the geometry, target model, frame, clock and proof, and list the
    assumptions.
    """

    start: Any
    end: Any
    rotation_entries: IntervalBox
    center: IntervalBox
    geometry_id: str
    target_model_id: str
    frame: str
    clock_id: str
    proof_reference: str
    assumptions: tuple[str, ...]
    error_angle: Any = 0

    def __post_init__(self):
        """Convert the scope to exact values and validate the enclosure.

        Raises ValueError unless the rotation box has dimension 9, the center box
        dimension 3, the error angle is not negative, every identity is valid and
        nonblank assumptions are given.
        """
        start, end = _scope(self.start, self.end)
        object.__setattr__(self, "start", start)
        object.__setattr__(self, "end", end)
        if self.rotation_entries.dimension != 9 or self.center.dimension != 3:
            raise ValueError(
                "Pose bounds require complete 3 by 3 rotation and 3-center enclosures"
            )
        object.__setattr__(self, "error_angle", _exact(self.error_angle))
        if self.error_angle < 0:
            raise ValueError("The error angle of a pose must not be negative")
        for name in (
            "geometry_id",
            "target_model_id",
            "frame",
            "clock_id",
            "proof_reference",
        ):
            _identity(getattr(self, name), name)
        if not self.assumptions or any(
            not isinstance(item, str) or not item.strip() for item in self.assumptions
        ):
            raise ValueError("Whole-window pose assumptions are required")
        object.__setattr__(self, "assumptions", tuple(self.assumptions))


class AnyProperTargetPose:
    """Analytical all-attitude enclosure, useful for separated far-field refuges.

    Every entry of a proper rotation lies in [-1,1]. This exact but conservative
    bound covers arbitrary target tumbling; no sampled pose/rate is consulted.
    Target-centered coordinates place the actual target COM at zero by definition.
    """

    def __init__(self, *, geometry_id, target_model_id, frame, clock_id):
        """Store the geometry, target model, frame and clock identities."""
        self.geometry_id, self.target_model_id = geometry_id, target_model_id
        self.frame, self.clock_id = frame, clock_id

    def __call__(self, start, end):
        """Return a TargetPoseEnclosure with every rotation entry in [-1, 1].

        The center is fixed at the origin, and the result does not depend on the window.
        """
        return TargetPoseEnclosure(
            start,
            end,
            IntervalBox((-1,) * 9, (1,) * 9),
            IntervalBox.point((0, 0, 0)),
            self.geometry_id,
            self.target_model_id,
            self.frame,
            self.clock_id,
            "analytic-all-proper-rotation-entry-bounds",
            (
                "Actual target attitude remains a proper rotation",
                "Actual target-centered reference coordinates place its COM at zero",
            ),
        )


class _ComponentVertices:
    """Exact component vertices as integers, split into positive and negative parts.

    Each vertex is held as max(v, 0) and max(-v, 0) over one common denominator, so
    the image of an interval row needs two integer products per coordinate. The squared
    length of each vertex follows its parts.
    """

    def __init__(self, component):
        """Store the component id, rotation and split vertices of one component."""
        self.id = component.id
        self.rotation = tuple(
            tuple(map(_exact, row)) for row in component.rotation_component_to_body
        )
        values, self.denominator = _over_common_denominator(
            [value for vertex in component.vertices_body_m for value in vertex]
        )
        self.vertices = tuple(
            tuple(max(value, 0) for value in values[i : i + 3])
            + tuple(max(-value, 0) for value in values[i : i + 3])
            + (sum(value * value for value in values[i : i + 3]),)
            for i in range(0, len(values), 3)
        )

    def image(self, lower, upper, square, angle):
        """Return bounds of the row-vertex products for a rotation near the nominal one.

        The product of a direction n and a turned vertex R v is |n| |v| times the cosine
        c of an angle. This angle changes by at most ``angle`` (rad, a), so the cosine
        changes by at most a sqrt(1 - c^2) + a^2 / 2.
        Inputs: three integer lower and upper bounds of the nominal row n^T N, and
        ``square``, the integer |n|^2 over the squared denominator of the row. Outputs:
        two integers over the row's denominator times this component's denominator,
        rounded outward.
        """
        (a, b, c), (d, e, f) = lower, upper
        part, whole = angle.numerator, angle.denominator
        lowest, highest = [], []
        for x, y, z, u, v, w, length in self.vertices:
            low = a * x + b * y + c * z - d * u - e * v - f * w
            high = d * x + e * y + f * z - a * u - b * v - c * w
            if part:
                size, least = square * length, max(low, -high, 0)
                lateral = isqrt(max(size - least * least, 0)) + 1
                change = part * lateral // whole + 1
                change += part * part * (isqrt(size) + 1) // (2 * whole * whole) + 1
                low, high = low - change, high + change
            lowest.append(low)
            highest.append(high)
        return min(lowest), max(highest)


class _PoseRow:
    """Range of n^T (C + R v) for one direction n over a pose box and its error angle."""

    def __init__(self, center, lower, upper, denominator, square, angle):
        """Store the exact center range (m) and the integer range of the nominal n^T R.

        ``square`` is the integer |n|^2 over the squared denominator and ``angle`` the
        error angle of the pose (rad).
        """
        self.center, self.lower, self.upper = center, lower, upper
        self.denominator, self.square, self.angle = denominator, square, angle

    def bounds(self, component):
        """Return a lower and an upper bound over a component's vertices (m)."""
        low, high = component.image(self.lower, self.upper, self.square, self.angle)
        scale = self.denominator * component.denominator
        return self.center[0] + Fraction(low, scale), self.center[1] + Fraction(
            high, scale
        )


class _PoseRows:
    """Rows n^T R(q) of one pose box, with the rotation entries as integers."""

    def __init__(self, rotation, center, angle):
        """Store the pose box, its error angle (rad) and its three axis rows."""
        self.center, self.angle = center, angle
        values, self.denominator = _over_common_denominator(
            rotation.lower + rotation.upper
        )
        self.lower, self.upper = values[:9], values[9:]
        self.axes = tuple(
            _PoseRow(
                (center.lower[i], center.upper[i]),
                self.lower[3 * i : 3 * i + 3],
                self.upper[3 * i : 3 * i + 3],
                self.denominator,
                self.denominator**2,
                angle,
            )
            for i in range(3)
        )

    def supports(self, component_rotation):
        """Return the component's face directions at the middle pose, and their rows.

        A direction that repeats an earlier one, equals an axis or is zero is left out.
        """
        scaled, scale = _over_common_denominator(sum(component_rotation, ()))
        middle = [a + b for a, b in zip(self.lower, self.upper)]
        directions = {}
        for j in range(3):
            row = tuple(
                sum(middle[3 * i + k] * scaled[3 * k + j] for k in range(3))
                for i in range(3)
            )
            direction = tuple(
                Fraction(value, 2 * self.denominator * scale) for value in row
            )
            if any(row) and direction not in _AXES:
                directions.setdefault(direction, row)
        return tuple(
            (direction, self._row(direction, row, 2 * self.denominator * scale))
            for direction, row in directions.items()
        )

    def toward(self, component, point):
        """Return the direction from a component to a point (m), and its row, or None.

        The direction comes from the closest point of the component at the middle pose,
        in steps of 1/1024 of a unit vector. The row is exact for the rounded direction.
        """
        rotation = np.array(
            [a + b for a, b in zip(self.lower, self.upper)], dtype=float
        ).reshape(3, 3) / (2 * float(self.denominator))
        center = [
            float(a + b) / 2 for a, b in zip(self.center.lower, self.center.upper)
        ]
        body = rotation.T @ (np.asarray(point) - center)
        apart = rotation @ (body - component.closest_point(body))
        distance = np.linalg.norm(apart)
        if distance == 0:
            return None
        values = [round(1024 * value / distance) for value in apart]
        direction = tuple(Fraction(value, 1024) for value in values)
        return direction, self._row(direction, values, 1024)

    def _row(self, direction, values, scale):
        """Return the _PoseRow of one direction given as integers over scale."""
        lower, upper = [], []
        for j in range(3):
            products = [
                sorted((d * self.lower[3 * i + j], d * self.upper[3 * i + j]))
                for i, d in enumerate(values)
            ]
            lower.append(sum(low for low, _ in products))
            upper.append(sum(high for _, high in products))
        products = [
            sorted((d * low, d * high))
            for d, low, high in zip(direction, self.center.lower, self.center.upper)
        ]
        return _PoseRow(
            (sum(low for low, _ in products), sum(high for _, high in products)),
            lower,
            upper,
            self.denominator * scale,
            sum(value * value for value in values) * self.denominator**2,
            self.angle,
        )


class CompositeOccupiedBoundsProvider:
    """Transform every exact expanded component vertex by a proved pose box."""

    def __init__(self, geometry, pose_provider):
        """Store the geometry and pose provider and an empty last-pose result."""
        self.geometry, self.pose_provider = geometry, pose_provider
        self._pose, self._rows, self._occupied = None, None, None
        self._vertices = tuple(map(_ComponentVertices, geometry.components))

    def __call__(self, start, end):
        """Return occupied-geometry bounds over [start, end] from the pose enclosure.

        The pose provider must return a TargetPoseEnclosure covering the window for the
        same geometry. The component boxes and projections of the last pose boxes are
        reused while those boxes stay equal. The proof reference is derived from the
        fingerprint of the pose, and its assumptions are extended with the
        vertex-enclosure statements. Raises ValueError if the pose does not cover the
        window or belongs to another geometry.
        """
        pose = self._enclose(start, end)
        components, projections = self._occupied
        return OccupiedGeometryBounds(
            start,
            end,
            components,
            pose.geometry_id,
            pose.target_model_id,
            pose.frame,
            pose.clock_id,
            "exact-expanded-vertices-pose-product:" + fingerprint(pose),
            pose.assumptions
            + (
                "Every declared solid component is enclosed by its exact uncertainty-expanded vertices",
                "Fixed nonzero support directions enclose n^T R(q) of every expanded vertex",
            ),
            support_projections=projections,
        )

    def toward(self, component_id, point, start, end):
        """Return the projection of a component on the line from it to a point, or None.

        Inputs: ``point`` in the frame of the pose (m). Outputs: an OccupiedProjection
        that holds over [start, end], or None if the point lies inside the component.
        Raises ValueError as a call does.
        """
        self._enclose(start, end)
        found = self._rows.toward(self.geometry.component(component_id), point)
        if found is None:
            return None
        direction, row = found
        vertices = next(item for item in self._vertices if item.id == component_id)
        return OccupiedProjection(
            component_id, direction, IntervalBox(*zip(row.bounds(vertices)))
        )

    def _enclose(self, start, end):
        """Return the pose enclosure of a window and keep its rows and its geometry."""
        pose = self.pose_provider(start, end)
        if (
            not isinstance(pose, TargetPoseEnclosure)
            or pose.start > start
            or pose.end < end
            or pose.geometry_id != self.geometry.fingerprint
        ):
            raise ValueError(
                "Complete same-geometry whole-window pose enclosure is required"
            )
        boxes = pose.rotation_entries, pose.center, pose.error_angle
        if boxes != self._pose:
            self._pose, self._rows = boxes, _PoseRows(*boxes)
            self._occupied = self._transform(self._rows)
        return pose

    def _transform(self, rows):
        """Return the component boxes and support projections for one pose box.

        Each component's uncertainty-expanded vertices are transformed by the
        rotation-entry and center boxes into an enclosing box, and fixed direction
        projections are enclosed the same way. With an AnyProperTargetPose,
        all_rotation_component_bounds is used instead.

        Inputs: the _PoseRows of the pose box. Outputs: a tuple of (component id,
        IntervalBox) pairs and a tuple of OccupiedProjection.
        """
        if type(self.pose_provider) is AnyProperTargetPose:
            return self._any_rotation(rows.center)
        components, projections, supports = [], [], {}
        for component in self._vertices:
            box = IntervalBox(*zip(*(row.bounds(component) for row in rows.axes)))
            components.append((component.id, box))
            projections.extend(
                OccupiedProjection(
                    component.id, axis, IntervalBox((box.lower[i],), (box.upper[i],))
                )
                for i, axis in enumerate(_AXES)
            )
            # Fixed exact directions need not be exact unit normals. Query-local
            # projected OBB axes are useful candidates; validity comes entirely
            # from enclosing n^T R(q) vertices, not from the direction's name.
            if component.rotation not in supports:
                supports[component.rotation] = rows.supports(component.rotation)
            projections.extend(
                OccupiedProjection(
                    component.id, direction, IntervalBox(*zip(row.bounds(component)))
                )
                for direction, row in supports[component.rotation]
            )
        return tuple(components), tuple(projections)

    def _any_rotation(self, center):
        """Return boxes and projections that hold for every proper target rotation.

        Input: center (m). Outputs: as for _transform.
        """
        components, projections = [], []
        for component in self.geometry.components:
            box, supports = all_rotation_component_bounds(
                component.vertices_body_m, center
            )
            components.append((component.id, box))
            projections.extend(
                OccupiedProjection(component.id, direction, projected)
                for direction, projected in supports
            )
        return tuple(components), tuple(projections)


class AttitudePoseBoundsProvider:
    """Return target pose enclosures from proved attitude flows.

    ``attitude_provider(start, end)`` returns an AttitudeFlowCertificate that covers the
    requested window. The rotation bounds are its nominal motion, and the pose keeps its
    proved error angle.
    """

    def __init__(
        self,
        attitude_provider,
        *,
        geometry_id,
        target_model_id,
        frame,
        clock_id,
        precision_bits=128,
    ):
        """Store the provider, the identities and an empty cache of recent windows.

        Raises ValueError when precision_bits is below 64.
        """
        if precision_bits < 64:
            raise ValueError("Pose bounds require at least 64 bits of Arb precision")
        self.attitude_provider, self.precision_bits = attitude_provider, precision_bits
        self.geometry_id, self.target_model_id = geometry_id, target_model_id
        self.frame, self.clock_id = frame, clock_id
        self._poses = OrderedDict()

    def __call__(self, start, end):
        """Return a TargetPoseEnclosure over [start, end] with the center at the origin.

        Raises ValueError unless the flow is proved, belongs to the target model, clock
        and frame of this provider and covers the window (rad).
        """
        import flint
        from orbexa.proofs.attitude import AttitudeFlowCertificate

        value = self.attitude_provider(start, end)
        if (
            not isinstance(value, AttitudeFlowCertificate)
            or not value.proven
            or value.context["target_model_fingerprint"] != self.target_model_id
            or value.context["clock_fingerprint"] != self.clock_id
            or value.context["frame"] != self.frame
        ):
            raise ValueError("A same-model/clock proved attitude flow is required")
        key = value.fingerprint, start, end
        if key in self._poses:
            self._poses.move_to_end(key)
            return self._poses[key]
        with _ARB_LOCK, flint.ctx.workprec(self.precision_bits):
            rotation, angle = value.nominal_box(start, end, _Arithmetic(flint))
        result = self._poses[key] = TargetPoseEnclosure(
            start,
            end,
            rotation,
            IntervalBox.point((0, 0, 0)),
            self.geometry_id,
            self.target_model_id,
            self.frame,
            self.clock_id,
            "nominal-rotation-and-error-angle:" + value.fingerprint,
            (
                "The physical attitude stays a proper rotation within the proved angle of the nominal attitude",
                "The angle between a direction and a turned vertex changes by at most this angle",
                "Actual target-centered reference coordinates place its COM at zero",
            ),
            angle,
        )
        while len(self._poses) > 4096:
            self._poses.popitem(last=False)
        return result
