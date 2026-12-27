"""routes.py: Fallback routes proposed for one initial fleet state.

A route family lists its feedback laws and yields batches of routes in the order in
which a search tries them. Order and sampled values only choose what is proved first.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from fractions import Fraction
from functools import cached_property
from math import sqrt

import numpy as np
from orbexa.mission.safety.braking import coordinated_braking, eased_braking
from orbexa.mission.safety.limits import PathLimits
from orbexa.mission.safety.path import RouteDeparture
from orbexa.mission.safety.reference import (
    C2RefugeReference,
    retreat_pieces,
    sample_anomalies,
    sample_pieces,
)
from orbexa.mission.safety.tracking import (
    CLOSEST,
    FAR_MEDIUM,
    FAR_WIDE,
    NEAR_SHAPES,
    START_WIDENINGS,
    FleetLaws,
    TrackingLaw,
    TrackingShape,
    sensing_budget,
)
from orbexa.mission.safety.turning import TargetTurning, turning_pieces


@dataclass(frozen=True)
class FleetRoute:
    """Reference routes of the complete fleet with common piece boundaries.

    ``pieces`` maps each chaser to its pieces in the frame ``frame_id`` on the clock
    ``clock_id``. ``departure`` states where the retreat starts and ``label`` how it is
    flown.
    """

    label: str
    departure: RouteDeparture
    pieces: Mapping[str, tuple]
    frame_id: str
    clock_id: str

    @cached_property
    def references(self):
        """Return the exact route of each chaser, built when a proof first needs it."""
        return {
            key: C2RefugeReference(rows, frame=self.frame_id, clock_id=self.clock_id)
            for key, rows in self.pieces.items()
        }

    @property
    def end(self):
        """Return the anomaly at which the final hold ends (rad)."""
        return next(iter(self.pieces.values()))[-1].end

    @cached_property
    def _samples(self):
        """Return the sampled positions and accelerations, one row per chaser."""
        rows = [sample_pieces(pieces) for pieces in self.pieces.values()]
        return tuple(np.stack(values) for values in zip(*rows))

    @cached_property
    def peak_acceleration(self):
        """Return each chaser's largest sampled acceleration per axis (m/rad^2)."""
        return dict(zip(self.pieces, np.abs(self._samples[1]).max(axis=1)))

    @property
    def nearest_distance(self):
        """Return the smallest sampled distance to the target's center of mass (m)."""
        return float(np.linalg.norm(self._samples[0], axis=-1).min())

    @cached_property
    def anomalies(self):
        """Return the anomalies of the samples (rad)."""
        return sample_anomalies(next(iter(self.pieces.values())))

    def peer_distances(self, half_widths):
        """Return the distance between the closest two tubes at every sample (m).

        Inputs: ``half_widths`` maps each chaser to its tube half-widths per axis (m).
        The proof of a window covers its samples, so it cannot show a larger distance
        than the smallest of them.
        """
        first, second = np.triu_indices(len(self.pieces), k=1)
        apart = np.abs(self._samples[0][first] - self._samples[0][second])
        widths = np.array([half_widths[key] for key in self.pieces], dtype=float)
        gap = np.maximum(apart - (widths[first] + widths[second])[:, None], 0)
        return np.linalg.norm(gap, axis=-1).min(axis=0, initial=np.inf)

    def target_distances(self, geometry, turning, step=4):
        """Return the distance of each chaser to the target at every step-th sample (m).

        Inputs: the SpacecraftGeometry of the target and the TargetTurning that
        predicts its attitude. The distances are those to the components with their
        uncertainty.
        """
        # Two pieces share the anomaly at which they meet.
        anomalies, index = np.unique(self.anomalies[::step], return_inverse=True)
        body = np.einsum(
            "sji,csj->csi",
            turning.rotations(anomalies)[index],
            self._samples[0][:, ::step],
        )
        distance = np.full(body.shape[:2], np.inf)
        for part in geometry.components:
            local = (body - part.center_m) @ np.array(part.rotation_component_to_body)
            outside = np.maximum(np.abs(local) - part.half_extents_m, 0)
            apart = np.linalg.norm(outside, axis=-1) - part.uncertainty_m
            distance = np.minimum(distance, apart)
        return dict(zip(self.pieces, distance))

    def as_dict(self):
        """Return the exact route data that a record keeps."""
        boundaries = next(iter(self.references.values())).boundaries
        return {
            "label": self.label,
            "departure_node": self.departure.node,
            "departure_q": str(self.departure.start),
            "hold_start_q": str(boundaries[-2]),
            "end_q": str(boundaries[-1]),
            "reference_ids": {
                key: value.reference_id for key, value in self.references.items()
            },
        }


class RouteFamily:
    """Base of the route proposals for one initial fleet state.

    A subclass sets ``shapes``, the ``usual`` one among them, ``holding`` (length of the
    final hold) and ``windows`` (widest and narrowest proof window), both in base command
    holds, and defines ``maximum_hold`` (rad) and ``batches``. ``turning`` is the
    TargetTurning that predicts the attitude of a near target, or None.

    A planned path may use the share ``planned`` of the acceleration that a law can
    track, because the polynomials through its nodes exceed the planned value by up to 15
    percent. ``reserve_m`` is added to the distances of a planned path, because the proof
    of a window sees every pair and every component a little closer than it is.
    """

    planned = 0.85
    reserve_m = 0.01
    turning = None

    shapes: tuple
    usual: TrackingShape
    holding: int
    windows: tuple[int, int]
    maximum_hold: Fraction

    def __init__(self, setting, initial, path=None):
        """Store the setting, the FleetInitialSet and the PlannedFleetPath, if any."""
        self.setting, self.initial, self.path = setting, initial, path

    @cached_property
    def _start(self):
        """Return the factor and the scaled laws with which the routes start."""
        for factor in START_WIDENINGS:
            laws = tuple(self._law(shape, factor) for shape in self.shapes)
            if any(law.reference_acceleration_limit is not None for law in laws):
                break
        return factor, laws

    @property
    def laws(self):
        """Return the feedback law of every shape for this initial set.

        When the initial error is too large for every shape, all laws are scaled by the
        smallest of the ``START_WIDENINGS`` with which one of them has a margin.
        """
        return self._start[1]

    def _law(self, shape, factor):
        """Return the law of a shape for the initial error, ``factor`` times as wide."""
        widths, root = self.initial.half_widths, sqrt(factor)
        fitted = (
            *(float(width) / float(factor) for width in widths[:3]),
            *(float(width) / root for width in widths[3:]),
        )
        return TrackingLaw.from_shape(
            shape,
            setting=self.setting,
            sensing_error_abs=sensing_budget(shape, fitted),
            maximum_hold=self.maximum_hold,
        ).scaled(factor)

    def path_limits(self):
        """Return the PathLimits of the first law that can hold a resting reference.

        The law of the ``usual`` shape comes first. Without such a law there is no limit
        to give, and the outcome is None.
        """
        for law in sorted(self.laws, key=lambda law: law.label != self.usual.label):
            if law.reference_acceleration_limit is not None:
                return PathLimits(
                    float(self.setting.peer_distance_m) + self.reserve_m,
                    float(self.setting.target_distance_m) + self.reserve_m,
                    float(max(law.omega)),
                    self.setting.design.geometry,
                    {
                        key: np.asarray(member.docking_point_body, dtype=float)
                        for key, member in self.setting.assignments.items()
                    },
                    tuple(
                        self.planned * float(limit)
                        for limit in law.reference_acceleration_limit
                    ),
                )
        return None

    def departures(self):
        """Yield the retreat starts, the departure nodes of the planned path or now."""
        q, states = self.initial.exact_event_q, self.initial.centers
        for node in (0,) if self.path is None else self.path.departure_nodes:
            if node == 0:
                yield RouteDeparture(q, states)
            elif self.path.start + node * self.path.step > q:
                yield self.path.departure(q, states, node)

    def route(self, label, departure, pieces):
        """Return a FleetRoute, or None if it leaves the reference clock's domain.

        Inputs: ``pieces`` maps each chaser to its pieces after the departure; the
        path flown before it is added here.
        """
        route = FleetRoute(
            label,
            departure,
            {key: (*departure.path_pieces(key), *rows) for key, rows in pieces.items()},
            self.initial.frame_id,
            self.setting.clock.fingerprint,
        )
        return route if route.end <= self.setting.clock.q_domain[1] else None


class NearRoutes(RouteFamily):
    """Retreats along the docking normals for a fleet close to the target.

    Every chaser moves 1.5 or 3 meters outward in the target's body frame and all share
    one offset along the attachment patch. The fleet also fans out, which gives neighbors
    room when their direction lies diagonal to the axes of their tubes. A chaser that is
    still moving also gets the way that it needs to stop gradually, but stops above the
    others. Each one uses the narrowest tube that can follow its route. The chasers turn
    with the target meanwhile, because parts of a tumbling target sweep past a point
    near it that is fixed in space. They stop turning when they are clear.
    """

    shapes = NEAR_SHAPES
    usual = CLOSEST
    holding = 96
    windows = 48, 6
    durations = 480, 642, 800, 1024
    piece = 48
    stopping = 336
    outward_m = 1.5, 3.0
    offsets = (0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)
    spread = 0.1
    glide = 0.5
    standoff_m = 1.5

    def __init__(self, setting, initial, estimate, path=None):
        """Store the initial set and predict the turning from the current estimate."""
        super().__init__(setting, initial, path)
        self.turning = TargetTurning(setting, estimate)
        members = setting.assignments
        self.normals = {}
        for key, member in members.items():
            normal = np.asarray(member.docking_normal_body, dtype=float)
            self.normals[key] = normal / np.linalg.norm(normal)
        patch = setting.design.geometry.attachment_patch(
            next(iter(members.values())).attachment_patch_id
        )
        self.tangents = np.array([patch.tangent_u_body, patch.tangent_v_body], float)

    @property
    def maximum_hold(self):
        """Return the longest feedback hold near the target (rad)."""
        return self.setting.maximum_holds[1]

    def batches(self, laws):
        """Yield (FleetLaws, route) pairs, shorter retreats of each departure first.

        The longer way outward and then the additional durations come last. A second pass
        over the routes leaves out the narrowest law, and so on.
        """
        near, far = self.outward_m
        extra = self.setting.options.near_refuge_extra_holds
        for departure in self.departures():
            for outward, durations in (
                (near, self.durations),
                (far, self.durations),
                (near, extra),
            ):
                routes = [
                    route
                    for holds in durations
                    for route in self._retreats(departure, holds, outward)
                    if route is not None
                ]
                pairs = {}
                for first in range(len(laws)):
                    for route in routes:
                        chosen = FleetLaws.narrowest(
                            laws[first:], route.peak_acceleration
                        )
                        pairs.setdefault((chosen.label, route.label), (chosen, route))
                yield tuple(pairs.values())

    def _displacements(self, departure, point, coasting):
        """Return the displacement that depends on each chaser's own motion (m).

        It has two parts in body coordinates: ``spread`` times the distance to the mean
        position, without the component along the docking normal, and the velocity at
        the departure times ``coasting`` (rad). A chaser coasts inward no further than
        ``standoff_m`` above the lowest one. Inputs: ``point`` is the TurningPoint at
        the departure.
        """
        jets = {
            key: point.to_body(state[:3], state[3:], departure.acceleration(key))
            for key, state in departure.states.items()
        }
        middle, result = np.mean([jet[0] for jet in jets.values()], axis=0), {}
        for key, (place, velocity, _) in jets.items():
            away, normal = place - middle, self.normals[key]
            lowest = min(jet[0] @ normal for jet in jets.values())
            room = max(place @ normal - lowest - self.standoff_m, 0.0)
            inward = max(-(velocity @ normal), 1e-9)
            result[key] = (
                self.spread * (away - (away @ normal) * normal)
                + min(coasting, room / inward) * velocity
            )
        return result

    def _retreats(self, departure, holds, outward):
        """Yield the routes, one per offset, of one duration (base holds) and way (m)."""
        dense = self.setting.dense_hold
        turned = departure.start + holds * dense
        rest = turned + self.stopping * dense
        anomalies = tuple(
            departure.start + count * dense
            for count in (*range(0, holds, self.piece), holds)
        )
        if rest + self.holding * dense > self.setting.clock.q_domain[1]:
            return
        points = self.turning.points(anomalies)
        extra = self._displacements(
            departure, points[0], self.glide * float(turned - departure.start)
        )
        for offset in self.offsets:
            shift, pieces = np.asarray(offset) @ self.tangents, {}
            for key, state in departure.states.items():
                turning, jet = turning_pieces(
                    anomalies,
                    points,
                    (state[:3], state[3:], departure.acceleration(key)),
                    outward * self.normals[key] + shift + extra[key],
                )
                pieces[key] = (
                    *turning,
                    *retreat_pieces(
                        turned,
                        rest,
                        rest + self.holding * dense,
                        jet,
                        jet[0] + float(rest - turned) / 2 * jet[1],
                    ),
                )
            yield self.route(
                f"turning retreat of {holds} holds, {outward:g} m outward, "
                f"tangent offset {offset}",
                departure,
                pieces,
            )


class FarRoutes(RouteFamily):
    """Braking routes for a fleet that is not yet close to the target.

    The first routes stop the velocity differences quickly and the shared velocity
    slowly. The others stop every chaser on its own. Each duration follows from a
    target acceleration and is a whole number of windows. A target acceleration above
    ``usable`` times the limit of the law is reduced to that value. On every route the
    chasers also move away from the middle of the fleet, by at most ``spread`` times
    their distance to it and at most ``spread_m``. This gives the tubes room to grow. The
    closest pair needs ``room_m`` for that, or more if the laws start scaled.
    """

    shapes = FAR_WIDE, FAR_MEDIUM
    usual = FAR_MEDIUM
    holding = 320
    windows = 64, 16
    transition = 64
    shortest = 1600
    shared_acceleration, relative_acceleration = 50000.0, 10000.0
    retimings = Fraction(1), Fraction(9, 10), Fraction(4, 5), Fraction(2, 3)
    independent = (
        (FAR_WIDE.label, 60000.0),
        (FAR_MEDIUM.label, 60000.0),
        (FAR_MEDIUM.label, 63000.0),
    )
    outward_m = 2.0
    spread, spread_m, room_m = Fraction(3, 2), 10.0, 4.5
    usable = 0.95

    @property
    def maximum_hold(self):
        """Return the longest feedback hold away from the target (rad)."""
        return self.setting.maximum_holds[0]

    def batches(self, laws):
        """Yield the (FleetLaws, route) pairs of one departure after the other."""
        laws = {law.label: law for law in laws}
        limits = {
            label: self.usable * float(min(law.reference_acceleration_limit))
            for label, law in laws.items()
            if min(law.reference_acceleration_limit) > 0
        }
        for departure in self.departures():
            routes = []
            if FAR_WIDE.label in limits:
                routes += [
                    (FAR_WIDE.label, route)
                    for route in self._coordinated(departure, limits[FAR_WIDE.label])
                ]
            routes += [
                (label, self._independent(departure, min(target, limits[label])))
                for label, target in self.independent
                if label in limits
            ]
            yield tuple(
                (FleetLaws.uniform(laws[label], route.pieces), route)
                for label, route in routes
                if route is not None
            )

    def _duration(self, speed, acceleration):
        """Return the braking duration (rad) of a cubic velocity decrease.

        Its peak acceleration is 3 v / T. The result is a whole number of windows.
        """
        window = self.transition * self.setting.dense_hold
        return -(-Fraction(3 * speed / acceleration) // window) * window

    def _spreading(self, positions):
        """Return the factor by which the chasers leave the middle of the fleet."""
        first, second = np.triu_indices(len(positions), 1)
        if not len(first):
            return self.spread
        closest = np.linalg.norm(positions[first] - positions[second], axis=1).min()
        farthest = np.linalg.norm(positions - positions.mean(axis=0), axis=1).max()
        missing = self.room_m * float(self._start[0]) / closest - 1
        useful = max(0.0, min(missing, self.spread_m / farthest))
        return min(self.spread, Fraction(useful))

    def _coordinated(self, departure, limit):
        """Yield the routes with separate shared and relative braking.

        Their target accelerations together stay below ``limit`` (m/rad^2).
        """
        dense = self.setting.dense_hold
        scale = min(
            1.0, limit / (self.shared_acceleration + self.relative_acceleration)
        )
        states = np.asarray(list(departure.states.values()), dtype=float)
        shared = states[:, 3:].mean(axis=0)
        spread = np.linalg.norm(states[:, 3:] - shared, axis=1).max()
        shortest = self.shortest * dense
        common = max(
            shortest,
            self._duration(np.linalg.norm(shared), scale * self.shared_acceleration),
        )
        relative = max(
            self.transition * dense,
            self._duration(spread, scale * self.relative_acceleration),
        )
        center = states[:, :3].mean(axis=0)
        distance = np.linalg.norm(center)
        if distance <= 1e-12:
            center, distance = states[0, :3], np.linalg.norm(states[0, :3])
        window, tried = self.transition * dense, set()
        for retiming in self.retimings:
            duration = max(shortest, -(-common * retiming // window) * window)
            if duration in tried:
                continue
            tried.add(duration)
            arguments = {
                "initial_states": departure.states,
                "common_duration": duration,
                "relative_duration": min(relative, duration),
                "holding_duration": self.holding * dense,
                "outward_displacement": self.outward_m * center / distance,
                "spread": self._spreading(states[:, :3]),
            }
            if departure.accelerations is None:
                pieces = coordinated_braking(start=departure.start, **arguments)
            else:
                pieces = eased_braking(
                    start=departure.start,
                    initial_accelerations=departure.accelerations,
                    transition_duration=window,
                    **arguments,
                )
            yield self.route(
                f"coordinated braking, duration scale {retiming}", departure, pieces
            )

    def _independent(self, departure, acceleration):
        """Return the route on which every chaser brakes on its own."""
        dense = self.setting.dense_hold
        states = {
            key: np.asarray(state, dtype=float)
            for key, state in departure.states.items()
        }
        speed = max(np.linalg.norm(state[3:]) for state in states.values())
        positions = np.array([state[:3] for state in states.values()])
        middle, spread = positions.mean(axis=0), float(self._spreading(positions))
        duration = max(self.shortest * dense, self._duration(speed, acceleration))
        end, pieces = departure.start + duration, {}
        for key, state in states.items():
            position, velocity = state[:3], state[3:]
            braking = -3 * velocity / float(duration)
            pieces[key] = retreat_pieces(
                departure.start,
                end,
                end + self.holding * dense,
                (
                    departure.states[key][:3],
                    departure.states[key][3:],
                    departure.acceleration(key, braking),
                ),
                position
                + 0.25 * float(duration) * velocity
                + self.outward_m * position / np.linalg.norm(position)
                + spread * (position - middle),
            )
        return self.route(
            f"independent braking at {acceleration:g} m/rad^2", departure, pieces
        )


class LeavingRoutes(FarRoutes):
    """Braking routes away from a near target for a fleet without measurements.

    Without measurements the position error grows with the thrust. A chaser that turns
    with the target needs more thrust the farther away it is, and one that brakes and
    drifts apart from the others needs little. The search leaves out the routes on which
    the target could sweep past a chaser.
    """

    def __init__(self, setting, initial, estimate, path=None):
        """Store the initial set and predict the turning from the current estimate."""
        super().__init__(setting, initial, path)
        self.turning = TargetTurning(setting, estimate)
