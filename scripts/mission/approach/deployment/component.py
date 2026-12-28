"""component.py: Compact release and staged, component-aware spacecraft approach references.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np
from numpy.polynomial.polynomial import polyval
from orbexa.mission.approach.fleet import FleetInitializer
from orbexa.mission.approach.models import ChaserConfig
from orbexa.mission.approach.references.returning import FleetReturn
from orbexa.mission.rendezvous.carrier import CarrierTransferReference
from orbexa.mission.rendezvous.routes import (
    CompositeAttachmentPlanner,
    _point,
    _positive,
)


def _quintic(value: float, duration: float) -> tuple[float, float, float]:
    """Clamped C2 progress and its first/second anomaly derivatives."""
    if value <= 0.0:
        return 0.0, 0.0, 0.0
    if value >= duration:
        return 1.0, 0.0, 0.0
    t = value / duration
    return (
        t**3 * (10.0 - 15.0 * t + 6.0 * t**2),
        30.0 * t**2 * (1.0 - t) ** 2 / duration,
        60.0 * t * (1.0 - t) * (1.0 - 2.0 * t) / duration**2,
    )


@dataclass(frozen=True)
class CompositeDeploymentOptions:
    """Explicit reference geometry and anomaly-domain speed/acceleration limits.

    These limits schedule a geometric reference; they do not prove bounded
    control feasibility. A common carrier/release mechanism is not simulated.
    carrier_center_lvlh_m is a historical name: it holds coordinates (m) in the
    commanded reference-orbit frame. Without a release_direction_body the deployment
    takes the direction from the target's spin axis. A moving chaser passes standing
    ones with room for two fallback tubes of fallback_tube_radius_m where the routes
    allow it. A fleet with a chaser further than return_distance_m from its reference
    gets a new reference that starts at its present state. Further than
    rejoin_distance_m, the schedule also gets a delay or new routes.
    """

    release_direction_body: tuple[float, float, float] | None = None
    release_center_body_m: tuple[float, float, float] | None = None
    carrier_center_lvlh_m: tuple[float, float, float] | None = None
    carrier_transfer_duration_rad: float = 0.18
    release_clearance_m: float = 4.0
    separation_buffer_m: float = 0.45
    staging_offset_m: float = 2.0
    route_buffer_m: float = 0.08
    reference_tube_radius_m: float = 0.025
    fallback_tube_radius_m: float = 0.11
    return_distance_m: float = 0.04
    rejoin_distance_m: float = 0.1
    reference_speed_m_per_rad: float = 2000.0
    reference_acceleration_m_per_rad2: float = 50000.0
    minimum_segment_duration_rad: float = 0.008
    staging_position_tolerance_m: float = 0.2
    staging_velocity_tolerance_m_per_rad: float = 15.0
    attachment_patch_ids: tuple[str, ...] | None = None

    def __post_init__(self):
        """Normalise and validate the options.

        Scales a declared release direction to a unit vector, converts points to
        tuples and requires the listed lengths, durations, speeds and tolerances to be
        positive (the reference tube radius may be zero). Raises ValueError for a zero
        release direction, a return distance above the rejoin distance, or attachment
        patch IDs that are empty, repeated or not nonempty strings.
        """
        if self.release_direction_body is not None:
            direction = _point(self.release_direction_body, "Release direction")
            if np.linalg.norm(direction) == 0:
                raise ValueError("Release direction must be nonzero")
            object.__setattr__(
                self,
                "release_direction_body",
                tuple(direction / np.linalg.norm(direction)),
            )
        if self.release_center_body_m is not None:
            object.__setattr__(
                self,
                "release_center_body_m",
                tuple(_point(self.release_center_body_m, "Release center")),
            )
        if self.carrier_center_lvlh_m is not None:
            object.__setattr__(
                self,
                "carrier_center_lvlh_m",
                tuple(_point(self.carrier_center_lvlh_m, "Carrier LVLH centre")),
            )
        object.__setattr__(
            self,
            "carrier_transfer_duration_rad",
            _positive(self.carrier_transfer_duration_rad, "Carrier transfer duration"),
        )
        for name in (
            "release_clearance_m",
            "separation_buffer_m",
            "staging_offset_m",
            "route_buffer_m",
            "reference_speed_m_per_rad",
            "reference_acceleration_m_per_rad2",
            "minimum_segment_duration_rad",
            "staging_position_tolerance_m",
            "staging_velocity_tolerance_m_per_rad",
            "return_distance_m",
            "rejoin_distance_m",
        ):
            object.__setattr__(self, name, _positive(getattr(self, name), name))
        for name in ("reference_tube_radius_m", "fallback_tube_radius_m"):
            object.__setattr__(
                self, name, _positive(getattr(self, name), name, zero=True)
            )
        if self.return_distance_m > self.rejoin_distance_m:
            raise ValueError("return_distance_m must not exceed rejoin_distance_m")
        if self.attachment_patch_ids is not None:
            ids = tuple(self.attachment_patch_ids)
            if (
                not ids
                or len(set(ids)) != len(ids)
                or any(not isinstance(key, str) or not key for key in ids)
            ):
                raise ValueError("Attachment patch IDs must be nonempty unique strings")
            object.__setattr__(self, "attachment_patch_ids", ids)


def staggered_ring(count):
    """Return ``count`` points one unit from their neighbours, equally far from an axis.

    Even slots form a ring around the third axis. Odd slots form a second ring above
    it, turned by half a step, so the two are the ends of an antiprism.
    Outputs: a (count, 3) array in units of the neighbour spacing; the lower ring lies
    in the plane of the origin.
    """
    slots = count + count % 2
    radius = 0.5 / np.sin(2 * np.pi / slots) if slots > 2 else 0.5 * (count - 1)
    rise = np.sqrt(max(0.0, 1.0 - (2 * radius * np.sin(np.pi / slots)) ** 2))
    index = np.arange(count)
    angle = 2 * np.pi * index / slots
    return np.column_stack(
        (radius * np.cos(angle), radius * np.sin(angle), rise * (index % 2))
    )


class CompositePatchDeployment:
    """One finite cluster, explicit patch matching and sequential safe routes.

    References pass around every declared appendage and stop at patch-normal
    staging points. The docking phase subsequently tracks the final COM pose.
    Sequential movement keeps all other reference points fixed in target-body
    coordinates; rotations preserve their pair distances. Actual trajectories
    still require the nonlinear controller and whole-fleet swept admission.

    A fallback moves the fleet away from this reference. ``rejoin`` then gives a new
    reference that starts at the present states.
    """

    turning_share = 0.5

    def __init__(self, config, target, *, body_radius_m, options=None):
        """Build the release cluster, patch routes and anomaly schedule.

        Inputs: config with num_chasers and mission/mpc settings; target with explicit
        composite geometry; body_radius_m, the chaser body radius (m); options,
        defaulting to CompositeDeploymentOptions().
        Outputs: sets the release centre, initial body-frame positions, optional
        carrier transfer, planned routes, per-chaser segment schedule, staging
        anomaly (rad) and the LVLH release states at anomaly 0.
        Raises TypeError if options has the wrong type. Raises ValueError for a
        non-integer or nonpositive fleet size, a target without composite collision
        geometry, a carrier release point inside an inflated component, or a target
        anomaly domain that does not extend beyond the staging anomaly.
        """
        self.config, self.target = config, target
        self.options = CompositeDeploymentOptions() if options is None else options
        if not isinstance(self.options, CompositeDeploymentOptions):
            raise TypeError("options must be CompositeDeploymentOptions")
        self.body_radius = _positive(body_radius_m, "Deployment body radius")
        count = config.num_chasers
        if (
            isinstance(count, bool)
            or not isinstance(count, (int, np.integer))
            or count < 1
        ):
            raise ValueError("Composite deployment needs a positive integer fleet size")
        self.count = int(count)
        if (
            not hasattr(target, "geometry")
            or target.collision_params("rendezvous", 0.0).get("shape") != "composite"
        ):
            raise ValueError(
                "Composite deployment requires the complete explicit spacecraft geometry"
            )
        self.planner = CompositeAttachmentPlanner(
            target.geometry,
            body_radius_m=self.body_radius,
            reference_tube_radius_m=self.options.reference_tube_radius_m,
            clearance_m=config.mission.target_barrier_clearance,
            minimum_pair_separation_m=config.mpc.min_chaser_separation,
            route_buffer_m=self.options.route_buffer_m,
            fallback_tube_radius_m=self.options.fallback_tube_radius_m,
        )
        direction = self.release_direction()
        if self.options.release_center_body_m is None:
            vertices = np.concatenate(
                [
                    np.asarray(c.nominal_vertices_body_m, dtype=float)
                    for c in target.geometry.components
                ]
            )
            support = float(np.max(vertices @ direction)) + max(
                c.uncertainty_m for c in target.geometry.components
            )
            self.release_center = direction * (
                support + self.planner.padding + self.options.release_clearance_m
            )
        else:
            self.release_center = np.asarray(self.options.release_center_body_m)
        tangent = np.cross(direction, np.eye(3)[int(np.argmin(np.abs(direction)))])
        tangent /= np.linalg.norm(tangent)
        second = np.cross(direction, tangent)
        offsets = staggered_ring(self.count) @ np.array([tangent, second, direction])
        self.release_pitch = (
            config.mpc.min_chaser_separation
            + 2 * self.options.reference_tube_radius_m
            + self.options.separation_buffer_m
        )
        self.initial_body_positions = self.release_center + self.release_pitch * offsets
        self.carrier_transfer = (
            None
            if self.options.carrier_center_lvlh_m is None
            else CarrierTransferReference(
                self.options.carrier_center_lvlh_m,
                tuple(self.release_center),
                self.options.carrier_transfer_duration_rad,
            )
        )
        if self.carrier_transfer is not None:
            rotation = self.rotation_kinematics(0.0)[0]
            for point in self.initial_body_positions:
                actual = np.asarray(self.options.carrier_center_lvlh_m) + rotation @ (
                    point - self.release_center
                )
                if not self.planner.segment_clear(
                    rotation.T @ actual, rotation.T @ actual
                ):
                    raise ValueError(
                        "Carrier release cluster intersects an inflated spacecraft component"
                    )
        routes = self.planner.plan(
            self.initial_body_positions,
            com_standoff_m=target.docking_standoff,
            staging_offset_m=self.options.staging_offset_m,
            patch_ids=self.options.attachment_patch_ids,
        )
        self._install(routes, self.transfer_anomaly)
        self.returns, self.rejoins = (), []
        # A preview target answers past anomalies only until its next observation.
        self.release_states = tuple(
            self.kinematics(index, 0.0)[0] for index in range(self.count)
        )
        self.release_center_lvlh_m = (
            self.rotation_kinematics(0.0)[0] @ self.release_center
        )

    def _install(self, routes, clock):
        """Take the routes and schedule the segments of every chaser from ``clock`` (rad).

        The chasers move one after the other in release order. A segment without length
        is left out. Raises ValueError if the target's anomaly domain ends too early.
        """
        schedule = {}
        for route in sorted(routes, key=lambda value: value.release_order):
            segments = []
            for first, last in zip(route.waypoints_body_m, route.waypoints_body_m[1:]):
                length = float(np.linalg.norm(last - first))
                if length == 0:
                    continue
                duration = max(
                    self.options.minimum_segment_duration_rad,
                    1.875 * length / self.options.reference_speed_m_per_rad,
                    np.sqrt(
                        (10 * np.sqrt(3) / 3)
                        * length
                        / self.options.reference_acceleration_m_per_rad2
                    ),
                )
                segments.append((clock, clock + duration, first.copy(), last.copy()))
                clock += duration
            schedule[route.chaser_index] = tuple(segments)
        domain = getattr(self.target, "anomaly_domain", None)
        if domain is not None and not domain[0] <= 0 < clock < domain[1]:
            raise ValueError(
                f"Target domain must extend beyond the complete staged reference ({clock:.9g} rad)"
            )
        self.routes, self.schedule = routes, schedule
        self._schedule_end, self.delay = float(clock), 0.0

    def rejoin(self, anomaly, states):
        """Bring a displaced fleet back to its reference from the present states.

        Nothing changes while every chaser is within ``return_distance_m`` of its
        reference. Otherwise the offsets of the fleet fade to zero (``FleetReturn``);
        during the transfer their mean keeps the axes of the orbit frame. After the
        transfer, if a chaser is further than ``rejoin_distance_m`` from its reference,
        all chasers return together to the schedule as it is now, or as it was when a
        chaser started a segment; the later segments then start later. Of these returns
        the fleet takes the one that stages it first and keeps every chaser clear. If
        there is none, chasers away from their staging points get new routes from where
        they are, one after the other; if the route search finds none, the schedule
        stays.
        Inputs: ``anomaly`` (rad) and ``states``, one 6-vector (m, m/rad) per chaser in
        the reference-orbit frame.
        Outputs: the record of the change, also kept in ``rejoins``, or None.
        """
        states, limit = np.asarray(states, dtype=float), self.options.rejoin_distance_m
        distance = max(
            np.linalg.norm(state[:3] - self.kinematics(index, anomaly)[0][:3])
            for index, state in enumerate(states)
        )
        if distance <= self.options.return_distance_m:
            return None
        delay, rerouted, refusal = self.delay, False, None
        self.returns = self._returns(anomaly, states)
        if anomaly >= self.transfer_anomaly and distance > limit:
            together = self._joint_return(anomaly, states)
            if together is not None:
                self.delay, self.returns = together[0], together[1:]
            else:
                points = states[:, :3] @ self.rotation_kinematics(anomaly)[0]
                goals = np.array([route.staging_point_body_m for route in self.routes])
                staged = np.linalg.norm(points - goals, axis=1) <= limit
                try:
                    routes = self.planner.resequence(
                        np.where(staged[:, None], goals, points), self.routes
                    )
                    self._install(routes, anomaly)
                    self.returns, rerouted = self._returns(anomaly, states), True
                except ValueError as error:
                    refusal = str(error)
        self.rejoins.append(
            {
                "anomaly": float(anomaly),
                "largest_distance_m": float(distance),
                "return_duration_rad": max(own.duration for own in self.returns),
                "return_kinds": [own.kind for own in self.returns],
                "delay_rad": 0.0 if rerouted else self.delay - delay,
                "rerouted": rerouted,
                "route_refusal": refusal,
                "staging_anomaly": self.staging_anomaly,
            }
        )
        return self.rejoins[-1]

    def _joint_return(self, anomaly, states):
        """Find the clear joint return that stages the fleet first.

        Outputs: the delay of the schedule (rad) with its FleetReturn, or None.
        """
        present, options = self.delay, []
        domain = getattr(self.target, "anomaly_domain", None)
        starts = {row[0] for segments in self.schedule.values() for row in segments}
        for delay in (present, *(float(anomaly - start) for start in starts)):
            self.delay = delay
            if delay < present or domain and self.staging_anomaly >= domain[1]:
                continue
            fade = self._turning_return(anomaly, states)
            staged = max(anomaly + fade.duration, self.staging_anomaly)
            options.append((staged, delay, fade))
        for _, self.delay, fade in sorted(options, key=lambda option: option[:2]):
            if self._clear(fade):
                break
        else:
            fade = None
        delay, self.delay = self.delay, present
        return None if fade is None else (delay, fade)

    def _returns(self, anomaly, states):
        """Return the FleetReturns that lead from the present states to the schedule.

        An offset that turns with the target needs the acceleration of the turn. During
        the transfer the chasers can be far apart. If this acceleration is more than
        ``turning_share`` of the limit, they fly straight to their places in the cluster,
        and the distance of the whole fleet from the schedule fades on its own.
        """
        fade = self._turning_return(anomaly, states)
        turns = self.rotation_kinematics(anomaly)
        turning = max(np.linalg.norm(turns[2] @ path[0]) for path in fade.turning)
        limit = self.turning_share * self.options.reference_acceleration_m_per_rad2
        if anomaly >= self.transfer_anomaly or turning <= limit:
            return (fade,)
        lag = np.mean(states - self._reference(anomaly), axis=0)
        flight = self._straight_return(anomaly, states - lag, turns)
        if flight is None:
            return (fade,)
        return flight, self._turning_return(anomaly, self._reference(anomaly) + lag)

    def _reference(self, anomaly):
        """Return the scheduled states of all chasers as a (chasers, 6) array."""
        turns = self.rotation_kinematics(anomaly)
        return np.array(
            [self._scheduled(index, anomaly, turns)[0] for index in range(self.count)]
        )

    def _turning_return(self, anomaly, states):
        """Return the FleetReturn whose offsets turn with the target."""
        rotation, derivative, _ = self.rotation_kinematics(anomaly)
        return FleetReturn.plan(
            anomaly,
            (states - self._reference(anomaly)).reshape(self.count, 2, 3),
            rotation,
            derivative,
            keep_mean=anomaly < self.transfer_anomaly,
            speed=self.options.reference_speed_m_per_rad,
            acceleration=self.options.reference_acceleration_m_per_rad2,
            minimum_duration=self.options.minimum_segment_duration_rad,
        )

    def _straight_return(self, anomaly, states, turns):
        """Return the first clear straight FleetReturn to the cluster, or None.

        The chasers must arrive with the arrangement that the cluster has at that time. On
        the way two of them can come too close if the cluster has turned too far, so
        arrivals within one more turn of the target are tried. All of them are before the
        end of the target's anomaly domain.
        Inputs: ``turns`` holds the target rotation at ``anomaly`` and its derivatives.
        """
        points = self.initial_body_positions - self.release_center
        center = self.carrier_transfer.kinematics(anomaly, np.zeros(3), *turns)[0]
        own = (states - center).reshape(self.count, 2, 3)
        position, velocity = np.linalg.norm(own, axis=-1).max(axis=0)
        farthest = np.linalg.norm(points, axis=1).max()
        rate = np.linalg.norm(turns[1]) / np.sqrt(2)
        shortest = FleetReturn.shortest(
            position + farthest,
            velocity + rate * farthest,
            self.options.reference_speed_m_per_rad,
            self.options.reference_acceleration_m_per_rad2,
        )
        durations = shortest + np.linspace(0.0, 2 * np.pi / rate, 17)
        durations = durations[anomaly + durations < self.target.anomaly_domain[1]]
        if not len(durations):
            return None
        self.target.extend(anomaly + durations[-1])
        for duration in durations:
            arrival = self.rotation_kinematics(float(anomaly + duration))
            flight = FleetReturn.straight(anomaly, duration, own, points, arrival)
            if self.planner.motion_clear(*self._body_paths(flight)):
                return flight
        return None

    def _body_paths(self, flight):
        """Return the paths of a FleetReturn and of the schedule at 65 samples.

        Outputs: two (chasers, samples, 3) arrays of body-frame positions (m).
        """
        samples = []
        for time in np.linspace(flight.start, flight.start + flight.duration, 65):
            turns = self.rotation_kinematics(float(time))
            for index in range(self.count):
                reference = self._scheduled(index, time, turns)[0][:3]
                offset = flight.kinematics(index, time, *turns)[0]
                samples.append(((reference + offset) @ turns[0], reference @ turns[0]))
        samples = np.array(samples).reshape(65, self.count, 2, 3)
        return samples[:, :, 0].swapaxes(0, 1), samples[:, :, 1].swapaxes(0, 1)

    def _clear(self, fade):
        """Tell whether a return near the target keeps every chaser clear.

        Such a FleetReturn turns with the target. It is checked at 65 samples.
        """
        elapsed = np.linspace(0.0, fade.duration, 65)
        reference = np.array(
            [
                [self.body_kinematics(index, fade.start + time)[0] for time in elapsed]
                for index in range(self.count)
            ]
        )
        offsets = np.array([polyval(elapsed, own).T for own in fade.turning])
        return self.planner.motion_clear(reference + offsets, reference)

    def release_direction(self):
        """Return the unit body-frame direction from the target to the release centre.

        This is the declared direction. Without one it is the target's initial spin
        axis, about which a waiting chaser co-rotates with the smallest lever arm, on
        the side that faces the carrier. The first attachment patch decides the side
        when the carrier is abeam or absent, and its normal is the axis of a target
        without spin.
        """
        if self.options.release_direction_body is not None:
            return np.asarray(self.options.release_direction_body)
        patch = self.target.geometry.attachment_patches[0]
        normal = np.asarray(patch.normal_body, dtype=float)
        spin = np.asarray(self.target.initial_body_angular_velocity, dtype=float)
        axis, facing = (spin if np.any(spin) else normal), normal
        if self.options.carrier_center_lvlh_m is not None:
            facing = normal + self.rotation_kinematics(0.0)[0].T @ np.asarray(
                self.options.carrier_center_lvlh_m
            )
        return axis * np.copysign(1.0, axis @ facing) / np.linalg.norm(axis)

    @property
    def transfer_anomaly(self):
        """Return the carrier transfer duration (rad of anomaly); 0.0 without one."""
        return (
            0.0 if self.carrier_transfer is None else self.carrier_transfer.duration_rad
        )

    @property
    def staging_anomaly(self):
        """Return the anomaly (rad) at which the last scheduled route segment ends."""
        return self._schedule_end + self.delay

    @property
    def reference_staged_anomaly(self):
        """Return the anomaly (rad) at which every reference is at its staging point.

        This is later than the end of the schedule while the fleet still returns to it.
        """
        ends = [own.start + own.duration for own in self.returns]
        return max([self.staging_anomaly, *ends])

    def rotation_kinematics(self, anomaly):
        """Return the body-to-reference-orbit-frame rotation and two derivatives.

        Inputs: anomaly in rad. Outputs: three 3x3 arrays. Raises ValueError if the
        kinematics are not finite or have the wrong shape.
        """
        matrices = np.array(self.target.rotation_matrices(anomaly), dtype=float)
        if matrices.shape != (3, 3, 3) or not np.all(np.isfinite(matrices)):
            raise ValueError(
                "Composite reference needs finite rigid target-point kinematics"
            )
        return tuple(matrices)

    def body_kinematics(self, index, anomaly):
        """Return one chaser's scheduled body-frame position, velocity and acceleration.

        Position is in the target body frame (m); velocity and acceleration are
        derivatives with respect to anomaly (rad). Holds the first point up to the
        first segment start, follows a quintic profile along each segment and holds the
        staging point afterwards.
        Raises ValueError for an index outside the fleet or a non-finite anomaly.
        """
        if (
            isinstance(index, bool)
            or not isinstance(index, (int, np.integer))
            or not 0 <= index < self.count
        ):
            raise ValueError("Composite deployment index is outside its fleet")
        if not np.isfinite(anomaly):
            raise ValueError("Composite reference anomaly must be finite")
        route, segments = self.routes[index], self.schedule[index]
        anomaly = anomaly - self.delay
        if segments and anomaly <= segments[0][0]:
            return segments[0][2].copy(), np.zeros(3), np.zeros(3)
        for start, end, first, last in segments:
            if anomaly < end:
                progress, rate, acceleration = _quintic(anomaly - start, end - start)
                delta = last - first
                return first + progress * delta, rate * delta, acceleration * delta
        return route.staging_point_body_m.copy(), np.zeros(3), np.zeros(3)

    def kinematics(self, index, anomaly):
        """Return one chaser's state and its anomaly derivative at anomaly (rad).

        Outputs, in the commanded reference-orbit frame: the 6-vector of position
        and velocity, and the 6-vector of velocity and acceleration. They follow the
        schedule and the return to it after the last rejoin.
        """
        turns = self.rotation_kinematics(float(anomaly))
        state, rate = self._scheduled(index, anomaly, turns)
        for own in self.returns:
            offset = own.kinematics(index, anomaly, *turns)
            state, rate = state + offset[:2].ravel(), rate + offset[1:].ravel()
        return state, rate

    def _scheduled(self, index, anomaly, turns):
        """Return the state and rate of the schedule in the reference-orbit frame.

        Before transfer_anomaly the carrier transfer reference supplies them; afterwards
        the body-frame route is rotated into that frame. ``turns`` holds the target
        rotation at the anomaly and its two derivatives.
        """
        point, velocity, acceleration = self.body_kinematics(index, anomaly)
        rotation, derivative, second = turns
        if self.carrier_transfer is not None and anomaly < self.transfer_anomaly:
            return self.carrier_transfer.kinematics(
                anomaly,
                self.initial_body_positions[index] - self.release_center,
                rotation,
                derivative,
                second,
            )
        position = rotation @ point
        rate = derivative @ point + rotation @ velocity
        force = second @ point + 2 * derivative @ velocity + rotation @ acceleration
        return np.r_[position, rate], np.r_[rate, force]

    def assignment(self, index, state):
        """Return the ChaserConfig for chaser index with the given initial state.

        The docking point, normal, patch and component come from that chaser's
        planned route. Raises ValueError for an index outside the fleet.
        """
        self.body_kinematics(index, 0.0)
        route = self.routes[index]
        return ChaserConfig(
            chaser_id=f"chaser_{index + 1}",
            initial_state=np.array(state, dtype=float),
            docking_point_body=route.final_com_point_body_m,
            docking_normal_body=route.normal_body,
            docking_azimuth=float(
                np.arctan2(route.normal_body[1], route.normal_body[0])
            ),
            docking_surface="attachment_patch",
            docking_standoff=self.target.docking_standoff,
            docking_candidate_index=index,
            attachment_patch_id=route.patch_id,
            attachment_component_id=route.component_id,
        )

    def scenario_metadata(self):
        """Return the deployment provenance as a nested mapping.

        Records options, geometry identity, release centre, staging anomaly and the
        route order, waypoints and schedules. When a carrier transfer exists, adds
        its centre, transfer end anomaly and initial reference-frame states.
        """
        metadata = {
            "deployment": {
                "kind": "compact_component_aware_patch_routes",
                "options": asdict(self.options),
                "geometry_id": self.target.geometry.geometry_id,
                "geometry_fingerprint": self.target.geometry.fingerprint,
                "count": self.count,
                "initial_anomaly": 0.0,
                "release_center_body_m": self.release_center.tolist(),
                "common_direction_position": self.release_center_lvlh_m.tolist(),
                "initial_pitch_m": float(self.release_pitch),
                "staging_anomaly": self.staging_anomaly,
                "rejoins": [dict(record) for record in self.rejoins],
                "assignment_strategy": "component_visibility_route_length_matching_then_sequential_fleet_screening",
                "route_order": [
                    route.chaser_index
                    for route in sorted(
                        self.routes, key=lambda value: value.release_order
                    )
                ],
                "routes": [
                    {
                        "chaser_index": route.chaser_index,
                        "patch_id": route.patch_id,
                        "component_id": route.component_id,
                        "final_com_point_body_m": route.final_com_point_body_m.tolist(),
                        "staging_point_body_m": route.staging_point_body_m.tolist(),
                        "waypoints_body_m": route.waypoints_body_m.tolist(),
                        "length_m": route.length_m,
                        "schedule_anomaly": [
                            [row[0] + self.delay, row[1] + self.delay]
                            for row in self.schedule[route.chaser_index]
                        ],
                    }
                    for route in self.routes
                ],
                "reference_geometry_only": True,
                "scope": "Numerically screened finite-bus reference routes around all declared components; no carrier/ejection model, actuator feasibility or swept-flow proof is implied",
            }
        }
        if self.carrier_transfer is not None:
            metadata["deployment"].update(
                kind="carrier_cluster_to_component_aware_patch_routes",
                carrier_center_lvlh_m=list(self.carrier_transfer.center_lvlh_m),
                transfer_end_anomaly=self.transfer_anomaly,
                initial_states_lvlh=[state.tolist() for state in self.release_states],
                close_route_start_body_m=self.initial_body_positions.tolist(),
                common_direction_position=list(self.carrier_transfer.center_lvlh_m),
                carrier_context={
                    "role": "illustrative_release_vehicle",
                    "position_lvlh_m": (
                        np.asarray(self.carrier_transfer.center_lvlh_m)
                        + np.array([0.0, 0.0, 8.0])
                    ).tolist(),
                    "scope": "Initial cleared dispenser context; carrier propulsion, launch and ejection dynamics are not simulated",
                },
                scope="Declared finite post-release cluster with a fixed LVLH centre and small rotating dispenser offsets; parallel far transfer followed by screened close routes. Actual nonlinear control and all-component swept admission remain mandatory. No carrier ascent or ejection dynamics are claimed.",
            )
        return metadata

    def create_scenario(self, *, horizon_steps=None, **dependencies):
        """Return a MissionScenario that uses this deployment's fleet and reference.

        Inputs: horizon_steps for the reference policy; dependencies, forwarded to
        MissionScenario. Raises ValueError if dependencies include config, target,
        fleet or reference.
        """
        from orbexa.mission.approach.deployment.component_policy import (
            CompositeDeploymentPolicy,
        )
        from orbexa.mission.approach.scenario import MissionScenario

        if set(dependencies).intersection({"config", "target", "fleet", "reference"}):
            raise ValueError(
                "Composite deployment owns config, target, fleet and reference"
            )
        return MissionScenario(
            config=self.config,
            target=self.target,
            fleet=CompositeDeploymentFleet(self),
            reference=CompositeDeploymentPolicy(self, horizon_steps=horizon_steps),
            **dependencies,
        )


class CompositeDeploymentFleet(FleetInitializer):
    """Fleet initializer that issues the release states and routes of one deployment."""

    def __init__(self, deployment):
        """Store the deployment and initialise the base fleet from its inputs."""
        super().__init__(deployment.config, deployment.target)
        self.deployment = deployment

    def single_chaser(self):
        """Return the assignments of a one-chaser deployment.

        Raises ValueError if the deployment has more than one chaser.
        """
        if self.deployment.count != 1:
            raise ValueError(
                "Use mission='multi' for a multi-agent composite deployment"
            )
        return self.multi_chasers()

    def multi_chasers(self):
        """Return one assignment per chaser, from its release state at anomaly 0."""
        return [
            self.deployment.assignment(index, state)
            for index, state in enumerate(self.deployment.release_states)
        ]

    def multi_initial_states(self, count):
        """Return each chaser's reference-orbit-frame state at anomaly 0.

        Raises ValueError if count is not an integer equal to the deployment's chaser
        count.
        """
        if (
            isinstance(count, bool)
            or not isinstance(count, (int, np.integer))
            or count != self.deployment.count
        ):
            raise ValueError(
                "Composite fleet count must match its predeclared release routes"
            )
        return [state.copy() for state in self.deployment.release_states]

    def build_chaser_configs(self, initial_states):
        """Return the assignments for initial_states, which must be the release states.

        Raises ValueError if the states differ in shape or value from the
        deployment's release states.
        """
        states = np.asarray(initial_states, dtype=float)
        expected = np.asarray(self.multi_initial_states(self.deployment.count))
        if states.shape != expected.shape or not np.array_equal(states, expected):
            raise ValueError(
                "Changed release states require explicit composite route replanning"
            )
        return [
            self.deployment.assignment(index, state)
            for index, state in enumerate(states)
        ]
