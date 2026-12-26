"""setting.py: Declared plant, hardware and geometry shared by a fleet's fallback plans.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property

from orbexa.common.intervals import IntervalBox
from orbexa.control.fallback.geometry import FleetGeometryOracle
from orbexa.control.fallback.refuge import ControlContext, RefugeObservation
from orbexa.estimation.navigation.records import NavigationEstimate
from orbexa.mission.safety.drift import ZERO_NOMINAL_ID
from orbexa.mission.safety.proximity import (
    REFUGE_POSITION_COMPONENT_RADIUS_M,
    TargetProximityRegion,
)
from orbexa.mission.safety.resources import StudyPropulsionBounds
from orbexa.models.dynamics.reference_frame import exact


@dataclass(frozen=True)
class SafetySetting:
    """Everything a fallback plan assumes before any navigation estimate exists.

    ``scenario`` holds the mission configuration and the fleet, ``model`` and
    ``clock`` the nonlinear plant and the reference clock, ``design`` the spacecraft
    geometry and hardware and ``options`` the study options. Feedback near the target
    holds each command for the base hold divided by ``near_feedback_subdivisions``.
    """

    scenario: object
    model: object
    clock: object
    design: object
    options: object
    near_feedback_subdivisions: int = 1
    actuator_id: str = "bounded-q-gain-axis-bias-v1"

    def __post_init__(self):
        """Raise ValueError unless the feedback subdivisions are a positive int."""
        count = self.near_feedback_subdivisions
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise ValueError("Near feedback subdivisions must be a positive integer")

    @cached_property
    def actuator_error_abs(self):
        """Return the bound on the realized input error of each axis (m/rad^2)."""
        return (self.options.fallback_actuator_error_m_per_rad2,) * 3

    @cached_property
    def dense_hold(self):
        """Return the base command hold (rad)."""
        config = self.scenario.config
        return exact(config.anom_step) / config.tube.feedback_substeps

    @cached_property
    def maximum_holds(self):
        """Return the longest feedback hold far from and near the target (rad)."""
        return self.dense_hold, self.dense_hold / self.near_feedback_subdivisions

    @cached_property
    def peer_distance_m(self):
        """Return the distance that two chaser centers must exceed (m)."""
        config = self.scenario.config
        return max(
            2 * self.design.chaser.body_radius_m
            + config.mission.target_barrier_clearance,
            config.mpc.min_chaser_separation,
        )

    @cached_property
    def target_distance_m(self):
        """Return the distance of a chaser center to any target component (m)."""
        return (
            self.design.chaser.body_radius_m
            + self.scenario.config.mission.target_barrier_clearance
        )

    @cached_property
    def input_limits(self):
        """Return the hardware input box (m/rad^2)."""
        bounds = self.scenario.config.mpc.input_bounds
        return IntervalBox(
            tuple(float(row["lower"]) for row in bounds),
            tuple(float(row["upper"]) for row in bounds),
        )

    @cached_property
    def assignments(self):
        """Return the multi-chaser fleet members by identity.

        Raises ValueError for an empty fleet or a repeated or blank identity.
        """
        members = self.scenario.fleet.chasers("multi")
        assignments = {c.chaser_id: c for c in members}
        if (
            not members
            or len(assignments) != len(members)
            or any(not isinstance(key, str) or not key.strip() for key in assignments)
        ):
            raise ValueError("Fallback plans need a fleet of distinct named chasers")
        return assignments

    @cached_property
    def sensor_id(self):
        """Return the fingerprint of the declared sensor."""
        return self.options.sensor.fingerprint

    @cached_property
    def propulsion(self):
        """Return the force and fuel bounds of one chaser."""
        chaser = self.design.chaser
        return StudyPropulsionBounds(
            mass_upper_kg=chaser.mass_kg,
            installed_force_n=self.design.translation_force_n,
            specific_impulse_lower_s=self.design.specific_impulse_s,
            available_fuel_kg=self.options.fallback_fuel_reserve_kg,
            # Three torque couples can fire both signed-location channels on
            # every axis simultaneously; the allocator has no aggregate clamp.
            attitude_force_allocation_n=6 * exact(self.design.attitude_nozzle_force_n),
        )

    @cached_property
    def target_proximity(self):
        """Return the distances that select near tracking and the observed pose."""
        return TargetProximityRegion.resolve(
            self.design.geometry,
            requested_radius_m=self.options.near_target_radius_m,
            body_radius_m=self.design.chaser.body_radius_m,
            target_clearance_m=self.scenario.config.mission.target_barrier_clearance,
            com_standoff_m=self.design.com_standoff_m,
            position_component_radius_m=(exact(REFUGE_POSITION_COMPONENT_RADIUS_M),)
            * 3,
        )

    def require_estimate(self, estimate):
        """Raise ValueError unless a navigation estimate can start a fallback proof.

        It must be a valid NavigationEstimate of this model and clock in the reference
        orbit frame and name exactly the declared fleet.
        """
        if (
            not isinstance(estimate, NavigationEstimate)
            or estimate.status != "VALID"
            or estimate.model_fingerprint != self.model.fingerprint
            or estimate.clock_fingerprint != self.clock.fingerprint
            or estimate.frame_id != "reference-orbit-frame-v1"
        ):
            raise ValueError(
                "Safety preparation needs a typed same-model/frame/clock valid current navigation prior"
            )
        if set(estimate.relative_state_box_by_agent) != set(self.assignments):
            raise ValueError(
                "Safety preparation requires the complete unique declared navigation fleet"
            )

    def observations(self, estimate):
        """Return the controller observation of every chaser in an estimate."""
        return {
            key: RefugeObservation(
                estimate.exact_event_q,
                estimate.point_relative_by_agent[key],
                box,
                self.sensor_id,
                estimate.frame_id,
                self.clock.fingerprint,
            )
            for key, box in estimate.relative_state_box_by_agent.items()
        }

    def identities(self, frame):
        """Return every identity that a controller context of these plans states."""
        return {
            "model_id": "nonlinear-reference-relative-v1",
            "nominal_model_id": ZERO_NOMINAL_ID,
            "parameter_set_id": self.model.fingerprint,
            "target_model_id": self.model.target_fingerprint,
            "frame": frame,
            "clock_id": self.clock.fingerprint,
            "sensor_id": self.sensor_id,
            "actuator_id": self.actuator_id,
            "geometry_id": self.design.geometry.fingerprint,
            "fuel_domain_id": self.propulsion.fingerprint,
        }

    def contexts(self, references):
        """Return the ControlContext of each member's reference route."""
        return {
            key: ControlContext(
                reference_id=reference.reference_id, **self.identities(reference.frame)
            )
            for key, reference in references.items()
        }

    def oracle(self, occupied, ids, frame):
        """Return the fleet geometry oracle over an occupied-bounds provider."""
        config = self.scenario.config
        return FleetGeometryOracle(
            occupied,
            component_ids=[part.id for part in self.design.geometry.components],
            body_radii={key: self.design.chaser.body_radius_m for key in ids},
            geometry_id=self.design.geometry.fingerprint,
            target_model_id=self.model.target_fingerprint,
            frame=frame,
            clock_id=self.clock.fingerprint,
            clearance=config.mission.target_barrier_clearance,
            minimum_pair_center_distance=config.mpc.min_chaser_separation,
        )
