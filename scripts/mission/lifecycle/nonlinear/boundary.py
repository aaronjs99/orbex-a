"""boundary.py: Rederive the contact admission and recover the retained Cartesian boundary.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from types import SimpleNamespace

import numpy as np
from orbexa.common.serialization import digest, fingerprint
from orbexa.control.fallback.refuge import exact_record
from orbexa.control.terminal.contact import (
    ContactAdmissionInputs,
    ContactAdmissionSource,
    ContactReachPolicy,
    ContactReferenceKinematics,
    contact_reach_admission,
    contact_speed_admission,
)
from orbexa.mission.contact.capture import CaptureTruth
from orbexa.mission.lifecycle.nonlinear.contracts import (
    _box,
    _outward_float,
    _require,
    nonlinear_completion_source_identity,
)
from orbexa.mission.safety.target_bounds import (
    _SOURCE_SHA256 as _GOAL_BOUNDS_SOURCE_SHA256,
)
from orbexa.mission.safety.target_bounds import (
    exact_norm_upper,
    observed_point_goal_bounds,
)
from orbexa.models.dynamics.reference_frame import (
    FloatArithmetic,
    ReferenceClockFrame,
    exact,
)
from orbexa.models.dynamics.relative import NonlinearModelBounds, parameters

_CONTACT_ADAPTER_SOURCE_SHA256 = nonlinear_completion_source_identity()["sha256"]


class SavedPointPreview:
    """Preview of the saved numerical reference that answers only at its own event.

    Every query at another time raises ValueError.
    """

    def __init__(self, event, rotation, rates, goals, points):
        """Hold the saved reference and check its shapes.

        Inputs:
            event: exact anomaly of the reference.
            rotation, rates: target rotation matrix and body rate (rad/s).
            goals: goal state per chaser.
            points: assigned docking point in the target body frame per chaser (m).
        Raises ValueError for a wrong shape or a value that is not finite.
        """
        _require(
            rotation.shape == (3, 3)
            and rates.shape == (3,)
            and all(
                value.shape == (6,) and np.all(np.isfinite(value))
                for value in goals.values()
            )
            and all(
                value.shape == (3,) and np.all(np.isfinite(value))
                for value in points.values()
            )
            and np.all(np.isfinite(rotation))
            and np.all(np.isfinite(rates)),
            "contact-speed numerical reference has an invalid shape or value",
        )
        self.current_q = event
        self.rotation, self.rates = rotation, rates
        self.goals, self.points = goals, points

    @classmethod
    def from_goal_bounds(cls, event, goal_bounds, observed_goal_states, docking_points):
        """Build the preview from the saved goal bounds and named fleet mappings."""
        return cls(
            event,
            np.asarray(
                [
                    [float(exact(value)) for value in row]
                    for row in goal_bounds["numerical_preview_rotation"]
                ],
                dtype=float,
            ),
            np.asarray(
                [
                    float(exact(value))
                    for value in goal_bounds["numerical_preview_body_rate"]
                ],
                dtype=float,
            ),
            {
                key: np.asarray(values, dtype=float)
                for key, values in observed_goal_states.items()
            },
            {
                key: np.asarray(values, dtype=float)
                for key, values in docking_points.items()
            },
        )

    def rotation_matrix_at(self, query):
        """Return the saved reference rotation matrix at the event."""
        self._require_event(query, "contact-speed preview queried at another event")
        return self.rotation

    def body_angular_velocity_at(self, query):
        """Return the saved reference body rate at the event."""
        self._require_event(query, "contact-speed rate queried at another event")
        return self.rates

    def docking_state(self, point, query):
        """Return the saved goal state of the chaser assigned to ``point``.

        Raises ValueError when ``query`` is another event or the point does not match
        an assigned docking point with a single goal state.
        """
        self._require_event(query, "contact-speed point queried at another event")
        matches = [
            key
            for key in self.points
            if np.array_equal(self.points[key], np.asarray(point, dtype=float))
        ]
        _require(
            matches
            and all(
                np.array_equal(self.goals[key], self.goals[matches[0]])
                for key in matches
            ),
            "contact-speed point is not the assigned numerical reference",
        )
        return self.goals[matches[0]]

    def _require_event(self, query, message):
        """Raise ValueError with ``message`` when ``query`` is another event."""
        _require(float(query) == float(self.current_q), message)


class TerminalContactAdmission:
    """Contact speed and reach admission of the fleet at one terminal event."""

    def __call__(
        self,
        *,
        navigation,
        observed_goal_states,
        goal_bounds,
        centers,
        phi,
        omega,
        lambda_gain,
        docking_points,
        docking_standoffs,
        clock,
        expected_model_fingerprint,
        vehicle_design,
        approach_bounds,
    ):
        """Recompute same-event sensing-only bridges to capture speed and reach.

        Numerical reference states are declared separately from physical truth.
        Their point-goal errors are rederived from the saved pose/rate supports;
        neither the producer nor the saved-arrival verifier trusts copied errors.
        """
        self._check_fleet(
            docking_points,
            (
                centers,
                phi,
                omega,
                observed_goal_states,
                docking_standoffs,
                approach_bounds,
            ),
        )
        ids = tuple(docking_points)
        q = self._shared_event(
            navigation, goal_bounds, ids, clock, expected_model_fingerprint
        )
        preview = SavedPointPreview.from_goal_bounds(
            q, goal_bounds, observed_goal_states, docking_points
        )
        target_rate = _box(navigation["target_angular_velocity_box"], 3)
        recomputed = self._goal_bounds(navigation, q, target_rate, preview, clock, ids)
        _require(
            fingerprint(recomputed) == fingerprint(goal_bounds),
            "contact-speed goal-error support differs from the sensed point-goal derivation",
        )
        _require(
            isinstance(vehicle_design, dict)
            and isinstance(vehicle_design.get("chaser"), dict),
            "contact-speed hardware must come from the recorded vehicle declaration",
        )
        gripper = vehicle_design["chaser"]["gripper_offset_m"]
        navigation_id = fingerprint(navigation)
        goal_id = fingerprint(
            {
                "goal_bounds": recomputed,
                "observed_goal_states": observed_goal_states,
                "goal_bound_source_sha256": _GOAL_BOUNDS_SOURCE_SHA256,
            }
        )
        certificates, reach_certificates, derived_bounds = {}, {}, {}
        clock_rate = clock.interval_bounds((q, q))["rate_s_inv"]
        for key in ids:
            source = ContactAdmissionSource(
                agent_id=key,
                exact_q=q,
                clock_fingerprint=clock.fingerprint,
                model_fingerprint=expected_model_fingerprint,
                navigation_fingerprint=navigation_id,
                goal_bound_id=goal_id,
            )
            support = recomputed["goals"][key]
            inputs = ContactAdmissionInputs(
                nominal_center=centers[key],
                observed_goal=preview.goals[key],
                phi=phi[key],
                omega=omega[key],
                lambda_gain=lambda_gain,
                goal_position_error_norm_upper=support["position_error_norm_upper"],
                goal_velocity_error_norm_upper=support["velocity_error_norm_upper"],
                clock_rate_s_inv=clock_rate,
                target_body_rate_rad_s=target_rate,
                max_spin_error_rad_s=0.001,
                gripper_offset_m=gripper,
                max_relative_speed_m_s=0.01,
            )
            kinematics = ContactReferenceKinematics(
                rotation_matrix=preview.rotation,
                body_rate_rad_s=preview.rates,
                rotation_operator_error_upper=recomputed[
                    "rotation_operator_error_upper"
                ],
                goal_bound_id=source.goal_bound_id,
                clock_fingerprint=source.clock_fingerprint,
                exact_q=source.exact_q,
            )
            certificates[key] = contact_speed_admission(
                inputs, source, reference_kinematics=kinematics
            ).as_dict()
            reach_policy = ContactReachPolicy(
                standoff_m=docking_standoffs[key],
                arm_reach_m=vehicle_design["arm_reach_m"],
                max_orientation_error_rad=0.01,
            )
            reach_certificates[key] = contact_reach_admission(
                inputs, source, policy=reach_policy
            ).as_dict()
            derived_bounds[key] = self._approach_bound(inputs, support)
        _require(
            fingerprint(derived_bounds) == fingerprint(approach_bounds),
            "contact-speed nominal/tube inputs differ from the saved approach bounds",
        )
        result = {
            "method": "source-bound-terminal-contact-speed-reach-v1",
            "source_sha256": _CONTACT_ADAPTER_SOURCE_SHA256,
            "exact_q": str(q),
            "navigation_id": navigation_id,
            "goal_bound_id": goal_id,
            "goal_bound_source_sha256": _GOAL_BOUNDS_SOURCE_SHA256,
            "vehicle_design_id": fingerprint(vehicle_design),
            "certificates": certificates,
            "reach_certificates": reach_certificates,
            "admissible": all(value["admissible"] for value in certificates.values())
            and all(value["admissible"] for value in reach_certificates.values()),
        }
        result["identity"] = fingerprint(result)
        return result

    @staticmethod
    def _check_fleet(docking_points, mappings):
        """Check that every mapping names exactly the chasers with a docking point."""
        _require(
            isinstance(docking_points, Mapping)
            and docking_points
            and all(isinstance(values, Mapping) for values in mappings),
            "contact-speed inputs require complete named fleet mappings",
        )
        _require(
            all(set(values) == set(docking_points) for values in mappings),
            "contact-speed inputs must name the complete assigned fleet",
        )

    @staticmethod
    def _shared_event(navigation, goal_bounds, ids, clock, model_fingerprint):
        """Return the exact event shared by valid navigation and the goal bounds."""
        _require(
            isinstance(navigation, dict)
            and navigation.get("status") == "VALID"
            and navigation.get("frame") == "reference-orbit-frame-v1"
            and navigation.get("clock_fingerprint") == clock.fingerprint
            and navigation.get("model_fingerprint") == model_fingerprint,
            "contact-speed navigation source, model, clock or frame changed",
        )
        q = exact(navigation["exact_q"])
        _require(
            isinstance(goal_bounds, dict)
            and exact(goal_bounds["exact_q"]) == q
            and goal_bounds.get("clock_fingerprint") == clock.fingerprint
            and set(goal_bounds.get("goals", {})) == set(ids),
            "contact-speed goal bounds must share the complete fleet and event",
        )
        return q

    @staticmethod
    def _goal_bounds(navigation, q, target_rate, preview, clock, ids):
        """Derive the exact goal-error bounds from the saved pose and rate supports."""
        estimate = SimpleNamespace(
            status=navigation["status"],
            exact_event_q=q,
            clock_fingerprint=navigation["clock_fingerprint"],
            target_orientation_matrix=navigation["target_orientation_matrix"],
            target_orientation_operator_error=navigation[
                "target_orientation_operator_error"
            ],
            target_angular_velocity_box=target_rate,
        )
        chasers = [
            SimpleNamespace(chaser_id=key, docking_point_body=preview.points[key])
            for key in ids
        ]
        return exact_record(
            observed_point_goal_bounds(estimate, preview, clock, chasers)
        )

    @staticmethod
    def _approach_bound(inputs, support):
        """Return the whole-set goal error of one chaser.

        Inputs:
            inputs: contact admission inputs with the nominal center and the tube.
            support: goal-error norms of the chaser.
        Outputs:
            Position (m) and velocity (m/rad) error bounds, rounded outward.
        """
        p = exact_norm_upper(
            abs(c - g) + o
            for c, g, o in zip(
                inputs.nominal_center[:3], inputs.observed_goal[:3], inputs.omega
            )
        )
        v = exact_norm_upper(
            abs(c - g) + f + l * o
            for c, g, f, l, o in zip(
                inputs.nominal_center[3:],
                inputs.observed_goal[3:],
                inputs.phi,
                inputs.lambda_gain,
                inputs.omega,
            )
        )
        return {
            "position_m": _outward_float(
                p + exact(support["position_error_norm_upper"])
            ),
            "velocity_m_per_rad": _outward_float(
                v + exact(support["velocity_error_norm_upper"])
            ),
        }


def capture_truth_from_nonlinear(approach, *, model, clock):
    """Use retained actual r/v/Q/omega, with the original exact reference clock."""
    _require(
        isinstance(model, NonlinearModelBounds)
        and isinstance(clock, ReferenceClockFrame),
        "typed physical model and commanded reference clock are required",
    )
    metadata = approach.metadata
    _require(
        digest(metadata.get("nonlinear_truth")) == digest(model.as_dict()),
        "point physical model differs from the saved truth",
    )
    _require(
        metadata.get("reference_clock_fingerprint") == clock.fingerprint
        and digest(metadata.get("reference_clock")) == digest(clock.as_dict()),
        "reference clock identity changed",
    )
    # Reject interval-valued truth instead of silently selecting a midpoint.
    par = parameters(model, FloatArithmetic())
    q = exact(metadata["continuous_execution_certificate"]["exact_end_anomaly"])
    _require(
        abs(float(q) - float(approach.anom_history[-1])) < 1e-10,
        "physical endpoint and exact committed clock disagree",
    )
    kinematics = metadata["target_kinematics"]
    count = len(approach.anom_history)
    saved_q = np.asarray(kinematics["anomaly"], dtype=float)
    times = np.asarray(kinematics["physical_time"], dtype=float)
    states = np.asarray(kinematics["target_inertial_states"], dtype=float)
    quaternions = np.asarray(kinematics["inertial_quaternions"], dtype=float)
    rates = np.asarray(kinematics["body_angular_velocity"], dtype=float)
    _require(
        saved_q.shape == times.shape == (count,)
        and states.shape == (count, 6)
        and quaternions.shape == (count, 4)
        and rates.shape == (count, 3)
        and np.allclose(saved_q, approach.anom_history, atol=1e-12, rtol=0)
        and all(
            np.all(np.isfinite(value)) for value in (times, states, quaternions, rates)
        )
        and np.all(np.diff(times) > 0),
        "actual Cartesian target boundary is missing or misaligned",
    )
    point = clock.point(q)
    return CaptureTruth(
        float(q),
        times[-1],
        point.rate_s_inv,
        states[-1, :3],
        states[-1, 3:],
        quaternions[-1],
        rates[-1],
        np.asarray(point.rotation),
        par["mu"],
    )


terminal_contact_speed_record = TerminalContactAdmission()
