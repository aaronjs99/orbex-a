"""forecast.py: Target motion, occupied volume and drift behind a fallback search.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass
from fractions import Fraction

from orbexa.control.fallback.geometry import FleetGeometryOracle
from orbexa.mission.safety.drift import NonlinearZeroDriftBounds
from orbexa.mission.safety.geometry import (
    AnyProperTargetPose,
    AttitudePoseBoundsProvider,
    CompositeOccupiedBoundsProvider,
)
from orbexa.mission.safety.providers import FixedProofProvider
from orbexa.models.dynamics.reference_frame import exact
from orbexa.proofs.attitude import _SOURCE_SHA256 as ATTITUDE_SOURCE_SHA256
from orbexa.proofs.attitude import MODEL as ATTITUDE_MODEL
from orbexa.proofs.nonlinear import _SOURCE_SHA256 as TARGET_SOURCE_SHA256
from orbexa.proofs.nonlinear import TargetEphemerisCertificate
from orbexa.proofs.reachability import EnclosureStatus


class ForecastRefusal(ValueError):
    """A target or attitude enclosure did not reach the end of its request."""


@dataclass(frozen=True)
class FallbackForecast:
    """Proof inputs for every fallback route that ends by ``end`` (rad).

    ``target_flow`` starts at the initial set of the search. ``attitude`` continues the
    current pose estimate along ``attitude_target``; both are None when the geometry
    allows any target orientation. ``oracle`` answers the separation queries and
    ``drift`` the dynamics queries of a route proof.
    """

    end: Fraction
    target_flow: TargetEphemerisCertificate
    attitude: object | None
    attitude_target: TargetEphemerisCertificate | None
    oracle: FleetGeometryOracle
    drift: NonlinearZeroDriftBounds

    def covers(self, end, observed_pose):
        """Return True if a route to ``end`` can use this forecast."""
        return end <= self.end and (self.attitude is not None or not observed_pose)

    def as_dict(self):
        """Return the complete flows for a proof witness."""
        return {
            "target": self.target_flow.as_dict(),
            "attitude": None if self.attitude is None else self.attitude.as_dict(),
            "attitude_target": None
            if self.attitude_target is None
            else self.attitude_target.as_dict(),
        }


class FallbackForecaster:
    """Enclose the target from a navigation estimate up to the end of a route."""

    def __init__(self, setting, encloser, attitude_encloser):
        """Store the setting and the flow enclosers of the target and its attitude."""
        self.setting = setting
        self.encloser, self.attitude_encloser = encloser, attitude_encloser

    def target(self, source, width):
        """Return the proved target ephemeris over ``width`` (rad).

        Inputs: ``source`` is a navigation estimate or a FleetInitialSet and supplies
        the anomaly, the target box and the physical-time box.
        Raises ForecastRefusal when the enclosure stays unresolved, and ValueError when
        it is unavailable or its request, model, clock or backend source differ.
        """
        model, clock = self.setting.model, self.setting.clock
        q, width = exact(source.exact_event_q), exact(width)
        value = self.encloser.enclose_target(
            source.target_ephemeris_box,
            (q, q),
            (width, width),
            model,
            clock,
            source.physical_time_box,
        )
        if (
            not isinstance(value, TargetEphemerisCertificate)
            or value.model != "nonlinear-target-ephemeris-v1"
            or value.frame != "inertial-cartesian-si-v1"
            or value.start_anomaly != (q, q)
            or value.hold_width != (width, width)
            or value.initial_state != source.target_ephemeris_box
            or value.physical_time_initial != source.physical_time_box
            or value.model_bounds.get("backend_source_sha256") != TARGET_SOURCE_SHA256
            or value.model_bounds.get("target_model_fingerprint")
            != model.target_fingerprint
            or value.model_bounds.get("clock_fingerprint") != clock.fingerprint
        ):
            raise ValueError(
                "Nonlinear safety target forecast source, model, request or clock changed"
            )
        self._require_proof(value, "Nonlinear safety target forecast")
        return value

    def attitude(self, estimate, target):
        """Return the proved attitude flow of the current pose along a target flow.

        Raises ForecastRefusal and ValueError as ``target`` does.
        """
        model, clock = self.setting.model, self.setting.clock
        value = self.attitude_encloser.enclose(
            estimate.target_orientation_matrix,
            estimate.target_orientation_operator_error,
            estimate.target_angular_velocity_box,
            target,
            self.setting.design.geometry.metadata["mass_properties"]["inertia_kg_m2"],
            model,
            clock,
        )
        expected = {
            "source_sha256": ATTITUDE_SOURCE_SHA256,
            "model": ATTITUDE_MODEL,
            "quaternion_order": "xyzw",
            "plant_fingerprint": model.fingerprint,
            "target_model_fingerprint": model.target_fingerprint,
            "clock_fingerprint": clock.fingerprint,
            "target_flow_fingerprint": target.fingerprint,
        }
        if any(value.context.get(name) != item for name, item in expected.items()):
            raise ValueError(
                "Nonlinear refuge pose source, model, quaternion order or clock changed"
            )
        self._require_proof(value, "Nonlinear refuge pose forecast")
        return value

    def __call__(self, initial, estimate, end, *, observed_pose):
        """Return the FallbackForecast from an initial set to the anomaly ``end``.

        A projected initial set has no pose observation of its own. With
        ``observed_pose`` the attitude therefore continues from the current estimate
        over the whole intervening motion.
        """
        q, now = initial.exact_event_q, exact(estimate.exact_event_q)
        target_flow = self.target(initial, end - q)
        identities = {
            "geometry_id": self.setting.design.geometry.fingerprint,
            "target_model_id": self.setting.model.target_fingerprint,
            "frame": initial.frame_id,
            "clock_id": self.setting.clock.fingerprint,
        }
        attitude = attitude_target = None
        if observed_pose:
            attitude_target = (
                target_flow if now == q else self.target(estimate, end - now)
            )
            attitude = self.attitude(estimate, attitude_target)
            pose = AttitudePoseBoundsProvider(
                FixedProofProvider(attitude), **identities
            )
        else:
            pose = AnyProperTargetPose(**identities)
        return FallbackForecast(
            end,
            target_flow,
            attitude,
            attitude_target,
            self.setting.oracle(
                CompositeOccupiedBoundsProvider(self.setting.design.geometry, pose),
                tuple(initial.relative_state_box_by_agent),
                initial.frame_id,
            ),
            NonlinearZeroDriftBounds(
                model=self.setting.model,
                clock=self.setting.clock,
                target_provider=FixedProofProvider(target_flow),
                maximum_width=".001",
                extra_acceleration_abs=initial.disturbance_abs,
            ),
        )

    @staticmethod
    def _require_proof(value, name):
        """Raise ForecastRefusal for an unresolved flow, ValueError for any other."""
        if not value.proven:
            unresolved = value.status == EnclosureStatus.UNRESOLVED
            raise (ForecastRefusal if unresolved else ValueError)(
                f"{name} {'unresolved' if unresolved else 'unavailable'}: {value.reason}"
            )
