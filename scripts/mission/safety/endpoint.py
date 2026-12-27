"""endpoint.py: Proved fleet states from which a fallback route starts.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from fractions import Fraction
from functools import cached_property
from types import MappingProxyType

from orbexa.common.intervals import IntervalBox
from orbexa.control.fallback.fuel import FleetFuelBudget
from orbexa.control.fallback.refuge import (
    ControlContext,
    RefugeObservation,
    exact_record,
    fingerprint,
)
from orbexa.estimation.navigation.boxes import half_widths, midpoint
from orbexa.models.dynamics.reference_frame import exact
from orbexa.proofs.nonlinear import TargetEphemerisCertificate
from orbexa.proofs.reachability import FlowCertificate, HeldInputRequest


def _named(value, name):
    """Return (name, value) pairs from a mapping or an iterable of pairs.

    Raises ValueError if empty, if any name is not a nonblank string, or if names
    repeat; name appears in the message.
    """
    pairs = tuple(value.items()) if hasattr(value, "items") else tuple(value)
    if (
        not pairs
        or any(not isinstance(key, str) or not key.strip() for key, _ in pairs)
        or len({key for key, _ in pairs}) != len(pairs)
    ):
        raise ValueError("Complete distinct named " + name + " are required")
    return pairs


@dataclass(frozen=True)
class ProspectiveFleetEndpoint:
    """Full held-flow projection, never an acquired navigation observation.

    This study interface deliberately requires the complete declared global-input
    flows. Narrower command-dependent navigation flows cannot create a backup
    entry region. The owning runtime still admits the original flows and the
    resulting successor together before motion.
    """

    flows: object
    target_flow: TargetEphemerisCertificate
    observations: object
    contexts: object
    actuator_error_abs: object
    acceleration_disturbance: IntervalBox
    plant_fingerprint: str
    target_model_fingerprint: str
    clock_fingerprint: str
    frame_id: str = "reference-orbit-frame-v1"
    fuel_budget: FleetFuelBudget | None = None

    @classmethod
    def from_flows(
        cls,
        *,
        flows,
        target_flow,
        observations,
        contexts,
        actuator_error_abs,
        model,
        clock,
        acceleration_disturbance=None,
        fuel_budget=None,
    ):
        """Build an endpoint using the identities of model and clock.

        actuator_error_abs is the input error per axis (m/rad^2) that the fallback
        plans cover.
        acceleration_disturbance defaults to the zero point box. Raises as __post_init__
        does, or if the clock domain does not contain [start_q, end_q].
        """
        value = cls(
            flows,
            target_flow,
            observations,
            contexts,
            actuator_error_abs,
            IntervalBox.point((0, 0, 0))
            if acceleration_disturbance is None
            else acceleration_disturbance,
            model.fingerprint,
            model.target_fingerprint,
            clock.fingerprint,
            fuel_budget=fuel_budget,
        )
        clock.check_domain((value.start_q, value.end_q))
        return value

    def __post_init__(self):
        """Validate the flows, target hold, contexts and observations.

        Normalizes flows, observations and contexts to name pairs for one fleet. The
        target hold must be a proved same-model, same-clock ephemeris of positive width
        with a complete physical-time chain. Each flow must be proved, match its
        context, contain its observation and use the declared held-input request with a
        half-width of at least actuator_error_abs on every axis. Raises ValueError (TypeError for wrong
        types) on any mismatch.
        """
        for name in ("flows", "observations", "contexts"):
            object.__setattr__(self, name, _named(getattr(self, name), name))
        bound = tuple(map(exact, self.actuator_error_abs))
        object.__setattr__(self, "actuator_error_abs", bound)
        ids = tuple(key for key, _ in self.contexts)
        if not ids or any(
            set(dict(getattr(self, name))) != set(ids)
            for name in ("flows", "observations")
        ):
            raise ValueError(
                "A prospective study successor requires the complete same declared fleet"
            )
        if (
            not isinstance(self.acceleration_disturbance, IntervalBox)
            or self.acceleration_disturbance.dimension != 3
        ):
            raise ValueError(
                "Prospective acceleration disturbance needs three exact components"
            )
        target = self.target_flow
        if (
            not isinstance(target, TargetEphemerisCertificate)
            or not target.proven
            or target.model != "nonlinear-target-ephemeris-v1"
            or target.frame != "inertial-cartesian-si-v1"
            or target.start_anomaly[0] != target.start_anomaly[1]
            or target.hold_width[0] != target.hold_width[1]
            or target.hold_width[0] <= 0
            or target.model_bounds.get("target_model_fingerprint")
            != self.target_model_fingerprint
            or target.model_bounds.get("clock_fingerprint") != self.clock_fingerprint
        ):
            raise ValueError(
                "Prospective endpoint requires a complete exact same-model target hold"
            )
        target.check_structure()
        for name in (
            "physical_time_initial",
            "physical_time_endpoint",
            "physical_time_swept",
        ):
            box = getattr(target, name)
            if not isinstance(box, IntervalBox) or box.dimension != 1:
                raise ValueError(
                    "Prospective target requires its full physical-time projection"
                )
        if (
            not target.physical_time_swept.contains(target.physical_time_initial)
            or not target.physical_time_swept.contains(target.physical_time_endpoint)
            or len(target.segment_time_boxes) != len(target.segments)
            or any(
                not isinstance(box, IntervalBox)
                or box.dimension != 1
                or not target.physical_time_swept.contains(box)
                for box in target.segment_time_boxes
            )
        ):
            raise ValueError("Prospective target physical-time chain is incomplete")
        expected_target_request = {
            "initial_state": target.initial_state.as_dict(),
            "start_anomaly": tuple(map(str, target.start_anomaly)),
            "hold_width": tuple(map(str, target.hold_width)),
            "physical_time_initial": target.physical_time_initial.as_dict(),
        }
        if target.request != expected_target_request:
            raise ValueError(
                "Prospective target request differs from its proved initial/time boxes"
            )
        target_id = target.fingerprint
        contexts, observations = dict(self.contexts), dict(self.observations)
        if self.fuel_budget is not None:
            if type(self.fuel_budget) is not FleetFuelBudget:
                raise TypeError("Prospective resources need an exact FleetFuelBudget")
            for context in contexts.values():
                self.fuel_budget.check_context(ids, self.end_q, context.fuel_domain_id)
        for key, flow in self.flows:
            context, observation = contexts[key], observations[key]
            if not isinstance(context, ControlContext) or not isinstance(
                observation, RefugeObservation
            ):
                raise TypeError(
                    "Prospective flow sources need typed controller contexts and observations"
                )
            if (
                context.parameter_set_id != self.plant_fingerprint
                or context.target_model_id != self.target_model_fingerprint
                or context.clock_id != self.clock_fingerprint
                or context.frame != self.frame_id
                or context.model_id != "nonlinear-reference-relative-v1"
                or observation.q != self.start_q
                or observation.clock_id != self.clock_fingerprint
                or observation.frame != self.frame_id
                or observation.sensor_id != context.sensor_id
            ):
                raise ValueError(
                    "Prospective context/observation model, sensor, frame or exact clock changed"
                )
            if (
                not isinstance(flow, FlowCertificate)
                or not flow.proven
                or flow.start_anomaly != target.start_anomaly
                or flow.hold_width != target.hold_width
                or flow.model != context.model_id
                or flow.frame != context.frame
                or flow.model_bounds.get("plant_fingerprint") != self.plant_fingerprint
                or flow.model_bounds.get("target_model_fingerprint")
                != self.target_model_fingerprint
                or flow.model_bounds.get("clock_fingerprint") != self.clock_fingerprint
                or flow.model_bounds.get("target_flow_fingerprint") != target_id
            ):
                raise ValueError(
                    "Prospective full relative flow is unresolved, stale or from another model/frame/clock"
                )
            flow.check_structure()
            if not flow.initial_state.contains(observation.state_enclosure):
                raise ValueError(
                    "Prospective flow omits part of its retained source observation"
                )
            raw = flow.request.get("held_input", {})
            applied = IntervalBox(
                raw.get("exact_lower", ()), raw.get("exact_upper", ())
            )
            if applied.dimension != 3 or any(
                (hi - lo) / 2 < least
                for lo, hi, least in zip(applied.lower, applied.upper, bound)
            ):
                raise ValueError(
                    "Prospective successors require the input uncertainty that the fallback plans cover"
                )
            request = HeldInputRequest(
                flow.initial_state,
                applied,
                target.start_anomaly,
                target.hold_width,
                self.acceleration_disturbance,
            )
            if flow.request != request.as_dict():
                raise ValueError(
                    "Prospective flow request or additional disturbance changed"
                )

    @property
    def start_q(self):
        """Return the exact start of the target hold on the reference clock."""
        return self.target_flow.start_anomaly[0]

    @property
    def hold_width(self):
        """Return the exact hold width on the reference clock."""
        return self.target_flow.hold_width[0]

    @property
    def end_q(self):
        """Return the exact end of the hold, start_q plus hold_width."""
        return self.start_q + self.hold_width

    @property
    def ids(self):
        """Return the agent names in context order."""
        return tuple(key for key, _ in self.contexts)

    @property
    def endpoint_boxes(self):
        """Return a read-only mapping from agent name to its flow endpoint box."""
        return MappingProxyType({key: flow.endpoint for key, flow in self.flows})

    @cached_property
    def fingerprint(self):
        """Return the cached digest of the record without the full flows."""
        return fingerprint(self.as_dict(include_flows=False, include_identity=False))

    def as_dict(self, *, include_flows=True, include_identity=True):
        """Return a record of the projection.

        include_flows adds the full flows, target flow, source observations and
        contexts; include_identity adds the identity fingerprint.
        """
        result = {
            "method": "complete-global-held-flow-projection-v1",
            "exact_start_q": str(self.start_q),
            "exact_end_q": str(self.end_q),
            "hold_width": str(self.hold_width),
            "plant_fingerprint": self.plant_fingerprint,
            "target_model_fingerprint": self.target_model_fingerprint,
            "clock_fingerprint": self.clock_fingerprint,
            "frame_id": self.frame_id,
            "flow_ids": tuple((key, flow.fingerprint) for key, flow in self.flows),
            "target_flow_id": self.target_flow.fingerprint,
            "observation_ids": tuple(
                (key, value.fingerprint) for key, value in self.observations
            ),
            "context_ids": tuple(
                (key, value.fingerprint) for key, value in self.contexts
            ),
            "endpoint_boxes": {
                key: box.as_dict() for key, box in self.endpoint_boxes.items()
            },
            "target_endpoint": self.target_flow.endpoint.as_dict(),
            "physical_time_endpoint": self.target_flow.physical_time_endpoint.as_dict(),
            "acceleration_disturbance": self.acceleration_disturbance.as_dict(),
            "global_actuator_error_abs": tuple(map(str, self.actuator_error_abs)),
            "scope": "Prospective proved endpoint sets; no future sensor packet or navigation observation is asserted",
        }
        if self.fuel_budget is not None:
            result.update(
                fuel_budget=self.fuel_budget.as_dict(),
                fuel_budget_id=self.fuel_budget.fingerprint,
            )
        if include_identity:
            result["identity"] = self.fingerprint
        if include_flows:
            result.update(
                flows={key: flow.as_dict() for key, flow in self.flows},
                target_flow=self.target_flow.as_dict(),
                source_observations=exact_record(self.observations),
                source_contexts=exact_record(self.contexts),
            )
        return result


@dataclass(frozen=True)
class FleetInitialSet:
    """States of the fleet and the target at which a fallback route starts.

    ``exact_event_q`` is the anomaly (rad). ``relative_state_box_by_agent`` encloses
    each chaser (m, m/rad), ``target_ephemeris_box`` the target and
    ``physical_time_box`` the physical time (s). ``source_kind`` and ``source_id`` name
    the navigation estimate or the projection behind the boxes, and
    ``acceleration_disturbance`` bounds an additional acceleration (m/rad^2).
    """

    exact_event_q: Fraction
    relative_state_box_by_agent: Mapping[str, IntervalBox]
    target_ephemeris_box: IntervalBox
    physical_time_box: IntervalBox
    frame_id: str
    source_kind: str
    source_id: str
    acceleration_disturbance: IntervalBox = field(
        default_factory=lambda: IntervalBox.point((0, 0, 0))
    )

    @classmethod
    def observed(cls, estimate):
        """Return the initial set of the current navigation estimate."""
        return cls(
            exact(estimate.exact_event_q),
            dict(estimate.relative_state_box_by_agent),
            estimate.target_ephemeris_box,
            estimate.physical_time_box,
            estimate.frame_id,
            "CURRENT_NAVIGATION_PRIOR",
            estimate.fingerprint,
        )

    @classmethod
    def projected(cls, projection):
        """Return the initial set at the end of a ProspectiveFleetEndpoint."""
        return cls(
            projection.end_q,
            dict(projection.endpoint_boxes),
            projection.target_flow.endpoint,
            projection.target_flow.physical_time_endpoint,
            projection.frame_id,
            "PROVED_FULL_PERFORMANCE_ENDPOINT",
            projection.fingerprint,
            projection.acceleration_disturbance,
        )

    @classmethod
    def ahead(cls, plan, estimate, target_flow, acceleration_disturbance, unmeasured):
        """Return where a stored plan leads the fleet, for planning ahead of the motion.

        The boxes lie around the references of ``plan`` at the end of ``target_flow``, a
        proved flow from the current estimate, and are as wide as the boxes of that
        estimate. ``unmeasured`` gives the boxes to which the plan leads the chasers that
        get no measurement until then. All boxes forecast a later observation and prove
        nothing about it, so a plan built from them must be entered with the real one.
        """
        q = target_flow.start_anomaly[0] + target_flow.hold_width[0]
        boxes = {}
        for key, controller in plan.segment_at(q).controllers:
            if key in unmeasured:
                boxes[key] = unmeasured[key]
                continue
            reference = controller.reference_at(q)
            box = estimate.relative_state_box_by_agent[key]
            boxes[key] = IntervalBox.from_center_radius(
                (*reference.position, *reference.velocity),
                [(high - low) / 2 for low, high in zip(box.lower, box.upper)],
            )
        return cls(
            q,
            boxes,
            target_flow.endpoint,
            target_flow.physical_time_endpoint,
            estimate.frame_id,
            "STORED_PLAN_REFERENCE",
            fingerprint(
                {
                    "plan": plan.fingerprint,
                    "estimate": estimate.fingerprint,
                    "exact_q": str(q),
                }
            ),
            acceleration_disturbance,
        )

    @cached_property
    def centers(self):
        """Return the floating-point midpoint state of every chaser."""
        return {
            key: midpoint(box) for key, box in self.relative_state_box_by_agent.items()
        }

    @cached_property
    def half_widths(self):
        """Return the largest half-width of the chaser boxes per state component."""
        boxes = self.relative_state_box_by_agent.values()
        return tuple(map(max, *(half_widths(box) for box in boxes), (0.0,) * 6))

    @cached_property
    def disturbance_abs(self):
        """Return the largest additional acceleration per axis (m/rad^2)."""
        box = self.acceleration_disturbance
        return tuple(max(abs(lo), abs(hi)) for lo, hi in zip(box.lower, box.upper))

    def as_dict(self):
        """Return the exact record that a proof witness keeps."""
        return {
            "source_kind": self.source_kind,
            "source_id": self.source_id,
            "exact_q": str(self.exact_event_q),
            "relative_state_boxes": {
                key: box.as_dict()
                for key, box in self.relative_state_box_by_agent.items()
            },
            "target_box": self.target_ephemeris_box.as_dict(),
            "physical_time_box": self.physical_time_box.as_dict(),
        }
