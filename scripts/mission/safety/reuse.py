"""reuse.py: Check that an installed fallback still covers the next update.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from orbexa.control.fallback.refuge import _absbox, exact_record, fingerprint
from orbexa.control.fallback.runtime import FleetAdmissionRuntime
from orbexa.mission.safety.drift import NonlinearZeroDriftBounds
from orbexa.models.dynamics.reference_frame import exact


class RuntimeReuse:
    """Confirm a committed runtime against the current estimate and setting.

    The check never grants fresh entry, replaces the plan or advances its clock or fuel
    ledger. A new observation box may protrude from the tube, but it must stay
    consistent with the tube and within the sensing error of the original proof.
    """

    def __init__(self, setting):
        """Store the SafetySetting that the runtime has to match."""
        self.setting = setting

    def __call__(
        self, runtime, estimate, *, width, flow_provider, certificate_sink=None
    ):
        """Return the record of a runtime that covers ``width`` (rad) from now.

        Inputs: ``flow_provider`` is the provider the runtime was installed with.
        ``certificate_sink`` receives the record when given.
        Raises ValueError if the clock, fleet, geometry, plant, sensor, actuator, fuel
        or disturbance source of the runtime differs, or its route ends too early, and
        TypeError for another runtime type or a provider that is not callable.
        """
        self.setting.require_estimate(estimate)
        q, end = self._scope(runtime, estimate, exact(width), flow_provider)
        plan = runtime.active_fallback
        self._check_geometry(plan, estimate.frame_id)
        self._check_controllers(runtime, plan, estimate.frame_id)
        needed = self._check_fuel(runtime, plan, q)
        observations = self.setting.observations(estimate)
        for key, controller in plan.segment_at(q).controllers:
            controller.observation_box(observations[key], q)
        record = {
            "kind": "fallback_reuse",
            "status": "REUSED",
            "exact_start": str(q),
            "exact_required_end": str(end),
            "coverage_end": str(plan.certificate.end),
            "active_plan_id": plan.fingerprint,
            "source_plan_id": plan.certificate.source_plan_id,
            "navigation_id": estimate.fingerprint,
            "model_id": self.setting.model.fingerprint,
            "clock_id": self.setting.clock.fingerprint,
            "remaining_fuel": exact_record(runtime.remaining_fuel),
            "required_remaining_fuel": exact_record(needed),
            "new_installation": False,
            "full_witness_archived": False,
        }
        identity = fingerprint(record)
        if certificate_sink is not None:
            certificate_sink(dict(identity=identity, **record))
        return dict(
            record,
            reuse_record_id=identity,
            reuse_record_archived=certificate_sink is not None,
            archived_witness_id=identity if certificate_sink is not None else None,
        )

    def _scope(self, runtime, estimate, width, flow_provider):
        """Return the start and end anomaly after checking clock, fleet and sources."""
        if any(
            value != self.setting.sensor_id for value in estimate.sensor_fingerprints
        ):
            raise ValueError(
                "Reusable runtime navigation sensor-source declaration changed"
            )
        if not isinstance(runtime, FleetAdmissionRuntime) or not callable(
            flow_provider
        ):
            raise TypeError(
                "Retaining fallback needs its existing typed runtime and actual flow provider"
            )
        q = exact(estimate.exact_event_q)
        if width <= 0 or runtime.q != q or runtime._pending is not None:
            raise ValueError(
                "Reusable runtime has a stale clock, pending decision or nonpositive requested scope"
            )
        if runtime.flow_provider != flow_provider:
            raise ValueError("Reusable runtime flow-provider source changed")
        plan = runtime.active_fallback
        if (
            not plan.certificate.admissible
            or set(plan.ids) != set(estimate.relative_state_box_by_agent)
            or not plan.certificate.start <= q < q + width <= plan.certificate.end
        ):
            raise ValueError(
                "Reusable runtime lacks a complete fleet or the entire requested finite scope"
            )
        self.setting.clock.check_domain((q, q + width))
        return q, q + width

    def _check_geometry(self, plan, frame):
        """Raise ValueError unless the plan's geometry declaration is the current one."""
        occupied = plan.geometry_oracle.occupied_provider
        expected = self.setting.oracle(occupied, plan.ids, frame)
        if plan.geometry_oracle.fingerprint != expected.fingerprint:
            raise ValueError(
                "Reusable runtime physical geometry, frame/clock or clearance declaration changed"
            )

    def _check_controllers(self, runtime, plan, frame):
        """Raise ValueError unless every controller keeps its declared sources."""
        setting, disturbance = self.setting, runtime.acceleration_disturbance
        if disturbance.dimension != 3:
            raise ValueError("Reusable runtime acceleration-disturbance domain changed")
        extra = _absbox(disturbance)
        actuator = tuple(map(exact, setting.actuator_error_abs))
        identities = setting.identities(frame)
        for segment in plan.segments:
            for _, controller in segment.controllers:
                spec = controller.certificate.spec
                drift = controller.builder.drift_bounds_provider
                if (
                    not isinstance(drift, NonlinearZeroDriftBounds)
                    or any(
                        getattr(spec.context, name) != value
                        for name, value in identities.items()
                    )
                    or spec.maximum_hold not in setting.maximum_holds
                    or spec.input_limits != setting.input_limits
                    or spec.actuator_error_abs != actuator
                    or spec.available_fuel != setting.propulsion.available_fuel_kg
                ):
                    raise ValueError(
                        "Reusable runtime plant/sensor/actuator/fuel/input or sampled-hold declaration changed"
                    )
                drift.verify_certificate_source(controller.certificate, extra)

    @staticmethod
    def _check_fuel(runtime, plan, q):
        """Return the fuel of the remaining route (kg) after checking the ledger."""
        if set(runtime.remaining_fuel) != set(plan.ids):
            raise ValueError("Reusable runtime fuel ledger omitted a fleet member")
        needed = plan.remaining_fuel(q)
        if any(
            exact(runtime.remaining_fuel[key]) < value for key, value in needed.items()
        ):
            raise ValueError(
                "Reusable runtime lacks fuel for its complete remaining finite route"
            )
        return needed
