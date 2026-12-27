"""planner.py: Prepare proved fleet fallback plans from navigation snapshots.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from orbexa.control.fallback.fuel import FleetFuelBudget
from orbexa.control.fallback.runtime import FleetAdmissionRuntime
from orbexa.mission.safety.endpoint import FleetInitialSet, ProspectiveFleetEndpoint
from orbexa.mission.safety.forecast import FallbackForecaster
from orbexa.mission.safety.reuse import RuntimeReuse
from orbexa.mission.safety.routes import FarRoutes, LeavingRoutes, NearRoutes
from orbexa.mission.safety.search import RefugeSearch, RefugeSearchRefusal
from orbexa.mission.safety.witness import PreparedRefuge
from orbexa.models.dynamics.reference_frame import exact


class NonlinearSafetyPlanner:
    """Prepare fallback plans; installing one stays with the fleet runtime.

    ``forecaster`` encloses the target motion, ``search`` proves the first possible
    route and ``retain_runtime`` checks an installed plan at the start of an update.
    """

    def __init__(self, setting, *, encloser, attitude_encloser):
        """Store the SafetySetting and build the forecast, search and reuse services.

        Inputs: ``encloser`` encloses the target and relative flows and
        ``attitude_encloser`` the target attitude.
        """
        self.setting = setting
        self.forecaster = FallbackForecaster(setting, encloser, attitude_encloser)
        self.search = RefugeSearch(setting, self.forecaster)
        self.retain_runtime = RuntimeReuse(setting)

    def prepare(
        self, estimate, *, flow_provider, remaining_fuel=None, certificate_sink=None
    ):
        """Prove a fallback plan from the current estimate and start its runtime.

        Inputs: ``flow_provider`` proves held flows for the runtime. ``remaining_fuel``
        maps each chaser to its fuel (kg); None assumes the declared reserve.
        ``certificate_sink`` receives the complete witness when given.
        Outputs: (FleetAdmissionRuntime, record). Raises ValueError for an unusable
        estimate and RefugeSearchRefusal when no route is proved.
        """
        setting = self.setting
        setting.require_estimate(estimate)
        initial = FleetInitialSet.observed(estimate)
        budget = (
            None
            if remaining_fuel is None
            else FleetFuelBudget(
                initial.exact_event_q, remaining_fuel, setting.propulsion.fingerprint
            )
        )
        result = self.search(initial, estimate, self._routes(initial, estimate), budget)
        runtime = FleetAdmissionRuntime(
            result.plan,
            setting.observations(estimate),
            flow_provider=flow_provider,
            remaining_fuel=remaining_fuel,
            performance_resource_bound=setting.propulsion.callback(setting.clock),
        )
        prepared = PreparedRefuge(setting, initial, estimate, result, budget)
        return runtime, prepared.publish(certificate_sink)

    def prepare_successor(
        self,
        projection,
        *,
        sensing_prior,
        certificate_sink,
        planned_path=None,
        accept=None,
    ):
        """Prove the fallback that a performance hold leaves behind.

        The plan starts at the proved endpoints of the hold and is not installed here.
        The current estimate supplies the target pose and the sensor identities only;
        no later observation is assumed.

        Inputs: ``projection`` is a ProspectiveFleetEndpoint of the estimate
        ``sensing_prior``. ``certificate_sink`` receives the complete witness.
        ``planned_path`` is the PlannedFleetPath that the routes follow first, if any,
        and ``accept`` the additional condition for chasers without measurements.
        Outputs: (FleetFallbackPlan, record). Raises TypeError for another projection
        type, ValueError when the projection does not start from this estimate and
        setting, and RefugeSearchRefusal when no route is proved.
        """
        self.setting.require_estimate(sensing_prior)
        self._require_projection(projection, sensing_prior)
        initial = FleetInitialSet.projected(projection)
        budget = projection.fuel_budget
        result = self._search(initial, sensing_prior, planned_path, budget, accept)
        prepared = PreparedRefuge(
            self.setting, initial, sensing_prior, result, budget, projection
        )
        return result.plan, prepared.publish(certificate_sink)

    def prepare_ahead(
        self,
        runtime,
        initial,
        estimate,
        *,
        planned_path=None,
        certificate_sink=None,
        accept=None,
        beyond=None,
    ):
        """Prove a plan that starts where a runtime is or where its plan will lead.

        The proof holds for every state in the entry region of the new plan. Only the
        observation at its start can show that the fleet is there, so the caller offers
        the plan to ``FleetAdmissionRuntime.exchange`` at that time.

        Inputs: ``initial`` is ``FleetInitialSet.ahead`` of the active plan, or
        ``FleetInitialSet.observed`` for a plan that starts now, and ``estimate`` the
        current navigation estimate. ``planned_path`` is the PlannedFleetPath that the
        routes follow first, if any. ``certificate_sink`` receives the complete witness
        when given. ``accept`` is the additional condition for chasers without
        measurements and ``beyond`` the anomaly (rad) that a refused plan must reach.
        Outputs: (FleetFallbackPlan, record). Raises ValueError for an unusable estimate
        or spent fuel and RefugeSearchRefusal when no route is proved.
        """
        self.setting.require_estimate(estimate)
        active = runtime.active_fallback
        now = active.remaining_fuel(runtime.q)
        later = active.remaining_fuel(initial.exact_event_q)
        budget = FleetFuelBudget(
            initial.exact_event_q,
            {
                key: fuel - (now[key] - later[key])
                for key, fuel in runtime.remaining_fuel.items()
            },
            self.setting.propulsion.fingerprint,
        )
        result = self._search(initial, estimate, planned_path, budget, accept, beyond)
        prepared = PreparedRefuge(self.setting, initial, estimate, result, budget)
        return result.plan, prepared.publish(certificate_sink)

    def path_limits(self, initial, estimate):
        """Return the PathLimits of a path that starts at an initial set, or None."""
        return self._routes(initial, estimate).path_limits()

    def _search(self, initial, estimate, path, budget, accept, beyond=None):
        """Return the RefugeSearchResult for a fleet with or without measurements.

        ``accept`` is given when a chaser has none. A fleet near the target then tries
        to leave it before it tries to turn with it. If ``accept`` refuses every plan of
        both families, the one that it refused last along the flight is returned,
        provided that this was after the anomaly ``beyond`` (rad). The other arguments
        are those of the RefugeSearch. Raises RefugeSearchRefusal when no plan is left.
        """
        families, attempts = [self._routes(initial, estimate, path)], []
        reach, result = beyond, None
        if accept is not None and isinstance(families[0], NearRoutes):
            families.insert(0, LeavingRoutes(self.setting, initial, estimate, path))
        for routes in families:
            try:
                result = self.search(initial, estimate, routes, budget, accept)
            except RefugeSearchRefusal as refusal:
                attempts += refusal.attempts
                if None not in (reach, refusal.longest) and refusal.longest[0] > reach:
                    reach, result = refusal.longest
            else:
                attempts += result.attempts
                break
        if result is None:
            raise RefugeSearchRefusal(initial, attempts)
        return replace(result, attempts=tuple(attempts))

    def _routes(self, initial, estimate, path=None):
        """Return the near family when the whole fleet is close, else the far one."""
        radius = self.setting.target_proximity.comparison_radius_m
        if all(
            np.linalg.norm(state[:3]) < radius for state in initial.centers.values()
        ):
            return NearRoutes(self.setting, initial, estimate, path)
        return FarRoutes(self.setting, initial, path)

    def _require_projection(self, projection, estimate):
        """Raise unless a projection starts at an estimate with this setting."""
        if not isinstance(projection, ProspectiveFleetEndpoint):
            raise TypeError("A complete typed prospective fleet endpoint is required")
        setting = self.setting
        if (
            projection.plant_fingerprint != setting.model.fingerprint
            or projection.target_model_fingerprint != setting.model.target_fingerprint
            or projection.clock_fingerprint != setting.clock.fingerprint
            or projection.frame_id != estimate.frame_id
            or projection.start_q != exact(estimate.exact_event_q)
            or set(projection.ids) != set(estimate.relative_state_box_by_agent)
            or projection.target_flow.initial_state != estimate.target_ephemeris_box
            or projection.target_flow.physical_time_initial
            != estimate.physical_time_box
        ):
            raise ValueError(
                "Prospective endpoint is not projected from this exact current navigation target/time prior"
            )
        identities = setting.identities(projection.frame_id)
        if any(
            getattr(context, name) != value
            for _, context in projection.contexts
            for name, value in identities.items()
        ):
            raise ValueError(
                "Prospective endpoint changed sensor, actuator, geometry or fuel hardware"
            )
