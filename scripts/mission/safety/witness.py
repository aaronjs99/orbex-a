"""witness.py: Compact record and complete proof witness of a prepared fallback plan.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass

from orbexa.control.fallback.fuel import FleetFuelBudget
from orbexa.control.fallback.refuge import exact_record, fingerprint
from orbexa.estimation.navigation.records import NavigationEstimate
from orbexa.mission.safety.endpoint import FleetInitialSet, ProspectiveFleetEndpoint
from orbexa.mission.safety.search import RefugeSearchResult
from orbexa.mission.safety.setting import SafetySetting

_KINDS = {
    "CURRENT_NAVIGATION_PRIOR": "fallback_installation",
    "PROVED_FULL_PERFORMANCE_ENDPOINT": "fallback_successor",
    "STORED_PLAN_REFERENCE": "fallback_ahead",
}


@dataclass(frozen=True)
class PreparedRefuge:
    """A proved fallback plan with everything its proof was built from.

    ``projection`` is set for the successor of a performance hold and None for a plan
    that starts at the current navigation estimate or ahead of it.
    """

    setting: SafetySetting
    initial: FleetInitialSet
    estimate: NavigationEstimate
    result: RefugeSearchResult
    budget: FleetFuelBudget | None = None
    projection: ProspectiveFleetEndpoint | None = None

    def publish(self, sink=None):
        """Archive the witness and return the compact record.

        Inputs: ``sink`` receives the witness with its identity; None archives nothing.
        """
        record = self._record()
        if sink is not None:
            witness = self._witness()
            identity = fingerprint(witness)
            sink(dict(identity=identity, **witness))
            record.update(archived_witness_id=identity, full_witness_archived=True)
        return record

    def _shared(self):
        """Return the fields that the record and the witness have in common."""
        proximity = self.setting.target_proximity
        fields = {
            "kind": _KINDS[self.initial.source_kind],
            "exact_start": str(self.initial.exact_event_q),
            "route": self.result.route.as_dict(),
            "laws": exact_record(self.result.laws.members),
            "tube_growth": self._growth(),
        }
        if self.projection is not None:
            fields["projection_id"] = self.projection.fingerprint
        if self.budget is not None:
            fields["fuel_budget"] = self.budget.as_dict()
        if not proximity.legacy_default:
            fields["target_proximity"] = proximity.as_dict()
        return fields

    def _growth(self):
        """Return the start and the factor of every step of the proved tubes' growth.

        The proof can cap the growth that the search proposed, so the factors come from
        the segments of the plan.
        """
        steps, reached = [], 1
        key, law = next(iter(self.result.laws.members.items()))
        for segment in self.result.plan.segments:
            tube = dict(segment.controllers)[key].certificate.spec
            factor = tube.omega[0] / law.omega[0]
            if factor != reached:
                steps.append([str(segment.start), str(factor)])
                reached = factor
        return steps

    def _record(self):
        """Return the compact record; the witness holds the proof behind it."""
        plan, forecast = self.result.plan, self.result.forecast
        certificate = plan.certificate
        refused = Counter()
        for attempt in self.result.attempts:
            refused[attempt["status"], attempt["reason"]] += attempt.get("routes", 1)
        return {
            **self._shared(),
            "status": "CONDITIONAL_PROVEN",
            "scope": "Proved plan; only the fleet runtime installs it",
            "plan": {
                "identity": plan.fingerprint,
                "start": str(certificate.start),
                "end": str(certificate.end),
                "terminal_holding_start": str(certificate.terminal_holding_start),
                "windows": len(plan.segments),
                "required_fuel": exact_record(certificate.required_fuel),
                "method": certificate.method,
            },
            "forecast_end_q": str(forecast.end),
            "target_flow_fingerprint": forecast.target_flow.fingerprint,
            "attitude_flow_fingerprint": None
            if forecast.attitude is None
            else forecast.attitude.fingerprint,
            "observation_packet_ids": list(self.estimate.packet_ids[-32:]),
            "initial_set_source_kind": self.initial.source_kind,
            "initial_set_source_id": self.initial.source_id,
            "refused_routes": [
                {"status": status, "reason": reason, "count": count}
                for (status, reason), count in refused.items()
            ],
            "archived_witness_id": None,
            "full_witness_archived": False,
        }

    def _witness(self):
        """Return every certificate, reference and source of the proof."""
        setting, plan = self.setting, self.result.plan
        certificates = (
            controller.certificate
            for segment in plan.segments
            for _, controller in segment.controllers
        )
        witness = {
            **self._shared(),
            "plan": plan.certificate.as_dict(),
            "controllers": {
                proof.fingerprint: proof.as_dict() for proof in certificates
            },
            "references": {
                reference.reference_id: {
                    "reference_id": reference.reference_id,
                    "frame": reference.frame,
                    "clock_id": reference.clock_id,
                    "pieces": exact_record(reference.pieces),
                }
                for reference in self.result.route.references.values()
            },
            **self.result.forecast.as_dict(),
            "model": setting.model.as_dict(),
            "clock": setting.clock.as_dict(),
            "geometry": setting.design.geometry.as_dict(),
            "initial_set": self.initial.as_dict(),
            "current_navigation_prior": self.estimate.as_dict(),
            "attempts": list(self.result.attempts),
        }
        if self.projection is not None:
            witness["projection"] = self.projection.as_dict(include_flows=True)
        return witness
