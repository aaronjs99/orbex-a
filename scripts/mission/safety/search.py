"""search.py: Find the first proposed fallback route with a complete proof.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass

from orbexa.control.fallback.plan import FleetFallbackPlan
from orbexa.control.fallback.refuge import exact_record, fingerprint
from orbexa.mission.safety.construction import RefugePlanBuilder, RefugeWindowRefusal
from orbexa.mission.safety.forecast import FallbackForecast, ForecastRefusal
from orbexa.mission.safety.routes import FleetRoute
from orbexa.mission.safety.tracking import TrackingLaw


@dataclass(frozen=True)
class RefugeSearchResult:
    """A proved plan with the law, route and forecast behind it.

    ``attempts`` lists what the search refused before, in order.
    """

    plan: FleetFallbackPlan
    law: TrackingLaw
    route: FleetRoute
    forecast: FallbackForecast
    attempts: tuple[dict, ...]


class RefugeSearchRefusal(ValueError):
    """No proposed route has a complete proof.

    ``event`` is the exact record of the search, for the caller's refusal record.
    """

    def __init__(self, initial, attempts):
        """Store the attempts of the search and name the last one in the message."""
        super().__init__(
            "No proposed fallback route has a complete proof: "
            + (attempts[-1]["reason"] if attempts else "no route fits the clock domain")
        )
        event = exact_record(
            {
                "kind": "FALLBACK_SEARCH_REFUSED",
                "exact_q": initial.exact_event_q,
                "initial_set_source_id": initial.source_id,
                "attempts": attempts,
            }
        )
        self.event = dict(identity=fingerprint(event), **event)


class RefugeSearch:
    """Try the routes of one family in order until one is completely proved.

    Sampled accelerations and distances exclude routes that cannot pass and select the
    forecast. Only the exact window proofs, the entry check and the fuel check decide.
    """

    def __init__(self, setting, forecaster):
        """Store the setting and the FallbackForecaster."""
        self.setting, self.forecaster = setting, forecaster

    def __call__(self, initial, estimate, routes, budget=None):
        """Return the RefugeSearchResult of the first proved route.

        Inputs: ``initial`` is the FleetInitialSet, ``estimate`` the current navigation
        estimate, ``routes`` a RouteFamily for that set and ``budget`` a FleetFuelBudget
        or None. Raises RefugeSearchRefusal if every route is refused, and ValueError
        if the budget describes another fleet, anomaly or propulsion.
        """
        if budget is not None:
            budget.check_context(
                initial.centers,
                initial.exact_event_q,
                self.setting.propulsion.fingerprint,
            )
        laws, attempts = self._usable_laws(routes)
        forecast = build = None
        blocked = set()
        for batch in routes.batches(laws):
            candidates = self._screen(batch, attempts)
            if not candidates:
                continue
            end = max(route.end for _, route in candidates)
            observed_pose = any(
                route.nearest_distance
                < self.setting.target_proximity.comparison_radius_m
                for _, route in candidates
            )
            if forecast is None or not forecast.covers(end, observed_pose):
                try:
                    forecast = self.forecaster(
                        initial, estimate, end, observed_pose=observed_pose
                    )
                except ForecastRefusal as error:
                    attempts.append(
                        {
                            "status": "FORECAST_REFUSED",
                            "end_q": str(end),
                            "routes": len(candidates),
                            "reason": str(error),
                        }
                    )
                    continue
                build = RefugePlanBuilder(self.setting, forecast, routes.windows)
            for law, route in candidates:
                if (route.departure.node, law.label) in blocked:
                    continue
                try:
                    plan = build(law, route)
                    self._require_admission(plan, initial, budget)
                except ValueError as error:
                    attempts.append(self._refusal(law, route, error))
                    if (
                        isinstance(error, RefugeWindowRefusal)
                        and error.end <= route.departure.start
                    ):
                        # Every other route of this law shares the refused path.
                        blocked.add((route.departure.node, law.label))
                    continue
                return RefugeSearchResult(plan, law, route, forecast, tuple(attempts))
        raise RefugeSearchRefusal(initial, attempts)

    @staticmethod
    def _usable_laws(routes):
        """Return the laws that can hold a resting reference and the refused ones."""
        usable = tuple(
            law for law in routes.laws if law.reference_acceleration_limit is not None
        )
        return usable, [
            {
                "status": "LAW_REFUSED",
                "law": law.label,
                "reason": "Sensing error, sampling and input limits leave no margin",
            }
            for law in routes.laws
            if law not in usable
        ]

    def _screen(self, batch, attempts):
        """Return the pairs that the law can track with the chasers far enough apart.

        Both properties are sampled. The number of excluded routes per law and reason is
        added to ``attempts``.
        """
        candidates, excluded = [], Counter()
        for law, route in batch:
            if any(
                peak > limit
                for peak, limit in zip(
                    route.peak_acceleration, law.reference_acceleration_limit
                )
            ):
                reason = "Reference acceleration exceeds the limit of the law"
            elif route.peer_distance(law.omega) <= self.setting.peer_distance_m:
                reason = "Two chasers come too close on the reference routes"
            else:
                candidates.append((law, route))
                continue
            excluded[route.departure.node, law.label, reason] += 1
        attempts.extend(
            {
                "status": "SCREENED",
                "departure_node": node,
                "law": label,
                "routes": count,
                "reason": reason,
            }
            for (node, label, reason), count in excluded.items()
        )
        return candidates

    @staticmethod
    def _require_admission(plan, initial, budget):
        """Raise ValueError unless a plan is proved, entered and affordable."""
        if not plan.certificate.admissible:
            raise ValueError("; ".join(dict.fromkeys(plan.certificate.reasons)))
        if not plan.contains(
            initial.relative_state_box_by_agent, initial.exact_event_q
        ):
            raise ValueError("The initial state boxes do not enter the fallback tubes")
        if budget is not None:
            budget.require(plan.remaining_fuel(initial.exact_event_q))

    @staticmethod
    def _refusal(law, route, error):
        """Return the record of one refused attempt."""
        record = {
            "status": "REFUSED",
            "route": route.label,
            "departure_node": route.departure.node,
            "law": law.label,
            "reason": str(error),
        }
        if isinstance(error, RefugeWindowRefusal):
            record["window_q"] = (str(error.start), str(error.end))
        return record
