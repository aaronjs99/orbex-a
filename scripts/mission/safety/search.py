"""search.py: Find the first proposed fallback route with a complete proof.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, replace
from fractions import Fraction

import numpy as np
from orbexa.control.fallback.plan import FleetFallbackPlan
from orbexa.control.fallback.refuge import exact_record, fingerprint
from orbexa.mission.safety.construction import RefugePlanBuilder, RefugeWindowRefusal
from orbexa.mission.safety.forecast import FallbackForecast, ForecastRefusal
from orbexa.mission.safety.routes import FleetRoute
from orbexa.mission.safety.tracking import FleetLaws


@dataclass(frozen=True)
class RefugeSearchResult:
    """A proved plan with the laws, route and forecast behind it.

    ``attempts`` lists what the search refused before, in order.
    """

    plan: FleetFallbackPlan
    laws: FleetLaws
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
    forecast. They also show when the tubes can grow: a tube takes the largest of the
    ``widenings`` that leaves ``reserve_m`` of room from then on, because a wider tube
    accepts a larger navigation error. Only the exact window proofs, the entry check and
    the fuel check decide.
    """

    widenings = tuple(
        map(Fraction, ("5/4", "3/2", "7/4", "2", "5/2", "3", "7/2", "4", "5", "6"))
    )
    reserve_m = 0.05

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
        usable, attempts = self._usable_laws(routes)
        forecast = build = None
        blocked = set()
        for batch in routes.batches(usable):
            candidates = self._screen(batch, routes.turning, attempts)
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
            for laws, route in candidates:
                if (route.departure.node, laws.label) in blocked:
                    continue
                try:
                    grown = self._grown(laws, route, routes.turning)
                    plan = build(grown, route)
                    self._require_admission(plan, initial, budget)
                except ValueError as error:
                    attempts.append(self._refusal(laws, route, error))
                    if (
                        isinstance(error, RefugeWindowRefusal)
                        and error.end <= route.departure.start
                    ):
                        # Every other route of these laws shares the refused path.
                        blocked.add((route.departure.node, laws.label))
                    continue
                return RefugeSearchResult(plan, grown, route, forecast, tuple(attempts))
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

    def _screen(self, batch, turning, attempts):
        """Return the pairs that the laws can track with room to peers and the target.

        All properties are sampled. ``turning`` predicts the attitude of the target;
        without it the target is not checked here. The number of excluded routes per laws
        and reason is added to ``attempts``.
        """
        candidates, excluded = [], Counter()
        for laws, route in batch:
            reason = self._obstacle(laws, route, turning)
            if reason is None:
                candidates.append((laws, route))
            else:
                excluded[route.departure.node, laws.label, reason] += 1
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

    def _obstacle(self, laws, route, turning):
        """Return why no proof can accept a route with these laws, or None.

        The proof of a window covers the samples in it. A tube reaches at least its
        half-width towards the nearest point of the target.
        """
        members = laws.members
        if not all(
            law.tracks(route.peak_acceleration[key]) for key, law in members.items()
        ):
            return "Reference acceleration exceeds the limit of the law"
        widths = {key: law.omega for key, law in members.items()}
        if route.peer_distances(widths).min() <= self.setting.peer_distance_m:
            return "Two chasers come too close on the reference routes"
        if turning is not None and any(
            distances.min() - float(min(widths[key])) <= self.setting.target_distance_m
            for key, distances in route.target_distances(
                self.setting.design.geometry, turning
            ).items()
        ):
            return "A chaser comes too close to the target on the reference routes"
        return None

    def _grown(self, laws, route, turning):
        """Return the laws with tubes that grow where the sampled route has room.

        A tube reaches at most the norm of its half-widths towards the target.
        """
        widths = {
            key: np.array(law.omega, dtype=float) for key, law in laws.members.items()
        }
        targets = (
            {}
            if turning is None
            else route.target_distances(self.setting.design.geometry, turning, step=1)
        )
        growth = []
        for factor in self.widenings:
            scale = float(factor)
            peers = route.peer_distances({k: scale * w for k, w in widths.items()})
            room = peers - self.setting.peer_distance_m
            for key, distances in targets.items():
                reach = scale * np.linalg.norm(widths[key])
                room = np.minimum(
                    room, distances - reach - self.setting.target_distance_m
                )
            tight = np.flatnonzero(room <= self.reserve_m)
            first = tight[-1] + 1 if len(tight) else 0
            if first == len(room):
                break
            growth.append((float(route.anomalies[first]), factor))
        return replace(laws, growth=tuple(growth))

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
    def _refusal(laws, route, error):
        """Return the record of one refused attempt."""
        record = {
            "status": "REFUSED",
            "route": route.label,
            "departure_node": route.departure.node,
            "law": laws.label,
            "reason": str(error),
        }
        if isinstance(error, RefugeWindowRefusal):
            record["window_q"] = (str(error.start), str(error.end))
        return record
