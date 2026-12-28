"""search.py: Find the first proposed fallback route with a complete proof.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, replace

import numpy as np
from orbexa.control.fallback.plan import FleetFallbackPlan
from orbexa.control.fallback.refuge import exact_record, fingerprint
from orbexa.mission.safety.construction import RefugePlanBuilder, RefugeWindowRefusal
from orbexa.mission.safety.forecast import FallbackForecast, ForecastRefusal
from orbexa.mission.safety.routes import FleetRoute
from orbexa.mission.safety.tracking import WIDENINGS, FleetLaws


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

    ``event`` is the exact record of the search, for the caller's refusal record, and
    ``attempts`` lists what it refused, in order. ``longest`` belongs to the proved plan
    that the additional condition refused last along the flight. It is the anomaly (rad)
    of that refusal with the RefugeSearchResult, or None without such a plan.
    """

    def __init__(self, initial, attempts, longest=None):
        """Store the attempts of the search and name the last one in the message."""
        super().__init__(
            "No proposed fallback route has a complete proof: "
            + (attempts[-1]["reason"] if attempts else "no route fits the clock domain")
        )
        self.attempts, self.longest = attempts, longest
        event = exact_record(
            {
                "kind": "FALLBACK_SEARCH_REFUSED",
                "exact_q": initial.exact_event_q,
                "initial_set_source_id": initial.source_id,
                "attempts": attempts,
            }
        )
        self.event = dict(identity=fingerprint(event), **event)


class PlanRefusal(ValueError):
    """An additional condition refused a proved plan from the anomaly ``q`` (rad) on.

    ``chaser`` is the one whose position error was too large there, or None.
    """

    def __init__(self, reason, q, chaser=None):
        """Store the reason as the message, the anomaly and the chaser."""
        super().__init__(reason)
        self.q, self.chaser = q, chaser


class RefugeSearch:
    """Try the routes of one family in order until one is completely proved.

    Sampled accelerations and distances exclude routes that cannot pass and select the
    forecast. They also show when the tubes can grow: a tube takes the largest of the
    ``WIDENINGS`` that leaves ``reserve_m`` of room from then on, because a wider tube
    accepts a larger navigation error. Only the exact window proofs, the entry check and
    the fuel check decide.
    """

    reserve_m = 0.05

    def __init__(self, setting, forecaster):
        """Store the setting and the FallbackForecaster."""
        self.setting, self.forecaster = setting, forecaster

    def __call__(self, initial, estimate, routes, budget=None, accept=None):
        """Return the RefugeSearchResult of the first proved route.

        Inputs: ``initial`` is the FleetInitialSet, ``estimate`` the current navigation
        estimate, ``routes`` a RouteFamily for that set and ``budget`` a FleetFuelBudget
        or None. ``accept`` is called with every proved plan, and the search goes on
        after a PlanRefusal. If that names a chaser, the routes with the smallest
        acceleration of this chaser come next, and routes that can hardly pass are left
        out (``_require_better``). Raises RefugeSearchRefusal if every route is refused,
        and ValueError if the budget describes another fleet, anomaly or propulsion.
        """
        if budget is not None:
            budget.check_context(
                initial.centers,
                initial.exact_event_q,
                self.setting.propulsion.fingerprint,
            )
        usable, attempts = self._usable_laws(routes)
        forecast = build = longest = None
        blocked, limits = set(), []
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
            while candidates:
                laws, route = candidates.pop(0)
                if (route.departure.node, laws.label) in blocked:
                    continue
                grown = self._grown(laws, route, routes.turning)
                try:
                    self._require_better(grown, route, limits)
                    plan = build(grown, route)
                    self._require_admission(plan, initial, budget)
                    if accept is not None:
                        accept(plan)
                except ValueError as error:
                    attempts.append(self._refusal(laws, route, error))
                    if isinstance(error, PlanRefusal) and (
                        longest is None or error.q > longest[0]
                    ):
                        refused = RefugeSearchResult(plan, grown, route, forecast, ())
                        longest = error.q, refused
                    if isinstance(error, PlanRefusal) and error.chaser is not None:
                        key = error.chaser
                        spec = dict(plan.segment_at(error.q).controllers)[key]
                        room = max(spec.certificate.spec.sensing_error_abs[:3])
                        limits.append((error.q, key, room, self._effort(route, key)))
                        candidates.sort(key=lambda item: self._effort(item[1], key))
                    if (
                        isinstance(error, RefugeWindowRefusal)
                        and error.end <= route.departure.start
                    ):
                        # Every other route of these laws shares the refused path.
                        blocked.add((route.departure.node, laws.label))
                    continue
                return RefugeSearchResult(plan, grown, route, forecast, tuple(attempts))
        raise RefugeSearchRefusal(initial, attempts, longest)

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
        for factor in WIDENINGS:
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
    def _effort(route, key):
        """Return the norm of a chaser's largest sampled accelerations (m/rad^2)."""
        return float(np.linalg.norm(route.peak_acceleration[key]))

    @classmethod
    def _require_better(cls, laws, route, limits):
        """Raise ValueError if a route is no better than one that ``accept`` refused.

        Without measurements the position error grows with the thrust. If a route gives
        the refused chaser no more room and asks for no less acceleration, it would hardly
        pass. This saves time but proves nothing. ``limits`` lists the anomaly of each
        PlanRefusal, its chaser, the position error (m) that the laws accepted there and
        the effort of the chaser.
        """
        for q, key, room, effort in limits:
            if (
                q < route.end
                and laws.position_errors(q)[key] <= room
                and cls._effort(route, key) >= effort
            ):
                raise ValueError(
                    "The route has no more room and no less thrust than a refused one"
                )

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
