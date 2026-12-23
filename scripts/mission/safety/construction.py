"""construction.py: Prove one proposed fleet route window by window.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from itertools import pairwise

from orbexa.control.fallback.plan import FleetFallbackPlan, FleetFeedbackSegment
from orbexa.control.fallback.refuge import RefugeBoundsBuilder, RefugeController
from orbexa.mission.safety.drift import ZERO_NOMINAL_ID


class RefugeWindowRefusal(ValueError):
    """One window of a proposed route has no proof.

    ``start`` and ``end`` are the anomalies of the window (rad).
    """

    def __init__(self, start, end, reason):
        """Store the window with the reason of its refusal."""
        super().__init__(reason)
        self.start, self.end = start, end


class RefugePlanBuilder:
    """Prove a route in windows that are as wide as their proofs allow.

    Every bound of a window covers its whole reference box, so a wide window saves
    work and a narrow one gives tighter bounds. Each reference piece starts with the
    widest window. A refused window is halved, down to the narrowest one, and the rest
    of the piece keeps that width.
    """

    def __init__(self, setting, forecast, windows):
        """Store the proof inputs.

        Inputs: ``forecast`` is a FallbackForecast that covers the routes; ``windows``
        holds the widest and the narrowest window in base command holds.
        """
        self.setting, self.forecast = setting, forecast
        self.widest, self.narrowest = (holds * setting.dense_hold for holds in windows)

    def __call__(self, laws, route):
        """Return the FleetFallbackPlan of the FleetLaws along one route.

        The final hold is proved first, because most refused routes end too close to
        the turning target. Raises RefugeWindowRefusal at the first window without a
        proof, and ValueError if the members' pieces differ in their boundaries.
        """
        boundaries, *others = (r.boundaries for r in route.references.values())
        if any(other != boundaries for other in others):
            raise ValueError("Fleet routes need common piece boundaries")
        contexts = self.setting.contexts(route.references)
        *moving, final = pairwise(boundaries)
        holding = self._piece(laws, route, contexts, *final)
        windows = [
            window
            for piece in moving
            for window in self._piece(laws, route, contexts, *piece)
        ]
        segments, proofs = zip(*windows, *holding)
        return FleetFallbackPlan(segments, self.forecast.oracle, proofs)

    def _piece(self, laws, route, contexts, start, end):
        """Return the proved segments and geometry certificates of one piece."""
        windows, width = [], self.widest
        while start < end:
            stop = min(start + width, end)
            try:
                windows.append(self._window(laws, route, contexts, start, stop))
            except RefugeWindowRefusal:
                if width <= self.narrowest:
                    raise
                width = max(width / 2, self.narrowest)
            else:
                start = stop
        return windows

    def _window(self, laws, route, contexts, start, end):
        """Return the fleet segment of one window and its separation certificate."""
        propulsion, drift = self.setting.propulsion, self.forecast.drift
        try:
            controllers = {}
            for key, reference in route.references.items():
                law = laws.members[key]
                command = law.command_range(reference.bounds(start, end).acceleration)
                resource = propulsion.input_resource(
                    key, command, start, end - start, self.setting.clock
                )
                if resource.force_margin_n < 0:
                    raise ValueError(
                        f"{key}: feedback along this reference exceeds the installed force"
                    )
                controllers[key] = RefugeController(
                    RefugeBoundsBuilder(
                        law.spec(start, end, contexts[key], resource, propulsion),
                        reference,
                        drift,
                        drift.nominal_drift,
                        nominal_model_id=ZERO_NOMINAL_ID,
                    )
                )
            segment = FleetFeedbackSegment(controllers)
            proof = self.forecast.oracle.feedback_regions(controllers, start, end)
            if proof.reasons:
                raise ValueError("; ".join(proof.reasons))
        except (ValueError, ArithmeticError) as error:
            raise RefugeWindowRefusal(start, end, str(error)) from error
        return segment, proof
