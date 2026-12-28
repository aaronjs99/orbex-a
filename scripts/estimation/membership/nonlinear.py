"""nonlinear.py: Conservative candidate-box membership for the declared nonlinear model.

Only proven transition/observation disjointness removes a candidate physical
parameter box. Failed inclusions and exhausted budgets retain unknown boxes.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass, field

from orbexa.common.intervals import IntervalBox
from orbexa.control.actuation import CommandDependentActuationPrior
from orbexa.models.dynamics.relative import NonlinearModelBounds
from orbexa.proofs.nonlinear import NonlinearFlowEncloser
from orbexa.proofs.reachability import HeldInputRequest


def _disjoint(left, right):
    """Return True when the boxes are separated in at least one coordinate.

    Raises ValueError if the boxes differ in dimension.
    """
    if left.dimension != right.dimension:
        raise ValueError("Membership observation dimensions disagree")
    return any(
        a > d or c > b
        for a, b, c, d in zip(left.lower, left.upper, right.lower, right.upper)
    )


@dataclass(frozen=True)
class NonlinearTransitionObservation:
    """One held-input transition: observed boxes, held input and clock interval.

    start_q and width_q give the hold start and width in the declared clock.
    target_observed, commanded_input and actuation_prior are optional.
    """

    relative_initial: IntervalBox
    relative_observed: IntervalBox
    held_input: IntervalBox
    start_q: tuple
    width_q: tuple
    target_initial: IntervalBox
    physical_time_initial: tuple = (0, 0)
    acceleration_disturbance: IntervalBox = field(
        default_factory=lambda: IntervalBox.point((0, 0, 0))
    )
    target_observed: IntervalBox | None = None
    agent_id: str = ""
    commanded_input: tuple | None = None
    actuation_prior: CommandDependentActuationPrior | None = None
    actuation_persistence: str = ""


@dataclass(frozen=True)
class NonlinearMembershipResult:
    """Retained models, discarded fingerprints and overall status."""

    retained_models: tuple
    discarded_fingerprints: tuple
    status: str


class NonlinearMembershipContractor:
    """Discard candidate models only when an enclosure is proven disjoint from data.

    Unproven enclosures and candidates beyond the budget are retained.
    """

    def __init__(self, encloser=None, max_boxes=64):
        """Set the flow encloser and the candidate budget.

        Uses a NonlinearFlowEncloser when none is given. Raises ValueError if
        max_boxes is not a positive integer.
        """
        if (
            isinstance(max_boxes, bool)
            or not isinstance(max_boxes, int)
            or max_boxes < 1
        ):
            raise ValueError("Membership needs a finite positive candidate budget")
        self.encloser, self.max_boxes = encloser or NonlinearFlowEncloser(), max_boxes

    def contract(self, candidate_models, transitions, clock=None):
        """Test each candidate model against the transitions; retain or discard it.

        A candidate is discarded when a proven target endpoint is disjoint from
        target_observed, or a proven relative endpoint is disjoint from
        relative_observed. Candidates at index max_boxes or later are retained
        untested; unproven flows leave the candidate retained.

        Outputs:
            NonlinearMembershipResult with status INCONSISTENT when nothing is
            retained, otherwise RETAINED. Raises ValueError if clock is None or the
            candidates are empty or not NonlinearModelBounds; TypeError if a
            transition is not a NonlinearTransitionObservation.
        """
        if clock is None:
            raise ValueError("Supply the immutable commanded reference clock")
        models, transitions = tuple(candidate_models), tuple(transitions)
        if not models or not all(
            isinstance(model, NonlinearModelBounds) for model in models
        ):
            raise ValueError("Supply nonempty typed physical parameter candidates")
        if not all(
            isinstance(item, NonlinearTransitionObservation) for item in transitions
        ):
            raise TypeError(
                "Transitions must bind actual observation and control boxes"
            )
        retained, discarded = [], []
        for index, model in enumerate(models):
            if index >= self.max_boxes:
                retained.append(model)
                continue
            rejected = False
            for transition in transitions:
                target = self.encloser.enclose_target(
                    transition.target_initial,
                    transition.start_q,
                    transition.width_q,
                    model,
                    clock,
                    transition.physical_time_initial,
                )
                if not target.proven:
                    continue
                if transition.target_observed is not None and _disjoint(
                    target.endpoint, transition.target_observed
                ):
                    rejected = True
                    break
                request = HeldInputRequest(
                    transition.relative_initial,
                    transition.held_input,
                    transition.start_q,
                    transition.width_q,
                    transition.acceleration_disturbance,
                )
                flow = self.encloser.enclose_relative(request, target, model, clock)
                if flow.proven and _disjoint(
                    flow.endpoint, transition.relative_observed
                ):
                    rejected = True
                    break
            (discarded if rejected else retained).append(
                model.fingerprint if rejected else model
            )
        return NonlinearMembershipResult(
            tuple(retained),
            tuple(discarded),
            "INCONSISTENT" if not retained else "RETAINED",
        )
