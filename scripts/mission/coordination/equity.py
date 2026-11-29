"""equity.py: Effort-equity weighting of each chaser's planning input cost.

A chaser that has spent more than the fleet mean is charged more for further
effort, and one that has spent less is charged less. The weight only scales
the input cost of the proposal optimization. Admission, tubes, input bounds
and fallback do not read it, so every safety check is unchanged.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass


@dataclass(frozen=True)
class EffortEquityOptions:
    """Declared effort-equity weighting.

    Inputs: ``exponent`` shapes the weight ``(burden / mean burden) **
    exponent``; ``weight_bounds`` clips it to ``(lowest, highest)``. Raises
    ValueError for a non-positive or non-finite exponent, or bounds that are
    not ``0 < lowest <= 1 <= highest`` and finite.
    """

    exponent: float = 1.0
    weight_bounds: tuple = (0.5, 2.0)

    def __post_init__(self):
        """Validate the declaration and store the bounds as a float pair."""
        if not math.isfinite(self.exponent) or self.exponent <= 0:
            raise ValueError("Effort-equity exponent must be positive and finite")
        bounds = tuple(float(value) for value in self.weight_bounds)
        if len(bounds) != 2 or not 0 < bounds[0] <= 1 <= bounds[1] < math.inf:
            raise ValueError("Effort-equity weight bounds must bracket one")
        object.__setattr__(self, "weight_bounds", bounds)

    def as_dict(self) -> dict:
        """Return the declaration as a JSON-compatible dictionary."""
        return asdict(self)


class EffortEquityPolicy:
    """Turn observed per-chaser burdens into input-cost weights.

    Inputs: ``options`` is an ``EffortEquityOptions``. Until burdens with a
    positive mean are observed every weight is 1.
    """

    def __init__(self, options=None):
        """Store the options and start with no observed burdens."""
        self.options = EffortEquityOptions() if options is None else options
        self.burdens = {}

    def observe(self, burdens) -> None:
        """Replace the observed burdens.

        Inputs: ``burdens`` maps chaser id to a finite non-negative burden in
        one unit. Raises ValueError otherwise.
        """
        observed = {str(key): float(value) for key, value in burdens.items()}
        if any(not math.isfinite(v) or v < 0 for v in observed.values()):
            raise ValueError("Effort burdens must be finite and non-negative")
        self.burdens = observed

    def weight(self, chaser_id) -> float:
        """Return the input-cost multiplier of one chaser.

        Outputs: 1.0 for an unobserved chaser or a zero fleet mean, otherwise
        the clipped ``(burden / mean) ** exponent``, evaluated in logarithms
        so a large exponent saturates at a bound.
        """
        burden = self.burdens.get(str(chaser_id))
        if burden is None:
            return 1.0
        mean = sum(self.burdens.values()) / len(self.burdens)
        if mean <= 0:
            return 1.0
        low, high = self.options.weight_bounds
        if burden <= 0:
            return low
        scaled = self.options.exponent * math.log(burden / mean)
        return math.exp(min(math.log(high), max(math.log(low), scaled)))

    def as_dict(self) -> dict:
        """Return the options and the current weight of every observed chaser."""
        return {
            "options": self.options.as_dict(),
            "weights": {key: self.weight(key) for key in sorted(self.burdens)},
        }
