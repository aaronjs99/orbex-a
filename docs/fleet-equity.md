# Fleet equity

Equity here means how evenly the chasers share a burden: route length, effort
or fuel. Three pieces measure and shape it. Each is optional and declared, and
none of them is read by admission, tube, input-bound or fallback checks.

## Measure

`burden_equity` (`scripts/common/equity.py`) takes per-agent burdens in one
unit and returns:

- `total` and `largest`;
- `spread`, the largest minus the smallest;
- `jain_index`, `(sum x)^2 / (n sum x^2)`: 1 when all burdens are equal and
  `1 / n` when one agent carries everything.

Study metrics report `fuel_equity` from the per-chaser translation fuel debit
whenever a fuel bound exists. `PatchMatching.equity` reports the same measures
for route lengths.

## Patch matching

`CompositeDeploymentOptions.attachment_matching` selects `total` or
`equitable`; see [deployment](deployment.md#patch-matching-and-route-equity).

## Effort-equity weighting

`EffortEquityPolicy` (`scripts/mission/coordination/equity.py`) scales each
chaser's planning input cost by

```
weight = clip((burden / fleet mean burden) ** exponent, weight_bounds)
```

The weight applies to the running input cost and to the terminal cost computed
from it. The burden is the chaser's acknowledged squared-input integral from the
recorder. A chaser that has spent more than the mean is charged more for
further effort. Before any effort is acknowledged every weight is 1.

Declare it with `effort_equity` in the study options, for example
`{"exponent": 1.0, "weight_bounds": [0.5, 2.0]}`. Without the declaration the
configured input cost is used unchanged. The run metadata records the options
and the last weights.

The weight changes only the proposal objective. A proposal still has to pass
the same independent admission, so the safety argument does not depend on the
weight. What the weight can change is tracking performance and arrival time,
and those are not bounded here.

## Recorded values

Two capped central adaptive/dynamic runs of 9 updates (8.65 s of flight, all in
the carrier transfer), on 29 November 2026. One run each, so the differences
below are a single observation, not a statistical result. The weighted run used
the unweighted terminal cost; it has not been repeated since the terminal cost
was corrected on 23 December 2026.

| Quantity | No weighting | Exponent 1, bounds 0.5 to 2 |
|---|---|---|
| Largest squared-input integral | 317,084 | 303,754 |
| Total squared-input integral | 1,154,471 | 1,124,007 |
| Jain index of squared-input integral | 0.611 | 0.617 |
| Largest fuel debit (g) | 3.930 | 3.888 |
| Total fuel debit (g) | 20.04 | 19.94 |
| Jain index of fuel debit | 0.819 | 0.821 |
| Dense minimum pair spacing (m) | 1.7931 | 1.7931 |

The squared-input integral is in (m/rad^2)^2 rad. The fuel debit is the
conservative bound from the admitted input supports, not measured fuel.

The burden is very uneven in this prefix whatever the weighting: three chasers
spend about 3% of the effort of the largest spender. That comes from the
release geometry of the transfer, which the weighting cannot change. Over this
prefix the weighting moved every measure slightly toward equity and did not
raise the total. Its effect over a complete approach is not measured.

The unevenness shrinks as the transfer continues. An 80-update run without
weighting (76.9 s, with visibility gating declared and no outage) ended with a
fuel-debit Jain index of 0.974, a largest debit of 34.4 g and a total of
225.4 g.
