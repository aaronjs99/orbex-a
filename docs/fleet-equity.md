# Fleet equity

Equity here means how evenly the chasers share a burden: effort or fuel. The release
layout shapes it, and the study metrics measure it. No admission, tube, input-bound or
fallback check reads an equity value.

## Measure

`burden_equity` (`scripts/common/equity.py`) takes per-agent burdens in one
unit and returns:

- `total` and `largest`;
- `spread`, the largest minus the smallest;
- `jain_index`, `(sum x)^2 / (n sum x^2)` for the burdens `x` of `n` agents: 1 when
  all burdens are equal or all are zero, and `1 / n` when one agent carries
  everything.

A study run writes `<run folder>/study-metrics.json` when it ends, also when the mission
fails. A run that stopped for a full disk or missing memory, and that can be resumed,
has no such file yet. The file reports this measure twice:

- `effort_equity`: the burden is the integral of the squared input of each chaser.
- `fuel_equity`: the burden is the translation fuel debit of each chaser in kg. This
  debit is a conservative upper bound from the admitted inputs, not measured fuel.
  Without a fuel bound the value is `null`.

The file also reports `tracking`: the largest position and velocity error of each chaser
against its reference before docking, and its last position error. If the metrics cannot
be computed at all, the file has the status `METRICS_REFUSED` and none of these values.

## What sets the burden

The planner's cost counts only the deviation from the reference input, and the
flown effort follows the reference. In the central adaptive/dynamic run
`probe140-1796912160` (10 December 2026, square release grid) each chaser's
squared-input integral was 0.94 to 1.02 times that of its reference over updates
12 to 110, before the first failed plan. The reference therefore sets the shares,
and the release layout sets most of the reference: see
[deployment](deployment.md#component-aware-release).

A weight on each chaser's input cost, `clip(burden / mean, 0.5, 2)`, was an option
until 23 December 2026. It was removed because its effect fades with the start-up
correction and is gone before the staging points:

| Change of the squared-input integral with the weight | Largest | Total |
|---|---|---|
| 9 updates, one recorded pair of runs (29 November 2026) | -4.2% | -2.6% |
| 9 updates, computed | -4.0% | -2.4% |
| 40 updates, computed | -1.1% | -0.7% |
| 140 updates, computed | -0.2% | -0.1% |
| Release to staging, computed | below 0.01% | below 0.01% |

The computed rows follow the study reference with the planner's feedback, starting
from the recorded error after the first update. The recorded weighted run left the
terminal cost unweighted. No complete approach was flown with the weight.

A matching that first minimizes the longest route was an option until the same
date. On the study reference from release to staging it changes the largest
squared-input integral by -4.1% and the total by +2.4%, the largest delta-v by
+0.2% and the total by +2.9%, and the staging anomaly by +0.001 rad. The least
pair distance (1.498 m) and the least surface clearance (0.200 m) stay the
same. These values are computed from the reference, not flown.
