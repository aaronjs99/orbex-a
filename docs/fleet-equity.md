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
