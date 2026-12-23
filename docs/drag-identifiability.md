# Drag identifiability bound

This guide states what a flight arc can and cannot reveal about the drag
parameters, and how `orbexa-identifiability` computes the limit. The code is
`scripts/estimation/membership/distinguishability.py`.

## Question

The membership estimators keep a set of drag candidates and remove a candidate
only on proof. On the recorded approach every candidate survives. That alone
does not say whether a better estimator would do better. The bound answers
that: it proves when *no* estimator can guarantee a contraction.

## Definition

Two drag parameter pairs are worst-case indistinguishable over an arc when one
admissible measurement record is consistent with both. The controller sees only
that record, so it issues the same commands in both cases, and the record stays
consistent with both for the whole arc. No estimator can then guarantee
excluding either pair. A lucky noise realisation may still exclude one; the
bound concerns guarantees only.

## Bound

Fly one spacecraft from one state with one command sequence under two drag
parameters. Let `e` be the position difference. On the arc:

- the two acceleration fields differ by at most `g = c * |delta sigma|`, with
  `c >= rho * |v_air|^2 / 2`;
- each field is Lipschitz, `K_r` in position and `K_v` in velocity.

Then `|e(t)| <= g u(t)` and `|e'(t)| <= g u'(t)`, where
`u'' = K_r u + K_v u' + 1` starts from rest. The comparison holds because the
integrated system is cooperative. Target and chaser add linearly, so the
relative difference is bounded by the summed gap. The whole prior gives the
largest gap any two candidates can have.

`K_r` uses `2 mu / r^3` for central gravity, `102 J2 mu R^2 / r^5` for the J2
gradient, and the drag terms from the density gradient and the air rotation.
`K_v` is `sigma rho |v_air|`. All are evaluated in Arb at the worst ends of the
declared radius interval and rounded outward.

## Ambiguity

Take the record measured from the midpoint of the two relative trajectories with
zero noise. It is admissible for both when half the difference `d` fits each
noise support:

- range: `d / 2 <= range_noise_m`;
- bearing at closest range `R`: `d / (2 R - d / 2) <= bearing_component_noise`;
- GNSS: `d / 2 <= gnss_position_error_m` and the velocity difference within
  twice `gnss_velocity_error_m_s`.

The range-proportional noise and the range bias are not used. Using them would
only widen the ambiguity, so leaving them out keeps the claim conservative. The
uncertain actuator gain and bias are also unused for the same reason.

## Reading the output

`prior_indistinguishable_horizon_s` is a duration up to which the proof holds
for the whole prior. A shorter arc cannot give a guaranteed support
contraction. `resolvable_gap_m_s2` is the smallest drag acceleration difference
the bound does not hide after a given duration. A certificate with
`indistinguishable: false` proves nothing: it is not a proof of
identifiability.

## Envisat study values

Computed on 29 November 2026 from `config/envisat.yaml` and
`config/nonlinear-study.json` at 128-bit precision.
This is a computed bound, not a simulation result.

The whole-prior drag acceleration gap is at most `1.09e-7 m/s^2`.

| Closest range (m) | Horizon (s) | Binding support |
|---|---|---|
| 300 | 135.6 | range noise |
| 30 | 135.6 | range noise |
| 3 | 57.6 | bearing noise |
| 0.3 | 18.2 | bearing noise |

The four closed comparison arms span 21 s near 300 m, inside the 135.6 s
horizon. The retained candidates there are a property of the declared sensors
and arc, not of the estimator. The 66 s history is inside the horizon only if
it stayed beyond about 4 m: the computed horizon is 66 s at a closest range of
3.94 m. Its closest range was not checked here. Beyond about 17 m the range noise
binds, and the horizon has its full 135.6 s. A guaranteed contraction
needs an arc longer than the horizon at the range flown. The attached-flight
and coast arcs last thousands of seconds; the bound does not hide the prior
there (`resolvable_gap_m_s2` is `5.2e-9` after 600 s at long range, for the
declared arc that the limits below qualify), so those arcs are where
identification should be scheduled.

## Limits

- The bound compares trajectories from the same initial state and actuator
  realisation. Unknown initial state and actuator errors make separation harder
  and are not credited.
- It gives a necessary arc duration, not a sufficient one.
- The held commands are taken as the same inertial acceleration in both cases.
  A command resolved in a frame that itself depends on drag is not modelled.
- The radius interval, the semi-major-axis bound and the closest range are
  declarations of the caller. A trajectory outside them is not covered.
- `orbexa-identifiability` takes the radius interval and the axis bound from the
  configured orbit, the eccentricity prior and the relative position limit of
  the study's plant. It omits J2, drag and relative velocity. In a numerical J2
  coast of the Envisat target the osculating axis passes its bound after 160 s,
  so the 600 s and 6000 s certificates assume an arc that this coast does not
  stay in. A chaser moving 0.26 m/s faster along track than the target is outside
  the axis bound from the start. The effect on the numbers is small: bounds wide
  enough for that coast shorten the 135.6 s horizon to 135.4 s and leave
  `resolvable_gap_m_s2` at `5.2e-9` after 600 s.

```bash
orbexa-identifiability --config config/envisat.yaml --study config/nonlinear-study.json
```

The command prints the record. By default it also writes the record to
`results/identifiability/<study_id>/drag-distinguishability.json`; `--output-dir`
selects another folder. `--ranges-m` and `--durations-s` replace the default closest
ranges (300, 30, 3 and 0.3 m) and arc durations (30, 60, 120, 600 and 6000 s).
