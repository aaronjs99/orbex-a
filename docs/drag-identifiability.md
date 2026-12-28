# Drag identifiability bound

This guide states what a flight arc can and cannot reveal about the drag
parameters, and how `orbexa-identifiability` computes the limit. The code is
`scripts/estimation/membership/distinguishability.py` for equal applied inputs and
`nuisance.py` in the same folder for an uncertain actuator. The opposite question, when
drag is certain to be identified, is answered by `coast.py` in the same folder and
`scripts/proofs/coast.py`.

The main result: the declared thruster bias is larger than the whole drag uncertainty. If
the bias may drift every 0.24 s, one measurement record fits every drag candidate for the
whole 836.6 s approach that was flown, so no estimator can guarantee to narrow the drag
range there. For a bias that never changes, a numerical check gives the same answer, but it
is not proved.

The second result: after capture, drag can be identified. On the last two coasts of the
recorded disposal every admissible satellite navigation record is proved to exclude more
than two thirds of the drag prior.

The third result: exact knowledge of the drag would change the tubes of the approach by at
most about 0.01%. The air would have to be about 1,700 times denser before it mattered
there.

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
uncertain actuator gain and bias are left out here too. The next section uses the bias.

## Bound with an uncertain actuator

The study declares that the applied input of a hold may differ from the command by a
bias of up to `0.2 m/rad^2` in each component, about `2.16e-7 m/s^2`. The whole-prior
drag gap is smaller than this, so a bias can hide it. The proof below needs a bias that is
constant for a persistence time and may then change. The command takes this time from the
study: the holds that its estimator links in one window (8 holds, 0.24 s, for
`linked-affine-window-v1`), or one hold for independent holds.

Take two scenarios with the same start and the same commands. Scenario 1 has one pair of
drag parameters and no bias. Scenario 2 has another pair, and in every persistence
interval it has the constant bias that cancels the relative drag difference `w` at the
middle of the interval. Then:

- The target of scenario 2 drifts by `|d| <= g_t u(t)`, where `g_t` is the part of the
  gap that comes from the target. Every chaser drifts with it.
- The position relative to the target changes by at most `R(t) u(t)`. `R` has three
  parts: the change of `w` within half an interval, seen in the rotating command frame; the
  gravity curvature times `|d|` and the range; and the drag change that the drift causes.

Range and bearing see only the small relative change. Satellite navigation (GNSS) sees
the drift, but a position error of 1 m hides it. When both changes fit one half-width of
the declared noise, the noise-free record of scenario 1 is admissible for every pair of the
prior at once. The whole prior then survives that record, not only two candidates. All
chasers share the same drift, so a larger fleet does not help. The sensor suite has no accelerometer and no absolute
position of the target, either of which would break the argument.

The curvature bound is `6 mu / r^4` for central gravity and `4569 J2 mu R^2 / r^6` for
J2. The second follows from the gradient bound above, because each component of the J2
gradient is harmonic. The radial speed that changes the density comes from the arc's
perigee and apogee.

## Bound for the captured assembly

Drag forces add, so the drag parameter of the assembly is the mass-weighted mean of its
members when they share one velocity. The prior is widest with full chaser tanks. On a
coast there is no thrust and no bias to hide behind, and only GNSS observes the assembly.
`--spacecraft` computes this case from the vehicle design. It covers a coast only; a burn
adds an uncertain thrust that is not modelled here.

## Certificate that drag is identified on a coast

The bounds above say when identification cannot be guaranteed. This one says when it is
guaranteed. The body coasts without thrust and only GNSS observes it. The start of the
coast is unknown within the GNSS error, and an unmodelled acceleration of bounded size may
act at all times.

Let two motions have starts and drag parameters that both fit one measurement record.
At every measurement time their difference is then at most twice the noise bound in each
component. The proof has two steps.

1. `CoastSensitivityProof` encloses every admitted motion and its derivative `Y(t)` with
   respect to the start and the drag parameter. It uses a Taylor step with a proved
   remainder in Arb ([below](#the-motion-in-orbital-elements)). The difference of the two
   motions is `Y z` for some `Y` in the enclosure, plus the effect of the unmodelled
   accelerations. `z` holds the start difference and the drag difference.
2. For any weights `m`, the sum of `m` times the measured differences is a linear
   function of `z`. A linear program finds weights for which the coefficient of the drag
   difference is close to 1 and the others are close to 0. The bound is then computed for
   these weights with outward rounding. Bad weights give a wide bound and never a wrong one.

The result is the largest drag difference that a record can hide. When it is below the
prior width, every record excludes a part of the prior. The same weights applied to a
measured record give the drag range that fits it. A record that no admitted motion fits is
refused, for example when a burn falls inside the arc.

These are the arcs between the burns of the
[recorded central disposal](claims.md#record-of-the-central-mission) (study v17), with GNSS
errors of 1 m and 5 mm/s per component, a measurement about every 20 s, the prior 0.0092 to
0.0459 m²/kg and an unmodelled acceleration of up to `1e-8 m/s^2`:

| Arc start (s) | Duration (s) | Lowest altitude (km) | Largest hidden difference (m²/kg) | Range from one noisy record (m²/kg) |
|---|---|---|---|---|
| 1462 | 1721 | 814 | whole prior | no reduction |
| 4546 | 4300 | 583 | whole prior | 0.0092 to 0.0401 |
| 10492 | 4160 | 336 | 0.0095, 26% of the prior | 0.0247 to 0.0270 |
| 16231 | 1620 | 122 | 0.0114, 31% of the prior | 0.0243 to 0.0272 |

A proof covers a box of twice the measurement error around the recorded start of the arc.
Whatever the first measurement was, every start that it allows lies in this box. The largest
hidden difference therefore holds for all admissible records of the recorded motion.

The simulated values are 0.02644, 0.02565 and 0.02479 m²/kg on the last three arcs; the fuel
burned in between changes the mean. All lie inside their ranges. The records are the
recorded simulated states with synthetic uniform noise. The mission did not use this
estimate while it flew.

The estimate would have changed little. From the recorded state after the last burn of the
robustness case `dropout`, the coast to 120 km altitude was computed numerically for both
ends of the prior. The crossing moves by 0.03 s and 0.23 km. For the range from one noisy
record it moves by about 0.02 km. The study atmosphere falls by a factor of $e$ every 80 km
and is far thinner than the real air at 120 km, so this says nothing about a real re-entry.

### The motion in orbital elements

The proof carries the set in modified equinoctial elements
(`models/dynamics/elements.py`): the size of the orbit, two components of its eccentricity,
two of its inclination, and the angle along it. Only the angle moves quickly, and a set of
nearby orbits hardly bends in these elements. In Cartesian coordinates it bends all the time.

After $k$ steps the derivative with respect to the start is $Y_k = F_k + Q_k S_k$. $F_k$ is
the numerical derivative. $S_k$ is a small interval matrix that holds everything else: the
change of the derivative over the set, and the rounding. With the enclosure $A$ of the
derivative of one step,

$$
Y_{k+1} = A F_k + A Q_k S_k ,\qquad
S_{k+1} = Q_{k+1}^{-1}(A F_k - F_{k+1}) + (Q_{k+1}^{-1} A Q_k)\,S_k .
$$

$Q_{k+1}$ comes from a QR decomposition of $A Q_k$ (Lohner's method). Orbits of different
size drift apart along the track, so a set becomes long and thin. The basis $Q$ turns with it,
and $S$ then grows only as fast as the orbits really separate.

Both parts matter. For one orbit of a target that is known to 3 m and 1 cm/s, the position is
uncertain by 270 m at the end. The part of it that the proof cannot attribute to the start is
6.2 m in Cartesian coordinates with the turning basis, and 0.24 m in the elements. An earlier
version kept $S$ in the coordinates of the start and lost the proof before the orbit was
complete. It gave 43% instead of 26% in the table above.

## What exact knowledge of the drag could change

A tube grows with the bound on everything that pushes a chaser off its plan. Exact
knowledge of the drag removes the drag uncertainty $d$ from this bound $D$. The commands
are held between measurements, so the error also causes drift during every hold and makes
the tube wider, which causes more drift. In a [steady tube](control-foundations.md#the-bandwidth-with-the-smallest-tube)
with the bandwidth $\alpha$, the sliding gain $\lambda$ and the hold $H$, all of this is

$$
\frac dD\cdot\frac{\alpha\,(1+H(\lambda+\alpha))}
{\alpha-H(2\lambda^2+5\lambda\alpha+\alpha^2)} .
$$

This share is what any drag estimator, however good, could change in the tubes. The second
factor is 1.11 at 1,200/rad and 1.42 at 5,000/rad. `DragRelevance` (`studies/relevance.py`)
reads $D$ and $\alpha$ from the plans of a recorded approach. The formula leaves out the
coupling of the axes. In a comparison with the complete stage bounds, with typical
coupling, its share was within about 0.1% of the computed share.

For one arm of the held-out case `heldout-c`, over all plans, chasers and components:

| Quantity | Value |
|---|---|
| Whole-prior drag acceleration gap | `1.60e-7 m/s^2` |
| Bound that drives the tubes, median | `2.75e-3 m/s^2` |
| Bound that drives the tubes, smallest | `1.81e-3 m/s^2` |
| Share of the drag, median | 0.006% |
| Share of the drag, largest | 0.010% |
| Density factor at which the drag gap exceeds the thruster bias | 1.35 |
| Density factor at which the median share of the drag is 10% | 1,700 |

The study declares `2.8e-14 kg/m^3` at 800 km. In the U.S. Standard Atmosphere 1976 the
first factor is reached at an altitude of about 690 km and the second at about 260 km.
Between them lies a wide range of orbits where the declared thruster bias is too small to
hide all of the drag, but where knowing the drag would hardly change the tubes.
Measurement errors and thruster errors drive the tubes there. Drag matters more where a
spacecraft coasts for a long time without thrust, as the captured assembly does.

The factors assume that all other error bounds stay the same. A mission with much weaker
thrust or much better sensors has a smaller bound, and its factor must be computed again.

## Reading the output

`prior_indistinguishable_horizon_s` is a duration up to which the proof holds
for the whole prior with equal applied inputs. `compensated_horizon_s` is the same with
the uncertain actuator. A shorter arc cannot give a guaranteed support
contraction. `resolvable_gap_m_s2` is the smallest drag acceleration difference
the first bound does not hide after a given duration. `assembly_coast` holds the
assembly's prior, horizon and certificates. A certificate with
`indistinguishable: false` proves nothing: it is not a proof of
identifiability.

## Envisat study values

Computed on 24 December 2026 from `config/envisat.yaml`,
`config/nonlinear-study.json` and `config/spacecraft/envisat.json` at 128-bit precision.
These are computed bounds, not simulation results.

The whole-prior drag acceleration gap is at most `1.60e-7 m/s^2`, below the declared bias
of `2.16e-7 m/s^2`.

| Closest range (m) | Horizon, equal inputs (s) | Horizon, drifting bias (s) |
|---|---|---|
| 300 | 111.8 | 1657.9 |
| 30 | 111.8 | 1657.9 |
| 3 | 47.5 | 1090.4 |
| 2.1 | 39.7 | 977.9 |
| 0.3 | 15.0 | 464.4 |

The recorded central approach took 836.6 s and came no closer than 2.19 m to the target's
centre of mass at a recorded update. The second horizon at 2.1 m is longer than that
approach. After 836.6 s the relative change is at most 0.040 mm, where the smallest sensor
half-width at 2.1 m is 0.063 mm, and the change that GNSS sees is at most 20 mm, where 1 m
is hidden.

Two numerical flights with separate equations illustrate the bound. They are not a part of
the proof:

- With a bias that changes every hold, opposite corners of the prior differ by 56 nm in
  relative position and by 8.6 mm in drift after 836.6 s. The largest bias is
  `8.6e-8 m/s^2`.
- With one bias fixed in the command frame for the whole flight, a corner of the prior
  differs from its middle by at most 0.046 mm after 836 s. A small initial offset lowers
  this to 0.016 mm. The half-width at 2.19 m is 0.065 mm. The drag direction almost stands
  still in the command frame, so one fixed bias can imitate it. After 2400 s the difference
  is 2.2 mm, or 0.61 mm with the offset, and exceeds the half-width even at 300 m.

For the assembly the horizon is 3372 s for a prior of 0.0092 to 0.0459 m²/kg. A coast
shorter than about half an orbit cannot give a guaranteed contraction. The recorded coasts
after capture last longer, so they are where identification should be scheduled.

`coast-identification.json` holds the coast certificates. `guaranteed: true` means that
every admissible record excludes a part of the prior. `false` proves nothing.

## Limits

- The coast certificate takes gravity and the atmosphere as declared. If the air density
  is unknown, the result applies to the product of density and drag parameter.
- It treats the assembly as one body with one drag parameter. The declared unmodelled
  acceleration must cover the difference to the simulated rigid assembly.
- The gravity and density formulas are used up to 5 km outside the radius domain that the
  mission declared, because the last recorded state may lie just below the entry altitude.
- The elements are singular for an orbit in the x-y plane of the inertial axes that runs
  against the z axis, and for a fall on a straight line. The proof is then refused.

- The first bound compares trajectories from the same initial state and actuator
  realisation. An unknown initial state makes separation harder and is not credited in
  either bound.
- The second bound needs a bias that may change after each persistence interval. The
  estimator of the shipped study assumes one fixed affine actuator per chaser for the whole
  flight, and the simulation has one. That case is not proved. With a persistence of 837 s
  the bound gives only 62.8 s at 300 m, because it adds the change of the drag direction
  and the rotation of the command frame instead of cancelling them.
- These two bounds give a necessary arc duration, not a sufficient one.
- The held commands are taken as the same inertial acceleration in both cases.
  A command resolved in a frame that itself depends on drag is not modelled.
- The radius interval, the semi-major-axis bound and the closest range are
  declarations of the caller. A trajectory outside them is not covered.
- `orbexa-identifiability` takes the radius interval and the axis bound from the
  configured orbit, the eccentricity prior and the relative position limit of the
  study's plant, and widens them by `--orbit-margin-m`, 30 km by default. In a numerical
  J2 coast of the target for 4000 s the axis rose by 18 km, the perigee fell to 34 km below the
  configured axis and the apogee rose to 42 km above it, all inside the default bounds. Longer
  certificates assume that this stays so.

```bash
orbexa-identifiability --config config/envisat.yaml --study config/nonlinear-study.json --spacecraft config/spacecraft/envisat.json
```

The command prints the record. By default it also writes the record to
`results/identifiability/<study_id>/drag-distinguishability.json`; `--mission-record` with
the path of a saved `lifecycle_data.json` adds `coast-identification.json`;
`--approach-record` with the path of a saved `mission_data.json` adds
`drag-relevance.json`; `--output-dir` selects another folder. `--ranges-m` and `--durations-s` replace the default closest
ranges (300, 30, 3 and 0.3 m) and arc durations (30, 60, 120, 600 and 6000 s).
