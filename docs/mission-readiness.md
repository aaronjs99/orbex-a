# Mission readiness

One complete sensed nonlinear mission is recorded, from the 300 m payload release
through all eight attachments, detumbling and disposal to the descending 120 km
crossing. It is a simulation of the central study case with one configuration, closed on
2026-12-24. It is not a statement about other cases, real-time operation or hardware. The
main open items are the online deadline, the attitude and thrust coupling, and the
held-out cases. The [Mission Studio](https://orbex-a.aaronjs.me/studio/) keeps
recorded outcomes separate from explanatory figures.

## What now works, and what the evidence means

The middle column says what the code does. The right column names the recorded checks
and says what they do not show. A fallback plan (also called a backup) is a stored plan
for the whole fleet; the fleet follows it when no new command is admitted. A closed
record is complete: its counts and its digest are saved with it. This repository
contains neither the code of these checks nor their records.

| Part | Implemented behavior | Verified scope |
|---|---|---|
| Independent feedback | None in the package. Earlier versions held unused classes that prepared a fallback plan in a separate process; they were removed and remain in the Git history. The mission runner plans and simulates in turn, without a deadline. | One closed sensed run of the removed classes executed 2,200 fleet holds over 66.09 s. It continued past the expiry of the original plan with an independently rebuilt extension. It still missed the physical time limit of 30 ms per hold. |
| Bounded navigation | The filter bounds the velocity with several earlier positions and the history of admitted accelerations. A measurement that contradicts the bounds marks the filter `INCONSISTENT` permanently. | Checks pass for analytic histories, dropped history, changed caches and unsupported histories. The physical bounds on the sensor errors and the time stamps stay as declared. |
| Near-target fallback | The held command already contains the reference acceleration, so the two largely cancel in the tracking error. The error bound uses this; it is smaller and still valid. Near the target, the feedback uses the declared shorter hold. Optional longer stopping maneuvers are tried only after the first durations have given no plan. | Complete fallback plans pass the component, peer, input, entry and fuel checks at staging, at the terminal set and in a declared case that closes at 0.5 m/s near the target. These plans were installed. They are not docking trajectories that were flown. A development run from a 45 m release flew 258 updates and staged one of eight chasers; from update 252 it flew mostly fallback holds and stalled, because the turning reflector sweeps past the fixed holding points. Retreats near the target now turn with it. A complete run with these retreats fell back again at update 337, when the last chaser came in beside its staged neighbors. Every chaser now has its own tracking law on a fallback route. A continuation from update 320 with this change staged all eight chasers and entered docking without a fallback hold. A complete central run from 45 m then brought all eight chasers to a proved arrival after 470 updates; fallback holds were flown only in update 0. The central run from 300 m did the same after 870 updates, with a proved translation fuel bound of 0.32 to 0.41 kg per chaser. This is one case with one configuration, computed slower than physical time; its contact and later stages are not part of this evidence. |
| Control cadence | When an executed hold is shorter than the planned hold, the certified error budget for the nominal endpoint shrinks in the same proportion. | Nominal motions pass for a quarter, a half and irregular parts of the hold; the transfer over the full hold is unchanged. Invalid widths, negative decay rates, excess defects and excess tube peaks are refused. This removes one known cause of refused performance commands, not every obstacle to progress. |
| Mixed fleets | When any fallback route under test comes close to the target, the geometry checks of the whole fleet use the observed target attitude. The far tracking laws stay in use until all chasers start close. | A declared mixed case passes that the envelope over all target rotations refused. The hashes of the plans and witnesses for all-far, staging and terminal cases are unchanged. |
| Contact and lock | The terminal set enters contact in coordinates relative to the target, with an interval for the fuel of every chaser. The measured adhesive force, moment and strain stay correlated through each held prediction. The search for an enclosure keeps the uncertainty that it starts with and grows only to cover new motion. A finite lock brakes the remaining motion before a rigid attachment is counted. | Component checks pass for the change of frame, momentum and work, an overload inside a hold, the force-and-moment state, containment of the trial set and the finite lock. Contact boundaries that earlier checks refused are proved with the same load limits. The completion path goes from a synthetic arrival through contact and lock with one chaser and shortened dwells. The arrival of the 45 m run was completed from its saved record with newer code: all eight chasers passed contact and the finite lock, and detumbling ended with a proved dwell. The 300 m run did the same from its own endpoint, in a copy of the run resumed after its last update: contact speed is proved at most 6.5 mm/s of the 10 mm/s limit. The closed 300 m record contains the same stages in one run. The pads and the lock are declared models, not tested hardware. |
| Attached flight | The enclosures of state, geometry, inertia and load continue from one hold to the next. Sensors on the chasers observe the assembly. | Component checks pass for controlled and coasting continuation and for the test of rate and dwell on the whole set, under the declared mechanism and sensor model. In the closed 300 m record, the attached flight ran for 10,010 proved holds. The pad loads stayed within 79% of the declared capacity in detumbling and 74% in the deorbit; they are checked at the start and end of each control step and at recorded coast states, not continuously between them. |
| Entry crossing | The whole set of possible states must pass from above to below the entry altitude while the assembly descends in a coast. A crossing found numerically for one trajectory is not enough. | The closed 300 m record passes: every state in the set is above 120 km and descending at one instant, and below it one second later. Three burns near apoapsis used 617 kg of the 796 kg of fuel on board. Nothing below the crossing is modeled. |

Generated records stay in the gitignored `data/` and `results/` folders. Each record
keeps the exact hashes of its source and inputs, its outcomes and its limits. A later
change of the source does not upgrade an older run.

## Identification and timing remain measurable obligations

The adaptive estimator starts with a set of drag candidates and removes a candidate
only when it proves that the observations exclude it. The linked estimator assumes one
fixed affine actuator error for each chaser (a constant matrix and a constant bias
applied to the command) instead of an unrelated error in each hold. In the recorded
comparison below, its short observation window removes no drag candidate.

The integral membership estimator (`scripts/estimation/membership/integral.py`) is kept
for later identification work; no mission option selects it. It turns three positions
of one chaser into constraints on the drag, gain and bias parameters, which are the
same for the whole history. A numerical optimizer may propose a smaller parameter range
or the exclusion of a whole parameter set. The estimator accepts the proposal only after
it has recomputed the bound in exact arithmetic. The caller must supply the bounds on
the physical coefficients.

On the closed 66 s history, five longer arcs still give no certified contraction. The
estimator cannot remove any part of the drag range, because all its corners stay
feasible in this affine outer set. This does not prove that the full nonlinear model
cannot tell the candidates apart. Constructed cases with enough information confirm the
estimator's arithmetic. They show neither useful learning in the mission nor an
advantage of adaptation.

The [drag identifiability bound](drag-identifiability.md) shows that a better estimator
could not have guaranteed more in the comparison. For the declared sensors and arc, the
whole drag prior is worst-case indistinguishable for 135.6 s at ranges of 30 m or more:
for any two candidates, an admissible measurement record exists that fits both. The
comparison arms last 21 s near 300 m, so no estimator can guarantee a contraction on
them. The 66 s history is covered only if it stayed more than about 4 m from the target;
its closest range was not checked.

The [completion plan](superpowers/plans/2026-11-24-completion.md) therefore lists drag
identification on the approach (its item L9) as Bounded: a proved limit exists instead
of a demonstrated result. The bound covers only arcs of at most 135.6 s. It says nothing
about a longer part of the approach; the carrier transfer of the shipped study alone
takes about 520 s. The long attached and coast arcs are also outside the bound, and they
remain the place to identify drag.

An online deadline must cover the complete command cycle: current observations, source
checks, feedback, admission, dispatch and resource commitment. The package holds no executor
with such a deadline.

The offline mission runner has no such deadline. For every update it records the wall
time of planning, of the execution and of the full update. Both parts contain proofs:
planning proves its forecasts and fallback plans, and the execution proves the motion
of the holds. The execution time also includes the numerical motion, the synthetic
measurements and the storage of evidence. An update counts as a miss when it takes
longer than the physical time that it covers. A faster message transfer, solver or
median is not enough to establish the complete physical deadline.

## Comparisons and generalization

The closed v6 development comparison (study `nonlinear-envisat-2026-10-19-v6`) has four
arms of 22 updates each. The parameter estimate is adaptive or frozen, and the tube
bandwidth is dynamic or fixed. Each arm has 704 acknowledged fleet holds and 21.1496
simulated seconds. All 88 updates take longer than the physical time that they cover,
and all four drag candidates remain. An audit authenticated the source and native
outputs, the complete archives, the measured packets, the links between certificates and
the exact fuel and effort ledgers. It did not rerun every interval differential proof.
These cases informed development and are not held out.

Two different synthetic spacecraft, with two and three chasers, install a first complete
fallback plan with their own mass, inertia and propulsion. Their declarations are not
part of this repository, and their complete missions remain unverified.
[Mission configuration](configuration.md) describes the geometry, hardware, sensing,
deployment and completion inputs.

The near-target region covers the complete expanded target geometry, the size of the
chaser and the offset of its attachment point. Its radius is `near_target_radius_m`
(30 m by default), or more when the geometry needs it. For Envisat, 30 m is enough.
Geometry checks with a large target and with a long gripper support this rule, and the
complete fallback certificates for Envisat stay identical. These checks do not establish
a complete mission for another spacecraft.

Flexible appendages, the physical qualification of adhesive and servos, and atmospheric
demise are outside the model of rigid bodies and declared mechanisms.

See [nonlinear mission theory](nonlinear-mission.md),
[navigation](nonlinear-navigation.md), [finite fallback](fleet-fallback.md),
[finite contact](finite-contact.md) and the [primary-source review](research-review.md).
