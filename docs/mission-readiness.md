# Mission readiness

The central study case is recorded as a complete sensed nonlinear mission, from the 300 m
payload release through all eight attachments, detumbling and disposal to the descending
120 km crossing. It completed three times in simulation: on 2026-12-24, and twice on
2026-12-25 with thrust that turns with the buses, the second time with a declared camera.
On 2026-12-26 it also completed with every command and every flown plan of the approach in
time, if each spacecraft has a computer like the declared one. This is not a statement
about other cases or flight hardware. No obligation below is open. Three are closed by a
measured or proved limit instead of a demonstration: drag identification, the benefit of
adaptation and robustness. The [Mission Studio](https://orbex-a.aaronjs.me/studio/) keeps
recorded outcomes separate from explanatory figures.

## Obligation ledger

This is the only list of what the project has to show. An obligation closes in one of two
states. **Demonstrated** means that a closed record, bound to its source, meets the gate.
**Bounded** means that a proof or a measured limit is recorded instead. **Open** means
neither. Every closed state from L1 to L9 holds for the central study case only. L10 and
L12 are about cases around it, and L11 is about the central cases of two other spacecraft.

| ID | Obligation | Status | What is recorded | Closing gate | Evidence |
|---|---|---|---|---|---|
| L1 | Finite fallback renewal across the approach | Demonstrated | All eight chasers reached the terminal set after 869 updates; no plan expired. The approaches of the lower and upper cases also arrived | All chasers reach the whole-set terminal standoff set with no expiry | [record](claims.md#record-of-the-central-mission) |
| L2 | Handoff from approach to contact | Demonstrated | Contact started from the proved endpoint of the same run | Contact starts from the authenticated endpoint of the L1 run | [record](claims.md#record-of-the-central-mission) |
| L3 | Continuous contact and load bounds, lock impulse | Demonstrated | All eight attachments and one finite lock were admitted | All attachments complete under whole-step contact and load bounds | [finite contact](finite-contact.md) |
| L4 | Sensing after capture | Demonstrated | Chaser sensors drove detumbling and disposal; detumbling also completed with sensor gaps up to 120 s | A bounded assembly observer that handles gaps drives detumbling | [attached flight](attached-flight.md) |
| L5 | Coupled attitude and thrust | Demonstrated | A proved bound charges the thrust direction error of a turning bus in every hold. The central case completed a mission in which the simulated thrust turned with the simulated buses. The fuel of the attitude control before contact is a simulated value, at most 0.0032 kg per chaser, not a proved bound | The error of the delivered body-frame force is enclosed and charged at admission | [thrust pointing](nonlinear-navigation.md#thrust-direction-of-a-turning-bus), [record](claims.md#record-of-the-central-mission) |
| L6 | Detumbling, disposal burn and 120 km crossing in one record | Demonstrated | One record of 17,864 s of flight, from the release to the whole-set crossing | One closed record from release to the descending whole-set crossing | [record](claims.md#record-of-the-central-mission) |
| L7 | Online deadline | Demonstrated | The central case completed a mission in which every command of the approach and every plan that was flown was ready in time, if each spacecraft has a computer like the declared one. Plans start 13.5 s after their observations. One plan was late, and the stored plan kept the fleet safe. The small satellite with two chasers and the upper stage with three did the same with one computer for the fleet. Without plans ahead of the motion the deadline is missed in every update. The clock of the simulation stands still during each computation, and no flight computer was used | Each hold meets the deadline on the declared computer, or the plant advances during the delay and the fallback keeps the hold safe | [timing](#identification-and-timing), [satellite](claims.md#the-same-satellite-with-every-plan-and-command-in-time), [stage](claims.md#the-same-stage-with-every-plan-and-command-in-time), [Envisat](claims.md#envisat-with-a-computer-on-each-spacecraft) |
| L8 | Sensor visibility | Demonstrated | The central case completed a mission with a 30 deg camera fixed to each bus and occlusion checked. No sample was hidden, so the mission holds no gap. A 28.6 deg camera that points at the center of the target [lost it](claims.md#the-camera-that-lost-the-target) near the patches. With measurements between the chasers that mission [completed](claims.md#the-camera-mission-with-measurements-between-the-chasers), although four chasers did not see the target for their last 38 to 68 s. Gaps up to 4 s were flown on a 40-update prefix only | The central case completes with visibility on | [navigation](nonlinear-navigation.md#sensor-visibility), [record](claims.md#the-same-mission-with-a-declared-camera) |
| L9 | Drag identification | Bounded | No estimator can guarantee a smaller drag range on the recorded approach if the thruster bias may drift. A constant bias is checked numerically only. After capture, a certificate proves that drag is identified on the two low coasts of the recorded disposal; the mission did not use it while flying, and it would have moved the predicted crossing of 120 km by 0.23 km at most | A certified contraction on a mission, or a certified bound that excludes it | [drag identifiability](drag-identifiability.md) |
| L10 | Benefit of adaptation | Bounded | Adapting to drag has no benefit in this mission. All twelve arms of three held-out cases completed, and the arms of a case flew the same approach to within 0.08 mm. No drag candidate was excluded, and exact knowledge of the drag would change the tubes by at most about 0.01%. The dynamic bandwidth stayed at its upper bound in these arms, which flew before the tubes restarted after each update. In the [four arms of the central case](claims.md#the-four-arms-of-the-central-case), flown afterwards, it moved between 160 and 1,194/rad and changed the approach by at most 1.1 mm. Most of the tube comes from the navigation error. Learning that error in flight did not change an approach with 18 times the range errors, and it ended one with 100 times, so the option was removed | A held-out factorial of adaptive or frozen estimate and dynamic or fixed tube | [record](claims.md#held-out-comparison-of-the-four-arms), [what adaptation can improve](control-foundations.md#what-adaptation-can-improve) |
| L11 | Other spacecraft | Demonstrated | A synthetic satellite with two chasers and a synthetic upper stage with three completed several missions, each from the release to the whole-set crossing | Both complete a mission, or the cause that stops them is recorded | [satellite](claims.md#mission-of-another-spacecraft), [upper stage](claims.md#mission-of-an-upper-stage) |
| L12 | Robustness | Bounded | Nine cases of Envisat [were flown](claims.md#robustness-study) with one controller, once each, and every failure is kept. Each changes one property of the reference case and has its own noise. Seven completed: the reference case, 1.5 times the declared sensor errors, 5% of the measurements lost, twice the declared thruster errors, 0.4 and 1.6 times the drag, and a spin of 1.987 instead of 2.4 deg/s. Two failed. At 2.813 deg/s the lock of 0.25 s [could not be proved](claims.md#the-fast-spin-that-was-refused-at-the-lock) within the 5 N m that a pad carries; with a lock of 0.5 s this case completed. A camera of 28.6 deg toward the center [lost the target](claims.md#the-camera-that-lost-the-target) at 2.2 to 2.5 m; with measurements between the chasers this case [completed](claims.md#the-camera-mission-with-measurements-between-the-chasers). These two repeats are not held out, because they were flown after the failures. One flight per case is not a statistical result, and changes were not combined. For the small satellite they were: 22 random missions, in which the orbit, the drag, the spin, the sensor errors, the lost measurements and the thruster errors changed at once, [all completed](claims.md#twenty-two-random-missions-of-the-same-satellite). At least 90% of the missions that their rule can draw therefore complete, with a confidence of 90%. Further missions, not held out, completed with [100 times the range errors](claims.md#a-mission-with-100-times-the-range-errors), where every chaser measures its two nearest peers, and without any sensor for a part of the flight: Envisat [after the release](claims.md#a-mission-without-any-sensor-after-the-release), [at the arrival](claims.md#an-arrival-without-any-sensor) and [before it](claims.md#an-arrival-in-the-second-attempt-after-a-loss-of-all-sensors), and the small satellite [after the release](claims.md#the-same-satellite-without-any-sensor-for-150-s-after-the-release) and [near the arrival](claims.md#the-same-loss-of-all-sensors-when-the-fleet-leaves-first) | A held-out sweep over spin, drag, sensing and actuator error | [record](claims.md#robustness-study) |

Flexible appendages, hardware qualification, atmospheric demise and regulatory approval
are declared out of scope. They are not ledger items.

## What works, and what the evidence means

The middle column says what the code does. The right column names the recorded checks
and says what they do not show. A fallback plan (also called a backup) is a stored plan
for the whole fleet; the fleet follows it when no new command is admitted. A closed
record is complete: its counts and its digest are saved with it. This repository
contains neither the code of these checks nor their records.

| Part | Implemented behavior | Verified scope |
|---|---|---|
| Independent feedback | By default the mission runner plans and simulates in turn, without a deadline. With `planning_ahead_updates` a plan that is ready after its start is dropped. | No run executes the feedback on a separate computer. The section on [separate processes](#each-spacecraft-in-a-process-of-its-own) replays recorded updates in one process per spacecraft. |
| Bounded navigation | The filter bounds the velocity with several earlier positions and the history of admitted accelerations. A measurement that contradicts the bounds marks the filter `INCONSISTENT` permanently. | Checks pass for analytic histories, dropped history, changed caches and unsupported histories. The physical bounds on the sensor errors and the time stamps stay as declared. |
| Near-target fallback | The held command already contains the reference acceleration, so the two largely cancel in the tracking error. The error bound uses this; it is smaller and still valid. Near the target, the feedback uses the declared shorter hold. Optional longer stopping maneuvers are tried only after the first durations have given no plan. | Complete fallback plans pass the component, peer, input, entry and fuel checks at staging, at the terminal set and in a declared case that closes at 0.5 m/s near the target. Retreats near the target turn with it, because the turning reflector sweeps past fixed holding points, and every chaser has its own tracking law on a fallback route. The central run from 300 m brought all eight chasers to a proved arrival after 869 updates, with fallback holds only in update 0 and a proved translation fuel bound of 0.34 to 0.43 kg per chaser. The missions with a [loss of all sensors](claims.md#a-mission-without-any-sensor-after-the-release) flew stored plans near and far from the target. If all engines stop, contact is [proved impossible for a whole orbit](passive-safety.md) after some states of the recorded missions. With one last burn of at most 31 cm/s it is proved impossible after every stop that was checked, also near the target. The small satellite [found such a stop in flight](claims.md#the-same-satellite-when-the-sensors-never-return), and so did the eight chasers of Envisat [in their fourth mission](claims.md#envisat-when-the-sensors-never-return). In three earlier missions the search was too slow or proved nothing. |
| Control cadence | When an executed hold is shorter than the planned hold, the certified error budget for the nominal endpoint shrinks in the same proportion. | Nominal motions pass for a quarter, a half and irregular parts of the hold; the transfer over the full hold is unchanged. Invalid widths, negative decay rates, excess defects and excess tube peaks are refused. This removes one known cause of refused performance commands, not every obstacle to progress. |
| Mixed fleets | When any fallback route under test comes close to the target, the geometry checks of the whole fleet use the observed target attitude. The far tracking laws stay in use until all chasers start close. | A declared mixed case passes that the envelope over all target rotations refused. The hashes of the plans and witnesses for all-far, staging and terminal cases are unchanged. |
| Contact and lock | The terminal set enters contact in coordinates relative to the target, with an interval for the fuel of every chaser. The measured adhesive force, moment and strain stay correlated through each held prediction. The search for an enclosure keeps the uncertainty that it starts with and grows only to cover new motion. A finite lock brakes the remaining motion before a rigid attachment is counted. | Component checks pass for the change of frame, momentum and work, an overload inside a hold, the force-and-moment state, containment of the trial set and the finite lock. Contact boundaries that earlier checks refused are proved with the same load limits. The completion path goes from a synthetic arrival through contact and lock with one chaser and shortened dwells. In the closed 300 m record all eight chasers passed contact and the finite lock, and detumbling ended with a proved dwell. The pads and the lock are declared models, not tested hardware. |
| Attached flight | The enclosures of state, geometry, inertia and load continue from one hold to the next. Sensors on the chasers observe the assembly. | Component checks pass for controlled and coasting continuation and for the test of rate and dwell on the whole set, under the declared mechanism and sensor model. In the closed 300 m record, the attached flight ran for 10,196 proved holds. The pad loads stayed within 78% of the declared capacity in detumbling and 74% in the deorbit; they are checked at the start and end of each control step and at recorded coast states, not continuously between them. |
| Entry crossing | The whole set of possible states must pass from above to below the entry altitude while the assembly descends in a coast. A crossing found numerically for one trajectory is not enough. | The closed 300 m record passes: every state in the set is above 120 km and descending at one instant, and below it one second later. Three burns near apoapsis used 615 kg of the 796 kg of fuel on board. Nothing below the crossing is modeled. |

[Claims and records](claims.md) lists the hash of every file of the central record.

Generated records stay in the gitignored `data/` and `results/` folders. Each record
keeps the exact hashes of its source and inputs, its outcomes and its limits. A later
change of the source does not upgrade an older run.

## Identification and timing

The adaptive estimator starts with a set of drag candidates and removes a candidate
only when it proves that the observations exclude it. The linked estimator assumes one
fixed affine actuator error for each chaser (a constant matrix and a constant bias
applied to the command) instead of an unrelated error in each hold. In the
[held-out comparison](claims.md#held-out-comparison-of-the-four-arms), its short
observation window removed none of the four drag candidates.

The [drag identifiability bound](drag-identifiability.md) shows why. The declared thruster
bias is larger than the acceleration difference between any two drag candidates. If the
bias may drift every 0.24 s, one admissible measurement record fits the whole drag prior
for 977.9 s at ranges of 2.1 m or more. The central approach of study v14 lasted 836.6 s and
stayed beyond 2.19 m, so no estimator can guarantee a contraction on it under that
assumption. For a bias that never changes, which the shipped estimator assumes, a numerical
check reaches the same result, but it is not proved.

The ledger therefore lists drag identification on the approach (L9) as Bounded: a proved
limit exists instead of a demonstrated result. A coast of the captured assembly gives no
guaranteed contraction for the first 3372 s when only satellite navigation observes it.

Longer and lower coasts do identify drag. On the disposal arc with its lowest point at
336 km, every admissible satellite navigation record is proved to leave at most 26% of the
drag prior, and on the last arc at most 31%. This was computed after the flight from the
recorded states ([certificate](drag-identifiability.md#certificate-that-drag-is-identified-on-a-coast)).

An online deadline must cover the complete command cycle: current observations, source
checks, feedback, admission, dispatch and resource commitment. The package holds no executor
with such a deadline. It can charge the time of planning to the flight
([below](#plans-that-start-after-their-computing-time)) and compare the time of every
command with a schedule ([below](#computing-time-of-every-command)).

By default the offline mission runner has no deadline. For every update it records the wall
time of planning, of the execution and of the full update. Both parts contain proofs:
planning proves its forecasts and fallback plans, and the execution proves the motion
of the holds. The execution time also includes the numerical motion, the synthetic
measurements and the storage of evidence. An update counts as a miss when it takes
longer than the physical time that it covers. A faster message transfer, solver or
median is not enough to establish the complete physical deadline.

The time of an update also contains work that no spacecraft would do: the simulated motion
and sensors and the storage of the record. `StageClock` (`mission/execution/stages.py`)
therefore records the time of each stage. The estimation, the proofs of a hold and its
command form the feedback time (`feedback_wall_s` in `update_wall_timing`), and the record
also keeps the longest feedback time of a single hold. `orbexa-results show` prints the
median. The part that each spacecraft needs with its own computer is
[measured separately](#one-computer-on-each-spacecraft).

The central mission of 2026-12-25 flew in this default mode, and every update missed the
deadline. A faster optimizer alone cannot change that. The mission used the
[CasADi backend](nonlinear-solver.md#backends), which solves the program several times
faster than GEKKO. Planning with its proofs still took at least 1.7 s, and the execution
part alone at least 3.1 s, for about 0.96 s of flight. Each update also records how long the
stored fallback plan still covers when the update starts. In this mission that time was
longer than the wall time of the update in all 868 updates after the first, by at least
1.5 s, so a plan that was already proved could have bridged one late update. The computer
had four logical processors (Intel Xeon at 2.3 GHz) and ran other missions at the same time.
This compares recorded times; it is not a flight in physical time. `orbexa-results show`
prints the miss rate, the smallest difference and the computer of a run.

A stored plan that retreats at once keeps the fleet safe but loses the approach. Two trials
continued saved states of one eight-chaser mission with a new plan only in every 13th
update, and the updates between flew the stored plan. That is 12.5 s between plans, about
the median time of a full update. The trials assumed that a plan takes no time. Near the
target, the largest distance of a chaser to its goal grew from 8.8 to 15.6 m in 60 updates;
with a plan in every update it fell to 8.5 m. Even a plan in every 4th update, or every
3.8 s, was too rare there: the distance grew to 11.7 m. Far from the target it fell from
69.6 to 52.1 m in 39 updates, instead of 42.1 m. The stored plan always covered at least
15.7 s more ([record](claims.md#bounded-results)). The study option
`planning_period_updates` flies a new mission with rare plans.

### Plans that start after their computing time

With the study option `planning_ahead_updates`, a plan gets the flight time of several
updates to be computed, and a plan that is not ready at its start is dropped. The stored
plan follows the optimized path and retreats only if no new plan takes over, so the
approach goes on although every hold flies a stored plan
([method](fleet-fallback.md#planning-ahead-of-the-motion)).

### Computing time of every command

The feedback of an update can take less time than the update and a command can still be
late, because some holds need more computing than others. The sensor setting
`processing_delay_s` therefore gives the computation a time of its own. Every packet waits
that long after its arrival before the navigation uses it, so the command of a hold can be
computed from data that is already there. `CommandSchedule` (`mission/execution/stages.py`)
then checks every command: its computation begins when the previous one has ended, but not
before its last packets arrive, and it must end when the hold starts. A late command delays
the next ones, also across updates. The record of each update holds the number of late
commands (`late_commands`) and the least margin (`least_command_margin_s`), and
`orbexa-results show` prints both for the mission.

Two spacecraft completed a mission in this mode on 2026-12-26, with plans that start 12
updates ahead, a delay of 0.25 s and 64 holds per update near the target. Every command of the
approach and every plan that was flown was ready in time:

| Target | Chasers | Commands | Least margin | Plans flown | Longest plan, of 11.5 s | Record |
|---|---|---|---|---|---|---|
| Small satellite | 2 | 32,736 | 0.035 s | 60 | 3.5 s | [claims](claims.md#the-same-satellite-with-every-plan-and-command-in-time) |
| Upper stage | 3 | 35,040 | 0.094 s | 62 | 3.5 s | [claims](claims.md#the-same-stage-with-every-plan-and-command-in-time) |

One command here is one hold of the whole fleet, and one process computed it for all chasers.

- The time for the simulated motion, the thruster realization and the storage of records is
  not feedback and is left out.
- The plan was computed in the same process while the simulated clock stood still. Its time
  is compared with its own limit. In a flight it would need a second processor.
- In this mode Python searches its memory for unused cycles of objects only between two
  updates (`UpdateCollections`), because such a search can take up to half a second in the
  middle of a hold. The time between the updates does not count as feedback: the cycles
  come from the integrators of the simulated motion, which a flight does not have.

### One computer on each spacecraft

One process computes the feedback of the whole fleet, but in a flight every spacecraft has
its own computer. While the fleet flies its stored plan, the command of a spacecraft needs
only its own state bounds, its own tracking law and the shared estimate of the target: the
distances between the spacecraft were proved before, for the whole plan. The mission
therefore marks the work that only one spacecraft needs with `own` of a meter
(`common/metering.py`, `StageClock`). Everything else counts as shared: the target estimate
and its prediction and the checks of the plan. The record of each update then holds a
second set of numbers, `own_computer_feedback_wall_s`, `own_computer_late_commands` and
`own_computer_least_command_margin_s`. They assume that every computer repeats the shared
part and computes its own part, each with a `CommandSchedule` of its own. The slowest
computer counts.

This rests on two assumptions. The computers have the speed of this one, and two products
reach every spacecraft within the processing delay: the measurement of the target's pose,
which the fleet shares, and the bounds on the target's orbit that each spacecraft infers
from its satellite navigation and its own relative position. Every computer intersects
these bounds, which is shared work. The time of this exchange would come out of the
recorded margins, and no radio link is simulated. The mission measures the work in one
process, not on separate computers. The
[next section](#each-spacecraft-in-a-process-of-its-own) checks this split.

`config/ahead-study.json` flies the Envisat mission with plans that start 14 updates, or
13.5 s, ahead. In a trial with 12 updates, or 11.5 s, one plan took 11.8 s and was too late.
The study uses 64 holds per update near the target. In a trial from a saved state, with a
computer on each spacecraft, 670 commands of 16 updates were late with 128 holds, and none
of the 6,784 commands of the next 106 updates with 64 (record
`ahead-trials-2026-12-26.json`, SHA-256
`272d079b629b433f3a0bf5b948fd14577ca3d311850d83ec67fd560ee0018426`).

A complete mission of this study
[arrived with every command and every flown plan in time](claims.md#envisat-with-a-computer-on-each-spacecraft),
if each spacecraft has a computer like the one used. Two earlier ones
[did not arrive](claims.md#two-earlier-missions-that-did-not-arrive).
Three rules follow from those two:

- The first guess of the optimizer may lie
  [inside the distance reserved](composite-approach.md) around a component of the target.
- A plan [leaves room](fleet-fallback.md#limits-of-a-path-that-a-stored-plan-will-follow)
  for the tubes of the next stored plan, between the chasers and to the target.
- After a retreat the fleet [returns together](deployment.md#return-after-a-fallback).

### Each spacecraft in a process of its own

On 2026-12-26, two saved states of an Envisat mission with eight chasers were continued, and
everything that the spacecraft measured, exchanged and commanded was saved. Then the feedback
of each chaser ran again in a process of its own. This process forgot the state bounds, the
measurements and the tracking laws of the other seven. For each hold it got the chaser's own
measurements, the measurement of the target's pose and the bounds on the target's orbit from
the others.

| | From the first station, updates 202 to 217 | Near the target, updates 803 to 820 |
|---|---|---|
| Commands that are bit for bit those of the mission | 4,096 of 4,096 | 9,216 of 9,216 |
| Processor time per update of 0.96 s, median and largest | 0.10 s, 0.12 s | 0.17 s, 0.27 s |
| Elapsed time per update, median and largest | 0.11 s, 0.25 s | 0.27 s, 0.73 s |
| Longest feedback of one hold | 0.06 s | 0.08 s |
| Satellite navigation measurements of the fleet | 2,048 | 2,304 |
| Of these, narrowed the bounds on the target's orbit | 391 | 340 |

- The target bounds and the own state bounds were also identical after every hold. The
  mission's feedback is therefore not a central computation: each spacecraft can make it from
  its own data and these two products.
- A spacecraft only has to send its bounds when its measurement narrows those of the fleet.
  This was so for about one measurement in six. A message is 12 exact numbers in fewer than
  400 bytes, so the fleet sent 7 to 9 kB per update.
- The elapsed time is longer because four missions and other work shared the four logical
  processors of the computer.
- The replay computes the commands and the navigation. It leaves out the fuel account, the
  check that the state bounds are still inside the tube and the records. The times are
  therefore shorter than those of one computer in the
  [complete mission](claims.md#envisat-with-a-computer-on-each-spacecraft).
- The plans came from the saved mission. Planning is still one computation for the whole
  fleet. The messages arrived in the order of the mission.

**Without any message.** In a second replay each chaser got nothing from the others: no
bounds on the target's orbit and no measurement of the target's pose. The commands of all
13,312 holds differed from those of the mission by at most `1.3e-10 m/s^2`, less than four
parts in a hundred million of the largest command. The bounds on its own state were less
than one part in a million wider. The position bounds on the target were 4 to 8 times wider,
up to 0.7 m, but they enter the relative motion only through small differences of gravity.
While the fleet flies a stored plan, a lost link between the spacecraft therefore does not
matter. A new plan does need the link. After 17 s without a measurement of the pose, its
error bound had grown from 1.1 mrad to 9 mrad.

This replay kept the motion of the mission and computed the commands beside it. It covers 16
and 18 updates. A longer time without messages was not computed.

## Comparisons and generalization

The [held-out comparison](claims.md#held-out-comparison-of-the-four-arms) flew three cases
with four arms each. The parameter estimate is adaptive or frozen, and the tube bandwidth
is dynamic or fixed. In each case the four arms had the same outcome, and so had the
[four arms of the central case](claims.md#the-four-arms-of-the-central-case).

Two different synthetic spacecraft completed their missions: a
[satellite](claims.md#mission-of-another-spacecraft) with two chasers and an
[upper stage](claims.md#mission-of-an-upper-stage) with three. An earlier run of the upper
stage stalled 2 to 3 m from its patches, because its fallback search could not keep three
chasers in one row apart and the fleet did not return to its reference afterwards. Both
causes are fixed, and the saved state of the stalled run then
[continued into docking](deployment.md#return-after-a-fallback).
[Mission configuration](configuration.md) describes the geometry, hardware, sensing,
deployment and completion inputs of both.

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
