# Mission readiness

The central study case is recorded as a complete sensed nonlinear mission, from the 300 m
payload release through all eight attachments, detumbling and disposal to the descending
120 km crossing. It completed three times in simulation: on 2026-12-24, and twice on
2026-12-25 with thrust that turns with the buses, the second time with a declared camera.
On 2026-12-26 it also completed with every command and every flown plan of the approach in
time, if each spacecraft has a computer like the declared one. This is not a statement about
other cases or flight hardware. The main open item is robustness. The
[Mission Studio](https://orbex-a.aaronjs.me/studio/) keeps recorded outcomes separate from
explanatory figures.

## Obligation ledger

This is the only list of what the project still has to show. An obligation closes in one
of two states. **Demonstrated** means that a closed record, bound to its source, meets
the gate. **Bounded** means that a proof or a measured limit is recorded instead. **Open**
means neither. Every closed state from L1 to L9 holds for the central study case only. L11
is about the central cases of two other spacecraft.

| ID | Obligation | Status | What is recorded | Closing gate | Evidence |
|---|---|---|---|---|---|
| L1 | Finite fallback renewal across the approach | Demonstrated | All eight chasers reached the terminal set after 869 updates; no plan expired. The approaches of the lower and upper cases also arrived | All chasers reach the whole-set terminal standoff set with no expiry | [plan W1 and W2](superpowers/plans/2026-11-24-completion.md) |
| L2 | Handoff from approach to contact | Demonstrated | Contact started from the proved endpoint of the same run | Contact starts from the authenticated endpoint of the L1 run | [plan W3](superpowers/plans/2026-11-24-completion.md) |
| L3 | Continuous contact and load bounds, lock impulse | Demonstrated | All eight attachments and one finite lock were admitted | All attachments complete under whole-step contact and load bounds | [finite contact](finite-contact.md) |
| L4 | Sensing after capture | Demonstrated | Chaser sensors drove detumbling and disposal; detumbling also completed with sensor gaps up to 120 s | A bounded assembly observer that handles gaps drives detumbling | [attached flight](attached-flight.md) |
| L5 | Coupled attitude and thrust | Demonstrated | A proved bound charges the thrust direction error of a turning bus in every hold. The central case completed a mission in which the simulated thrust turned with the simulated buses. The fuel of the attitude control before contact is a simulated value, at most 0.0032 kg per chaser, not a proved bound | The error of the delivered body-frame force is enclosed and charged at admission | [thrust pointing](nonlinear-navigation.md#thrust-direction-of-a-turning-bus), [record](claims.md#record-of-the-central-mission) |
| L6 | Detumbling, disposal burn and 120 km crossing in one record | Demonstrated | One record of 17,864 s of flight, from the release to the whole-set crossing | One closed record from release to the descending whole-set crossing | [plan W4](superpowers/plans/2026-11-24-completion.md) |
| L7 | Online deadline | Demonstrated | The central case completed a mission in which every command of the approach and every plan that was flown was ready in time, if each spacecraft has a computer like the declared one. Plans start 13.5 s after their observations. One plan was late, and the stored plan kept the fleet safe. The small satellite with two chasers and the upper stage with three did the same with one computer for the fleet. Without plans ahead of the motion the deadline is missed in every update. The clock of the simulation stands still during each computation, and no flight computer was used | Each hold meets the deadline on the declared computer, or the plant advances during the delay and the fallback keeps the hold safe | [timing](#identification-and-timing-remain-measurable-obligations), [satellite](claims.md#the-same-satellite-with-every-plan-and-command-in-time), [stage](claims.md#the-same-stage-with-every-plan-and-command-in-time), [Envisat](claims.md#envisat-with-a-computer-on-each-spacecraft) |
| L8 | Sensor visibility | Demonstrated | The central case completed a mission with a 30 deg camera fixed to each bus and occlusion checked. No sample was hidden, so the mission holds no gap. A 28.6 deg camera that points at the center of the target [lost it](claims.md#the-camera-that-lost-the-target) near the patches. With measurements between the chasers that mission [completed](claims.md#the-camera-mission-with-measurements-between-the-chasers), although four chasers did not see the target for their last 38 to 68 s. Gaps up to 4 s were flown on a 40-update prefix only | The central case completes with visibility on | [navigation](nonlinear-navigation.md#sensor-visibility), [record](claims.md#the-same-mission-with-a-declared-camera) |
| L9 | Drag identification | Bounded | No estimator can guarantee a smaller drag range on the recorded approach if the thruster bias may drift. A constant bias is checked numerically only. After capture, a certificate proves that drag is identified on the two low coasts of the recorded disposal; the mission did not use it while flying, and it would have moved the predicted crossing of 120 km by 0.23 km at most | A certified contraction on a mission, or a certified bound that excludes it | [drag identifiability](drag-identifiability.md) |
| L10 | Benefit of adaptation | Bounded | Adapting to drag has no benefit in this mission. All twelve arms of three held-out cases completed, and the arms of a case flew the same approach to within 0.08 mm. No drag candidate was excluded, and exact knowledge of the drag would change the tubes by at most about 0.01%. The dynamic bandwidth stayed at its upper bound. Most of the tube comes from the navigation error. Learning that error in flight did not change an approach with 18 times the range errors, and it ended one with 100 times, so the option was removed | A held-out factorial of adaptive or frozen estimate and dynamic or fixed tube | [record](claims.md#held-out-comparison-of-the-four-arms), [what adaptation can improve](control-foundations.md#what-adaptation-can-improve) |
| L11 | Other spacecraft | Demonstrated | A synthetic satellite with two chasers completed two missions and a synthetic upper stage with three chasers completed one, each from the release to the whole-set crossing | Both complete a mission, or the cause that stops them is recorded | [satellite](claims.md#mission-of-another-spacecraft), [upper stage](claims.md#mission-of-an-upper-stage) |
| L12 | Robustness | Open | Nine cases are declared in `config/robustness-study.json`. The reference case and the slow and fast spin [completed](claims.md#robustness-study-first-missions); the study was then started again with a changed controller. Its reference case and the cases with larger sensor errors, lost measurements, larger thruster errors, and less and more drag completed. The fast spin was then [refused at the lock](claims.md#the-fast-spin-that-was-refused-at-the-lock), whose proof left too little margin; a refused lock is now tried with a longer duration. The case with a narrow camera [failed](claims.md#the-camera-that-lost-the-target), because four chasers lost sight of the target near their patches. The same case with measurements between the chasers [completed](claims.md#the-camera-mission-with-measurements-between-the-chasers), and so did a development mission with such measurements and [100 times the range errors](claims.md#a-mission-with-100-times-the-range-errors) | A held-out sweep over spin, drag, sensing and actuator error | issue 69 |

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
| Independent feedback | None in the package. Earlier versions held unused classes that prepared a fallback plan in a separate process; they were removed and remain in the Git history. The mission runner plans and simulates in turn, without a deadline. | One closed sensed run of the removed classes executed 2,200 fleet holds over 66.09 s. It continued past the expiry of the original plan with an independently rebuilt extension. It still missed the physical time limit of 30 ms per hold. |
| Bounded navigation | The filter bounds the velocity with several earlier positions and the history of admitted accelerations. A measurement that contradicts the bounds marks the filter `INCONSISTENT` permanently. | Checks pass for analytic histories, dropped history, changed caches and unsupported histories. The physical bounds on the sensor errors and the time stamps stay as declared. |
| Near-target fallback | The held command already contains the reference acceleration, so the two largely cancel in the tracking error. The error bound uses this; it is smaller and still valid. Near the target, the feedback uses the declared shorter hold. Optional longer stopping maneuvers are tried only after the first durations have given no plan. | Complete fallback plans pass the component, peer, input, entry and fuel checks at staging, at the terminal set and in a declared case that closes at 0.5 m/s near the target. These plans were installed. They are not docking trajectories that were flown. A development run from a 45 m release flew 258 updates and staged one of eight chasers; from update 252 it flew mostly fallback holds and stalled, because the turning reflector sweeps past the fixed holding points. Retreats near the target now turn with it. A complete run with these retreats fell back again at update 337, when the last chaser came in beside its staged neighbors. Every chaser now has its own tracking law on a fallback route. A continuation from update 320 with this change staged all eight chasers and entered docking without a fallback hold. A complete central run from 45 m then brought all eight chasers to a proved arrival after 470 updates; fallback holds were flown only in update 0. The central run from 300 m did the same after 869 updates, with a proved translation fuel bound of 0.34 to 0.43 kg per chaser. This is one case, computed slower than physical time; its contact and later stages are not part of this evidence. |
| Control cadence | When an executed hold is shorter than the planned hold, the certified error budget for the nominal endpoint shrinks in the same proportion. | Nominal motions pass for a quarter, a half and irregular parts of the hold; the transfer over the full hold is unchanged. Invalid widths, negative decay rates, excess defects and excess tube peaks are refused. This removes one known cause of refused performance commands, not every obstacle to progress. |
| Mixed fleets | When any fallback route under test comes close to the target, the geometry checks of the whole fleet use the observed target attitude. The far tracking laws stay in use until all chasers start close. | A declared mixed case passes that the envelope over all target rotations refused. The hashes of the plans and witnesses for all-far, staging and terminal cases are unchanged. |
| Contact and lock | The terminal set enters contact in coordinates relative to the target, with an interval for the fuel of every chaser. The measured adhesive force, moment and strain stay correlated through each held prediction. The search for an enclosure keeps the uncertainty that it starts with and grows only to cover new motion. A finite lock brakes the remaining motion before a rigid attachment is counted. | Component checks pass for the change of frame, momentum and work, an overload inside a hold, the force-and-moment state, containment of the trial set and the finite lock. Contact boundaries that earlier checks refused are proved with the same load limits. The completion path goes from a synthetic arrival through contact and lock with one chaser and shortened dwells. The arrival of the 45 m run was completed from its saved record with newer code: all eight chasers passed contact and the finite lock, and detumbling ended with a proved dwell. The 300 m run did the same from its own endpoint, in a copy of the run resumed after its last update: contact speed is proved at most 6.5 mm/s of the 10 mm/s limit. The closed 300 m record contains the same stages in one run. The pads and the lock are declared models, not tested hardware. |
| Attached flight | The enclosures of state, geometry, inertia and load continue from one hold to the next. Sensors on the chasers observe the assembly. | Component checks pass for controlled and coasting continuation and for the test of rate and dwell on the whole set, under the declared mechanism and sensor model. In the closed 300 m record, the attached flight ran for 10,196 proved holds. The pad loads stayed within 78% of the declared capacity in detumbling and 74% in the deorbit; they are checked at the start and end of each control step and at recorded coast states, not continuously between them. |
| Entry crossing | The whole set of possible states must pass from above to below the entry altitude while the assembly descends in a coast. A crossing found numerically for one trajectory is not enough. | The closed 300 m record passes: every state in the set is above 120 km and descending at one instant, and below it one second later. Three burns near apoapsis used 615 kg of the 796 kg of fuel on board. Nothing below the crossing is modeled. |

[Claims and records](claims.md) lists the hash of every file of the central record.

Generated records stay in the gitignored `data/` and `results/` folders. Each record
keeps the exact hashes of its source and inputs, its outcomes and its limits. A later
change of the source does not upgrade an older run.

## Identification and timing remain measurable obligations

The adaptive estimator starts with a set of drag candidates and removes a candidate
only when it proves that the observations exclude it. The linked estimator assumes one
fixed affine actuator error for each chaser (a constant matrix and a constant bias
applied to the command) instead of an unrelated error in each hold. In the recorded
comparison below, its short observation window removes no drag candidate.

The [drag identifiability bound](drag-identifiability.md) shows why. The declared thruster
bias is larger than the acceleration difference between any two drag candidates. If the
bias may drift every 0.24 s, one admissible measurement record fits the whole drag prior
for 977.9 s at ranges of 2.1 m or more. The central approach of study v14 lasted 836.6 s and
stayed beyond 2.19 m, so no estimator can guarantee a contraction on it under that
assumption. For a bias that never changes, which the shipped estimator assumes, a numerical
check reaches the same result, but it is not proved.

The [completion plan](superpowers/plans/2026-11-24-completion.md) therefore lists drag
identification on the approach (its item L9) as Bounded: a proved limit exists instead
of a demonstrated result. A coast of the captured assembly gives no guaranteed
contraction for the first 3372 s when only satellite navigation observes it.

Longer and lower coasts do identify drag. On the disposal arc with its lowest point at
336 km, every admissible satellite navigation record is proved to leave at most 43% of the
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

A faster optimizer alone cannot meet the deadline. The central mission of 2026-12-25 used
the [CasADi backend](nonlinear-solver.md#backends), which solves the program several times
faster than GEKKO. Planning with its proofs still took 1.9 s in the median and at least
1.7 s. The execution part alone took 6.3 s in the median and at least 3.1 s, for about
0.96 s of flight. The deadline stays out of reach until the proofs become faster.

Each update also records how long the stored fallback plan still covers when the update
starts. In the central mission of 2026-12-25 that time was longer than the wall time of
the update in all 868 updates after the first. The smallest difference was 1.5 s (26.5 s
of plan for 24.9 s of computing), and the median ratio was 5.7. The first update has no
plan yet. One late update could therefore be bridged by a plan that was already proved.
This is a comparison of recorded times, not a flight in physical time. The computer had
four logical processors (Intel Xeon at 2.3 GHz) and ran other missions at the same time.
`orbexa-results show` prints the miss rate, the smallest difference and the computer of a
run.

The time of an update also contains work that no spacecraft would do: the simulated motion
and sensors and the storage of the record. `StageClock` (`mission/execution/stages.py`)
therefore records the time of each stage. The estimation, the proofs of a hold and its
command form the feedback time (`feedback_wall_s` in `update_wall_timing`), and the record
also keeps the longest feedback time of a single hold. `orbexa-results show` prints the
median. In a trial with the eight chasers of the Envisat mission near the target, it was
5.1 s of a 14 s update for 0.96 s of flight, all in one process. The proof of the hold took
2.8 s of it and the navigation 1.8 s. The part that each spacecraft needs with its own
computer is [measured separately](#one-computer-on-each-spacecraft).

A second experiment of 2026-12-24 shows what rare plans do to the approach. Two saved
states of one eight-chaser mission (lower case) were continued with a new plan only in
every n-th update, and the updates between flew the stored fallback plan. Every 13th
update means 12.5 s between plans, about the median time of a full update. The table
gives the largest distance of a chaser to its goal.

| Start | Updates flown | Plan in every update | Every 2nd | Every 4th | Every 13th |
|---|---|---|---|---|---|
| 69.6 m | 39 | 42.1 m | 42.1 m | 42.3 m | 52.1 m |
| 8.8 m | 60 | 8.5 m | not run | 11.7 m | 15.6 m |

- Safety held. Every update was valid, and the stored plan always covered at least 15.7 s
  more.
- Far from the target, rare plans cost distance only when they are very rare.
- Near the target, the approach is lost. The stored plan is a retreat, so the fleet moved
  away even with a plan every 3.8 s. With a plan in every update the mission entered the
  phase in which the chasers take their stations; with rare plans it did not.

This is the favorable case, because each plan used the state of its own update as if it
had been computed in no time. A real delay would also need the plan to be made for a later
state. So a stored plan that only retreats keeps the fleet safe but loses the approach. The
study option `planning_period_updates` flies a new mission with rare plans.

In one of the three planned updates of the 12.5 s case from 69.6 m, the fleet flew the
stored plan for at least a part of the update.

### Plans that start after their computing time

With the study option `planning_ahead_updates`, a plan gets the flight time of several
updates to be computed. The stored plan now follows the optimized path and retreats only
if no new plan takes over ([method](fleet-fallback.md#planning-ahead-of-the-motion)). On
2026-12-26, saved states of an Envisat mission with eight chasers were continued in this
mode, with horizons of 16 points and the deployment of `config/ahead-study.json`.

| Part of the approach | Flight time for a plan | Plans | Computing per plan | Distance to the reference after the return |
|---|---|---|---|---|
| Deployment, updates 585 to 618 | 11.5 s | 3 | 8.5 to 10.5 s | up to 7 mm |
| Way to the last stations, updates 746 to 783 | 11.5 s | 4 | 8.6 to 11.8 s, one too late | up to 7 mm |

- Each trial began with a [return](deployment.md#return-after-a-fallback) to the slower
  reference of this study, over up to 3 m. After that the fleet stayed on it, although no
  hold flew a performance plan. With rare plans that begin a retreat at once, the fleet
  moved away from the target, as shown above.
- The late plan was dropped, as the rule demands. The computer ran five other programs at
  that time. The study now gives a plan 14 updates (13.4 s).
- The stored plan always covered at least 21 s more.

This shows that a plan with a real delay can hold the approach. It does not show the deadline
of a complete mission: the simulated clock stands still while a job runs, and these trials
did not time the commands. [Later trials](#one-computer-on-each-spacecraft) did, and one of
them docked.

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
Earlier trials continued saved states of the mission of the small satellite:

| Part of the approach | Holds per update | Commands | Late commands | Least margin | Feedback per update of 0.96 s |
|---|---|---|---|---|---|
| Way to the stations, updates 422 to 431 | 128 | 1280 | 0 | 0.15 s | 0.87 to 0.94 s |
| End of docking, updates 707 to 719 | 128 | 1664 | 0 | 0.04 s | 0.92 to 1.03 s |
| Docking until the contact position, updates 656 to 720 | 64 | 4160 | 0 | 0.09 s | 0.50 to 0.87 s |

- The two chasers shared one process. The computer had four logical processors (Intel Xeon
  at 2.3 GHz) and ran other missions, but this process had a higher priority.
- The time for the simulated motion, the thruster realization and the storage of records is
  not feedback and is left out.
- The plan was computed in the same process while the simulated clock stood still. Its time
  is compared with its own limit. In a flight it would need a second processor.
- All five plans of the last part were ready in time, after 2.6 to 2.7 s of the 11.5 s that
  each had. The time of a plan includes the drag identification before it, about 0.2 s,
  because only the plan uses its result.
- With the delay, the bounds on the states grow a little. The mission and both docking parts
  still reached the contact position.
- In this mode Python searches its memory for unused cycles of objects only between two
  updates (`UpdateCollections`). Before, such a search took up to half a second in the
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
these bounds, which is shared work. The time of this exchange would come out of the margins
below, and no radio link is simulated. The mission measures the work in one process, not on
separate computers. The [next section](#each-spacecraft-in-a-process-of-its-own) checks this
split.

On 2026-12-26, saved states of an Envisat mission with eight chasers were continued with
the settings of `config/ahead-study.json`: plans 14 updates ahead, a processing delay of
0.25 s and 64 holds per update near the target. The feedback of one computer includes the
shared part.

| Part of the approach | Commands | Late commands | Least margin | One computer per update of 0.96 s | Whole fleet in one process |
|---|---|---|---|---|---|
| Deployment, updates 609 to 672 | 4,992 | 0 | 0.14 s | 0.46 to 0.86 s | 1.5 to 2.7 s |
| Last stations until the contact position, updates 838 to 943 | 6,784 | 0 | 0.09 s | 0.46 to 0.75 s | 1.4 to 2.3 s |

- The record is `ahead-trials-2026-12-26.json`, SHA-256
  `272d079b629b433f3a0bf5b948fd14577ca3d311850d83ec67fd560ee0018426`.
- The computation of 12 plans began in these parts. All were ready after 5.5 to 8.5 s of
  the 13.4 s that each had.
- Before each trial reached its first new plan, it flew the saved one with 128 holds per
  update. In updates 822 to 837 of the second part this made 670 commands late. That is why
  the study now uses 64 holds.
- Four other missions ran on the computer. This process had a higher priority.
- Two other trials flew the way to the last stations. In both, the plan that was started at
  update 786 was refused. After an earlier retreat, one chaser waited 9 cm away from its
  reference. The controller closes such a distance only slowly, and a
  [return](deployment.md#return-after-a-fallback) began only at 10 cm. Two chasers were
  then too close for any return path. The fleet flew its stored retreat from 1.15 m to
  about 2.3 m. The next plan was accepted and the fleet came back. Now a return begins at
  4 cm. With it, the same 64 updates passed without a refusal.

Study `nonlinear-envisat-ahead-2026-12-26-v2` then flew the whole approach in this mode. The
third mission of this study [completed](claims.md#envisat-with-a-computer-on-each-spacecraft).
The fleet arrived after 1,036 updates. With a computer on each spacecraft, all 52,384 commands
were ready in time, the closest one 0.107 s before its hold, and so were all 72 plans that it
flew, after at most 11.2 s of 13.5 s. One other plan was 1.1 s too late. The fleet flew on
along its stored retreat and returned with the next plan.

The first two missions of this study
[did not arrive](claims.md#two-earlier-missions-that-did-not-arrive) within their 1,200
updates, although their commands were in time too. They led to these changes:

- In the first one the optimizer refused seven plans, because its first guess for one chaser
  lay inside the distance reserved around a component of the target. Plans may now
  [start there](composite-approach.md).
- In the second one three plans were refused because the optimizer had planned two chasers
  too close for the tubes of the next stored plan. A plan now
  [leaves this room](fleet-fallback.md#limits-of-a-path-that-a-stored-plan-will-follow), also
  to the target.
- After a retreat of about 3 m the chasers returned to their stations one after the other,
  which took more than 200 updates. The fleet now
  [returns together](deployment.md#return-after-a-fallback).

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
- The elapsed time is longer because four missions and other work shared the four cores.
- The replay computes the commands and the navigation. It leaves out the fuel account, the
  check that the state bounds are still inside the tube and the records. The times are
  therefore shorter than those of one computer in the table above.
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

The closed v6 development comparison (study `nonlinear-envisat-2026-10-19-v6`) has four
arms of 22 updates each. The parameter estimate is adaptive or frozen, and the tube
bandwidth is dynamic or fixed. Each arm has 704 acknowledged fleet holds and 21.1496
simulated seconds. All 88 updates take longer than the physical time that they cover,
and all four drag candidates remain. An audit authenticated the source and native
outputs, the complete archives, the measured packets, the links between certificates and
the exact fuel and effort ledgers. It did not rerun every interval differential proof.
These cases informed development and are not held out.

Two different synthetic spacecraft completed their missions in one run each: a satellite
with two chasers and an [upper stage](claims.md#mission-of-an-upper-stage) with three. An
earlier run of the upper stage stalled 2 to 3 m from its patches, because its fallback
search could not keep three chasers in one row apart and the fleet did not return to its
reference afterwards. Both causes are fixed, and the saved state of the stalled run then
[continued into docking](deployment.md#return-after-a-fallback). The
[completion plan](superpowers/plans/2026-11-24-completion.md) records the causes.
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
