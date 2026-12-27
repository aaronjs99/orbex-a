# ORBEX-A completion and release plan

> For agentic workers: execute with subagent-driven-development and review each
> workstream independently. Repository rules prohibit test and validation
> infrastructure. Run qualifications as real examples. Their inputs go in
> `./data/` and their evidence in `./results/`; both are gitignored (see W1b).

## Decisions recorded (24 November 2026)

- **Timing hardware:** no fixed reference machine. Each run records its host
  fingerprint: CPU model, core count, OS, Python, IPOPT and GEKKO versions.
  L7 is measured and reported per host.
- **Paper:** the conference paper is already published: *Capturing Tumbling
  Objects in Orbit with Adaptive Tube Model Predictive Control*, IEEE Aerospace
  Conference 2025, doi:10.1109/AERO63441.2025.11068695, linked from
  aaronjs.me/research/orbex-a/. The completion results become a follow-up
  journal paper. W9 keeps the conference figures reproducible through the
  analytical reproduction APIs and adds the new results.
- **Data and results:** stored in the checkout under `./data/` and
  `./results/`, with one modular layout (W1b). This replaces
  `../orbexa-output/`.

**Goal:** Close every open claim in [mission readiness](../../mission-readiness.md).
Then publish the paper results package and a tagged final release.

**Done means:** Every item in the obligation ledger ends in one of two states.
**Demonstrated** means a source-bound closed record satisfies the gate.
**Bounded** means a rigorous negative or limit result exists: a proof, a
certified bound, or a measured characterisation that the paper states as a
finding. "Under investigation", "remains unverified" and "still needs" may not
appear in the released docs.

**Architecture constraints (from `AGENTS.md`):** Keep the GEKKO/IPOPT nonlinear
path as the reference. Any added proposal backend must pass the same independent
admission. Keep the formulation and solver boundaries. Keep the `orbexa` → `scripts/`
mapping and the user's paper layout. Commit no generated evidence and no PDFs.

## Termination rule

This plan exists so the project actually ends. These four rules make that happen.

1. **Ledger freeze.** Phase 0 records the complete obligation ledger. A new
   obligation found later is either fixed within the workstream that found it,
   or recorded there as a declared modelling assumption. The ledger does not grow.
2. **Attempt budget.** Each gate gets a fixed number of design iterations,
   listed per workstream. When the budget is spent, the workstream writes up its
   strongest certified bound. The item closes as Bounded with the failure cause
   recorded.
3. **No retroactive upgrades.** Every result names its source hash. A change to
   the source means rerunning the affected cases.
4. **One release candidate.** Studies run once, on a frozen release-candidate
   source (Phase 5). A defect found after the freeze reopens only the cases it
   affects.

## Obligation ledger

The ledger, with the status, gate and evidence of L1 to L12, is in
[mission readiness](../../mission-readiness.md). This plan holds the work that closes it.

## Dependency order

```
W0 ─► W1b ─► W1 ─► W2 ─► W3 ─► W4 ─┐
                   W5 ─────────────┤
                   W6 ─► W7 ───────┼─► W8 (frozen RC) ─► W9 paper ─► W10 release
                   WS standards ───┘
```

W2→W3→W4 is the critical path. W5, W6 and W7 run in parallel with it. All three
must merge before the release-candidate freeze.

## W0 Ledger and scope freeze

- [x] Make `docs/mission-readiness.md` the single ledger, with a status column and an evidence column.
- [x] Remove "current changes" narration from `README.md` and `research-review.md`. Point both to the ledger.
- [x] Record the user's decisions in this plan (see Decisions recorded).

## W1b Data and results layout

Files: `scripts/common/layout.py`, `scripts/cli/*.py`, `serve.py`, `scripts/studies/request.py`, `scripts/service/contracts.py`, `.gitignore`, `README.md`, `INSTALL.md` and the affected guides.

This follows the convention `orbexa-generate-demo` already used: raw records go in `data/` and rendered artifacts in `results/`.

- [x] `ProjectLayout` in `scripts/common/layout.py` resolves `data_root` and `results_root` from `ORBEXA_DATA` / `ORBEXA_RESULTS`, otherwise `<checkout>/data` and `<checkout>/results` (the working directory for a wheel).
- [x] `--output-dir` is optional on every CLI. Nonlinear arms default to `data/nonlinear/<case>/<adaptation>-<bandwidth>/<UTC run id>/`, `run_mission` to `data/mission/<run id>/`, `complete_mission` to `data/completion/<run id>/`, live jobs to `data/live-jobs/` and Studio viewers to `results/studio/`.
- [x] Output guards refuse checkout paths outside `data/` and `results/`, which protects `scripts/`, `config/`, `paper/` and `docs/`. They used to refuse the whole checkout.
- [x] `.gitignore` re-includes `data/paper/`, which `data/*` had been hiding.
- [x] Replace every `../orbexa-output` reference in code and docs.
- [x] A run catalog (`results/index.jsonl`) and the `orbexa-results list/show/clean` command. An entry holds the outcome, host, solver versions and deadline misses of one run.

## W1 Environment and baseline reproduction

Files: `install_dependencies.sh`, `INSTALL.md`.

- [x] Install `.[certification,studio,video]` into a clean environment. Record the exact versions in the source manifest. Done on 2026-12-25 with Python 3.13: all six commands start, and three updates of the two-chaser study flown from the installed package equal those of the checkout except for wall times and hashes. The source manifest records the versions of Python and the packages.
- [x] Rerun the central case, adaptive/dynamic arm. The closed v6 study has been replaced, so the refusal sequence of v6 was not reproduced; study v14 is the baseline.
- [x] Write the failure-cause table. The other three arms belong to the held-out factorial (W8).

| Central adaptive/dynamic run, study v14 | Recorded |
|---|---|
| First refused renewal | None. The search rejected 115 candidate routes, and each search still found a plan |
| Shortest remaining proved window | 27.2 updates (median 51.6), about 26 s of flight |
| Smallest fallback fuel left | 4.48 kg of 10 kg per chaser, at arrival |
| Largest update time | 25.7 s |

## W2 Approach completion (L1). Budget: 4 iterations

Files: `control/fallback/{refuge,plan,fuel,runtime}.py`, `mission/safety/{candidates,planner,resources}.py`, `mission/runner.py`.

- [x] Rank and tighten the reserve overbounds: not needed, decided on 2026-12-25. In the central, lower and upper approaches no renewal was refused, and at least 4.4 kg of the 10 kg fallback fuel was left for every chaser (issue 42).
- [x] Expand the renewal candidates (issue 43): earlier renewal before the expiry margin, mixed staging/terminal successors and shorter-hold successors. Closed on 2026-12-25 by other changes, which remove the causes of the observed stalls. Retreats turn with the target, a planned path can come before the braking, routes leave room for the fallback tubes of standing chasers, far braking respects the limit of its tracking law, and the fleet starts a new reference after a fallback. The saved state of the stalled upper stage continued into docking without a fallback hold. The first-refusal-continues selection is unchanged. The three listed candidates were not built, because no recorded refusal needs them any more.
- [x] Renewal-horizon monitor: not needed, decided on 2026-12-25. The stored plan always covered at least 26 s more in the central, lower and upper approaches (issue 44).
- [x] Gate: the central-case adaptive/dynamic run reaches the terminal set for all 8 chasers. Record the zero-expiry, fuel and update count.
  - Closed on 2026-12-24 by the central adaptive/dynamic run from 300 m (study v14, commit `5457d82`), in one process without a resume. The terminal set was reached with all eight chasers after 870 updates and 27,840 fleet holds, about 837 s of flight. All 6,952 native solves were accepted, fallback holds were flown only in update 0 (32 holds), and the run recorded no failure event, so no plan expired. The whole set entered before the deadline and stayed for the five required updates, with a proved position bound of at most 30.2 mm of the 40 mm limit. The smallest sampled center distance between chasers was 1.48 m (limit 1.3 m).
  - The proved upper bound on the translation fuel is 0.32 to 0.41 kg per chaser, 2.94 kg for all eight. It is a bound from the applied inputs, not measured fuel, and it excludes attitude fuel.
  - An update took 11.5 s in the median and 25.7 s at most, or 11.9 s and 36.9 s with the snapshots between updates, 3.3 h in total. Every update missed physical time (issue 53).
  - An earlier run (study v13) arrived after the same number of updates, holds and solves, but its record was lost with its computer. For this run the summary, the fuel record and the hashes of the full record are kept in the owner's Drive. The full record of several GB is only on the computer that made it.

  - The lower and the upper case of the same study reached the terminal set on 2026-12-25, after 870 and 869 updates. Fallback holds were flown only in update 0. Both runs were resumed after interruptions of the computer.

## W3 Contact, lock and handoff (L2, L3). Budget: 4 iterations

Files: `mission/lifecycle/nonlinear/{boundary,coordinator}.py`, `mission/contact/{simulator,capture,enclosure}.py`, `mission/contact/lock/transition.py`, `control/terminal/contact.py`.

- [x] Wire `orbexa-run-nonlinear` so that it continues straight into completion from the authenticated approach journal. The manual terminal path and its analytical controller are removed.
- [x] Carry the remaining tube, fuel and clock uncertainty through the contact chart. No separate re-sampling. The attitude fuel stays a simulated value without a proved bound (at most 0.0032 kg per chaser in the central mission of study v17).
- [x] Close the rigid-lock impulse certificate: bound the momentum jump and the pad load over the lock transition interval.
- [x] Record the assembly mass and inertia after each of the eight engagements. The coupled contact flow carries each bus's own mass and inertia, and one joint lock makes all joints rigid.
- [x] Gate: eight certified attachments start from L1's run endpoint.
  - Closed on 2026-12-24 from the endpoint of the 300 m run that closed W2. A copy of that run was resumed after its last update, with the run's own source and hold record. Contact began about 7 s after arrival. All eight chasers were bonded and the finite lock was admitted 12.7 s after arrival. The proved bounds are at most 6.5 mm/s of the 10 mm/s contact speed limit and 79.6 mm of the 100 mm latch length.
  - Detumbling from this lock took 614 s and 1.2 kg of fuel. The rate fell from 0.042 rad/s to 5.2e-6 rad/s and stayed below 1e-5 rad/s for the required 30 s, proved for the whole state set. The attachment loads stayed within the declared pad capacity.
  - The copy was stopped before the deorbit. The original run computed the same stages itself and closed the W4 gate below.
  - On 2026-12-24 the saved arrival of the 45 m run above was completed outside the study runner, with newer code and the fuel accounting of its own journal. All eight chasers were fully bonded within 12 s, the finite lock was admitted, and detumbling ended with a proved dwell. A replay of an earlier arrival gave the same outcome, with at most 65% of the 0.01 m/s contact speed limit and 80% of the 0.1 m latch length. It did not close the gate: the run was not the 300 m case and the completion was not part of its record.

## W4 Attached flight to entry (L4–L6). Budget: 3 iterations

Files: `mission/attached/{assembly/model,propulsion,detumbling}.py`, `mission/attached/disposal/{simulator,axis,preview}.py`, `mission/lifecycle/{lifecycle,nonlinear/observers}.py`, `mission/approach/physical/attitude.py`.

- [x] Assembly observation interface: chaser-carried sensors produce bounded assembly pose/rate, and the carried state set bridges sensor gaps (`attached/assembly/observation.py`, declared by `completion.sensing`).
  - Detumbling from the recorded capture completed with gaps of 10, 60 and 120 s in the same 614 s as without gaps (issue 49, [guide](../../attached-flight.md)).
- [x] Coupled attitude/nozzle allocation for approach and attached flight. Charge an enclosed delivered-force error as actuator uncertainty in admission.
  - The bound, its charge in the actuator prior and the check of the flown attitude are in place (`control/pointing.py`, [guide](../../nonlinear-navigation.md#thrust-direction-of-a-turning-bus)). Since 2026-12-25 the simulated force also follows the simulated attitude (`mission/approach/physical/flight.py`). Closed on 2026-12-25 by the central mission of study v17 (869 updates, 17,864 s, [record](../../claims.md#record-of-the-central-mission)), in one process without a resume. After capture, the proved flow of the assembly turns the thrust with every attitude in its state set, so no separate charge is needed. The attitude fuel before contact stays a simulated value.
- [x] Run detumbling → disposal burn → coast → the descending whole-set 120 km bracket in one `MissionLifecycle` record.
- [x] Gate: one closed record from 300 m release to entry for the central case.
  - Closed on 2026-12-24 by the run that closed W2 (study v14, commit `5457d82`), in one process without a resume. The record covers 17,856 s of flight (4.96 h) and took 7.9 h to compute. All five stages succeeded: approach, chaser attitude, attachment, detumbling and deorbit.
  - The deorbit took 16,393 s, with three burns around apoapsis of 1,356, 1,630 and 1,580 s. It used 617 kg of the 796 kg of fuel on board and left 178 kg. The ideal impulsive minimum for the same strategy is 579 kg. The osculating perigee was 798 km at the start of the stage, 85 km when the last burn window ended, and reached the 80 km target 5.6 min later without thrust, which ended the powered phase.
  - The crossing is proved for the whole state set: every state is above 120 km and descending at one instant (120.127 km or higher), and below 120 km one second later (119.934 km or lower).
  - The largest pad load was 79% of the declared capacity in detumbling and 74% in the deorbit. Loads are checked at the start and end of each control step and at recorded coast states, not continuously between them.
  - Limits: one case and one configuration. The chaser attitude before contact is a separate replay after the approach (L5, issue 50), so its fuel is not bounded together with the translation. The model ends at the crossing.
  - The mission report, study metrics, a deorbit track and the hashes of the full record are kept in the owner's Drive.
  - On 2026-12-24 a numerical deorbit from a state after detumbling needed three burns around apoapsis and 611 kg of 772 kg, and reached 120 km after 4.6 h. It carried no enclosure and no load proof. The proved version of the same stage did not finish: it had descended to 371 km after 3.2 h of simulated flight, with 353 kg of fuel left and its perigee at 267 km, when the computer was replaced. Its record is lost.

## W5 Online execution (L7). Budget: 4 iterations

Files: `mission/execution/{coordinator,plant}.py`, `evidence/journal.py`, `solvers/gekko/{tube,solver}.py`, optional `solvers/casadi/`.

- [x] Physical-time mode. Built on 2026-12-26 as `planning_ahead_updates`: a plan starts after its computing time, and the stored plan follows the optimized path until then ([method](../../fleet-fallback.md#planning-ahead-of-the-motion)). The computing of the holds is recorded but does not delay them. The decision of 2026-12-25 was not to build it, because rare plans lost the approach near the target even when they took no time ([timing](../../mission-readiness.md#identification-and-timing-remain-measurable-obligations), issue 52). Those plans began a retreat at once; the new ones follow the optimizer first.
- [x] Profile the complete command cycle. Attack the largest costs first: per-agent proof parallelism, warm starts, cached geometry and incremental admission.
  - Measured on 2026-11-25 with a capped central adaptive/dynamic run (`--steps 3`, one machine, no hardware claim): 3 updates take about 40 to 70 s wall, depending on machine load. Per update, planning and proof take 3.2 to 4.8 s and execution qualification takes 4.6, 10.2 and 13 s for updates 0, 1 and 2.
  - cProfile ranks `exact_record`/`fingerprint` (control/fallback/refuge.py) and `SpacecraftGeometry.fingerprint` (models/geometry/composite.py) highest, but both changes were tried and neither gave a reliable wall-clock gain (alternating base/new runs: 73.1 vs 67.1 s, then 66.9 vs 67.0 s). Both were dropped. cProfile overstates many small calls, so a profile rank alone is not a speed-up.
  - Superseded by the 153-update run below: the earlier 9-update check was too short to see growth.
  - Measured on 2026-12-09 with an uncapped central adaptive/dynamic run stopped at update 153 (148 s of flight, 257.6 m from the goal, still in the carrier transfer, one machine, no hardware claim). Mean wall time per update rose steadily: 25.4 s (updates 1 to 20), 29.4, 28.8, 29.7, 30.3, 32.2, 38.4 (updates 121 to 140) and 54.2 s (updates 141 to 153, minimum 49.7 s). At the last rate, reaching the standoff set (about 1,050 updates at the observed 0.29 m/s closing speed) cannot finish in a practical time. This blocks the L1 gate, a full central run.
  - py-spy profiles with no pause (10 Hz), taken early (updates 1 to 9) and late (about update 150), scaled to each phase's update time: `_performance_successor` rose from 2.6 s to 20.9 s per update, `NonlinearSafetyPlanner.prepare_successor` from 1.4 to 14.5 s, `construct_refuge_plan` from 0.8 to 10.6 s, and the fallback `fingerprint` and `exact_record` from about 1 s each to 8.7 and 6.3 s. The late profile was taken after the sharp rise began (see the second effect below), so its refuge-construction share reflects that regime, not the gradual growth.
  - Corrected on 2026-12-10 by a 140-update rerun of the same case (`update_wall_timing` in its run record, and a logging wrapper on `construct_refuge_plan` that is not committed). The earlier candidate cause below was mostly wrong. Seeding the navigation filter with 50,000 fake packet ids from the start added only about 4 s to early updates (mean 27 s against 23 s unseeded), so the ever-growing packet-id list explains about a tenth of the growth.
  - Where the time goes, mean seconds per update by 20-update block: planning and proof 6.6, 6.6, 7.1, 7.5, 7.6, 9.0, 8.6; execution qualification 17.8, 21.1, 23.7, 26.7, 26.4, 25.3, 29.9; full attempt 24.3, 27.6, 30.7, 34.2, 34.0, 34.3, 38.6. Execution qualification carries most of the gradual rise (+12 s over 140 updates). Its cause is not found; the packet-id hashing is at most a third of it.
  - A second, sharper effect starts near update 136. `construct_refuge_plan` runs about 0.8 times per update (30 windows, about 3 s each) until update 135, then 6 times per update in updates 136 to 139, and the full attempt jumps from about 35 s to 48 to 54 s. Both runs first used fallback holds at update 113, then at 114, 116, 118, 120, 121 and 123, so this is deterministic. The logging did not distort the times (38.6 s in updates 120 to 139 against 38.4 s unprobed).
  - Cause of the update 113 fallbacks, found on 2026-12-22 (this replaces an earlier reading that the reserve was tightening, which was wrong: about 9.3 kg of fuel per chaser remained). All 12 failed native solves in the 140-update run ended with IPOPT's local-infeasibility exit on the chaser 5 to chaser 6 spacing row. The seed was nearly feasible, but IPOPT's adaptive barrier parameter rose to about 1e12 in the first iterations and threw the iterate past chaser 6. Replaying the saved problems with `mu_max 1e3` solved all 12 in 39 iterations or fewer, against 304 to 764 before, and gave the same objective within 3e-9 relative on 22 problems that already solved. With the cap in `solvers/gekko/tube.py`, a full central run reached update 306 (295 s of flight, 113.5 m from the goal, still in the carrier transfer) with no failed solve and no fallback after the sensor-priming update 0. It ended when its machine restarted, not on a refusal. Update times rose for short stretches near updates 140, 180, 222 and 300 and then fell back, so the rise after update 136 is not permanent. The gradual growth remained in that run: the mean per 20 updates went from 27 s at the start to 55 to 67 s in updates 180 to 299.
  - Costs found and removed on 2026-12-23. Some records carried the whole history and so grew with the mission: every navigation identity and proof witness held the id of each packet accepted since launch, and the moment ledger read every retained hold again. They now carry a chained digest and the newest 32 ids. The tests above put the id list at a tenth to a third of the growth, so other causes may remain. The base cost came from three habits. Unchangeable certificates and plans were hashed again at every check. The target's own motion and the hold's matrix exponentials were computed once per chaser instead of once per hold. OpenBLAS started four threads for matrices of a few rows, which made one 12 by 12 exponential take about 36 ms instead of 0.05 ms on a busy machine.
  - Effect on the first three central updates, two alternating rounds on one loaded four-core machine: 57.4 and 54.8 s of processor time before, 28.7 and 25.3 s after. The proof archives are identical apart from rounding in the last bit of one reference calculation; with the earlier memory layout of that calculation the archive payloads are bit-identical. The time per update late in a mission is not measured yet; the next full central run records it.
  - Near the target, measured on 2026-12-23 with a development run of the full fleet from a 45 m release (central, adaptive and dynamic, one machine that also ran other jobs). Fallback plans that follow the planned path and one proved attitude error angle replace the earlier search and quaternion boxes. Updates 1 to 222 took 12 to 16 s in blocks of 20. The earlier code needed 90 to 109 s for an update near the target. The fleet finished the carrier transfer, chaser 1 reached its staging point and fallback holds were flown only in update 0.
  - The same run then slowed down. Updates 223 to 225 took 98 to 260 s and update 225 flew 20 fallback holds; updates 249 to 252 took 96 to 135 s. Performance control returned after the first interruption. From update 252 to 258, where the run was stopped by hand, most holds were fallback holds (44 to 120 per update), so the approach stalled before the other chasers were staged. In the slow updates the search tries 80 to 140 routes. Most are refused because the Ka-band reflector of the turning target sweeps past a holding point that is fixed in space, or because two chasers come too close. Fallback routes that turn with the target (issue 43) are the direct remedy.
  - Near retreats now turn with the target, and a narrow tracking law with more braking authority replaces the five earlier narrow ones. Neighboring stations are 1.5 m apart and need 1.3 m between tubes, so the wide law can never separate two chasers there, and the earlier narrow laws could not follow the braking of the planned path. The saved state of update 250 was continued with the old and with the new planner on 2026-12-23. The old one stalled at update 252 again, with searches of 42 to 117 s. The new one flew updates 250 to 307 without a fallback hold at about 11 s each. It needed 7 searches of 6 to 12 s.
  - A complete 45 m run of that version flew updates 1 to 336 without a fallback hold and then fell back at updates 337 and 338, where it was stopped. The last chaser was coming in fast beside staged neighbors. The 0.06 m tubes of two stations overlap the required 1.3 m when the turning target brings their direction close to a diagonal of the reference axes, and one law for the whole fleet cannot both separate them and stop the moving chaser. Every chaser now has the narrowest law that can track its own route, down to a tube of 0.05 m, and a moving chaser gets the way that it needs to stop. Continued from update 320 on 2026-12-23, the fleet reached all eight stations and entered docking at update 361 without a fallback hold. Searches took 6 to 15 s, and one plan served up to 10 updates.
  - Docking, measured on 2026-12-23 and 24 in continuations of the same 45 m development run. With the old docking weight the fleet would have needed about 960 updates from its stations to the 0.25 m where the deadline started, and the deadline then forced a sprint that the optimizer could not hold. Three settings changed: a docking position weight of 2400, a deadline that starts at 0.02 m, and a bound of 0.0005 rad/s² on the target's angular acceleration instead of 0.005. The proved value was about 0.0001 near docking and at most 0.00047 at launch in all three cases, so the old bound only widened the predicted docking goal, by up to 18 mm of the 40 mm tolerance. With these and a solver tolerance fix, the fleet went from update 500 to a completed arrival at update 528 without a failed solve or a fallback hold, inside 33 mm of the 40 mm limit. The run up to update 480 used an earlier weight, so a complete run with one configuration is still open.
  - Complete 45 m approach, recorded on 2026-12-24 (one central adaptive/dynamic run with one configuration, resumed once from its own saved state at update 465 after the process was stopped). All eight chasers reached a proved arrival after 470 updates, about 453 s of flight. All 3,752 native solves were accepted and fallback holds were flown only in update 0. An update took 13 to 18 s on average in blocks of 60, 34 s at most, on a machine that also ran other jobs. The proved upper bound on the translation fuel is 0.21 to 0.27 kg per chaser. Its shorter release does not close the L1 gate, which needs the 300 m case.
- [x] Optional real-time proposal comparator (CasADi/RTI): decided against on 2026-12-24. The execution part of each update alone takes longer than the time that it covers, so no optimizer can close the gap ([timing](../../mission-readiness.md#identification-and-timing-remain-measurable-obligations), issue 55).
- [x] Report the miss rate, the computer and the fallback coverage of every update (`orbexa-results show`). In the closed central run 870 of 870 updates were late, and the stored plan covered the wall time of each update after the first ([timing](../../mission-readiness.md#identification-and-timing-remain-measurable-obligations), issue 54).
- [x] Gate, closed as Bounded on 2026-12-25: report the deadline miss rate on the declared hardware, with fallback safety held on every missed hold. A full meet closes L7 as Demonstrated. Otherwise L7 closes as Bounded: measured latency plus proved fallback continuity.
  - With plans ahead of the motion, the small satellite and the upper stage completed missions on 2026-12-26 with every command of the approach and every flown plan in time ([records](../../claims.md#the-same-stage-with-every-plan-and-command-in-time)). The first two Envisat missions in this mode kept every command in time with a computer on each spacecraft but [did not arrive](../../claims.md#two-earlier-missions-that-did-not-arrive).
  - Closed as Demonstrated on 2026-12-26: the third Envisat mission completed with every command and every flown plan of the approach in time, if each spacecraft has a computer like the declared one ([record](../../claims.md#envisat-with-a-computer-on-each-spacecraft)).

## W6 Sensor visibility (L8). Budget: 2 iterations

Files: `estimation/navigation/{sensors,records,filter}.py`, `models/geometry/composite.py`.

- [x] Add FOV cones and component occlusion against the expanded target solids (`estimation/navigation/visibility.py`, declared by `sensor_visibility`). Hidden samples emit no range/bearing packet and outage intervals are recorded in the run metadata.
  - Prefix result, 2026-11-29: a capped 80-update central run (76.9 s, carrier transfer near 300 m) with occlusion gating recorded no outage and stayed safe.
  - The shared target pose now stops while no chaser sees the target (issue 58).
  - Blackouts of 1, 2 and 4 s near 300 m: the position half-width grew from 5.2 to 8.4 mm in the longest one and was back at the level of the run without blackouts about 4 s later (issue 59).
- [x] Gate: the central case runs end to end with visibility on. Record the outage durations.
  - Approach, 2026-12-25: complete after 870 updates with occlusion by the target's components checked and no limit on the field of view. No sample was hidden, so the proof archive is identical, byte for byte, to that of the central run without the check.
  - Closed on 2026-12-25 by a complete mission with a 30 deg camera fixed to each bus ([record](../../claims.md#the-same-mission-with-a-declared-camera)). No chaser lost the target, so there is no outage to report.

## W7 Identification (L9). Budget: 3 iterations

Files: `estimation/membership/nonlinear.py`, `estimation/adaptation/{smid,nonlinear,belief}.py`. The integral membership estimator was removed: no mission option selected it, and `estimation/membership/coast.py` does the long-arc identification.

- [x] Certified worst-case indistinguishability of the drag prior for the declared sensors (`estimation/membership/distinguishability.py`, `orbexa-identifiability`, [guide](../../drag-identifiability.md)): the approach is Bounded.
  - With equal applied inputs the horizon is 111.8 s at 30 m or more.
  - With a thruster bias that may drift every 0.24 s it is 977.9 s at 2.1 m, longer than the recorded 836.6 s approach (issue 62). A bias that never changes is checked numerically, not proved.
  - For a coast of the captured assembly on satellite navigation it is 3372 s (issue 60). Still open: burns.
- [x] Compute certified distinguishability for the declared sensors and mission duration: the approach and the coasts are covered by the two certificates above and below. Attached flight under thrust is not covered.
- [x] Multi-epoch evidence where drag is separable: `CoastDragIdentification` gives the drag range from a measured coast. The mission does not use it while flying.
- [x] Certified sufficient condition on coasts, with an unknown start and an unmodelled acceleration (`proofs/coast.py`, `estimation/membership/coast.py`). It guarantees a contraction on the two low coasts of the recorded disposal.
- [x] Decide when to test drag. In the recorded central approach the 43 tests of the 0.24 s window excluded nothing, as the horizon predicts, and an update with a test took about 0.8 s longer in the median. The tests stay because they can also refute the declared model. Multi-epoch evidence belongs on the coasts.
- [x] Gate, closed as Bounded: either a certified support contraction on the mission record (Demonstrated), or the certified non-identifiability bound (Bounded). Do not narrow the declared noise or density.

## WR Restructure (spec: `docs/superpowers/specs/2026-11-24-restructure-design.md`)

Runs before W2–W8 so that new work lands in the final layout.

- [x] Replace the lazy package export maps with plain package docstrings.
- [x] Retire the analytical entry points, the historical Studio resume route, analytical-only configs, `paper/` and every module outside the computed closure.
- [x] Cut the remaining analytical entanglement. This removed `MPCController.run_mission` and the SMID batch stack, the unused default point estimator, and dead classes and methods, until vulture and the import closure were both clean.
- [x] Move modules into the layers `common` → `models` → `proofs` → `control` → `estimation` → `solvers` → `evidence` → `mission` → `studies` → `figures` → `service` → `cli`. This was one mechanical PR: a single import rewrite per file costs less than eleven.
- [x] Remove the upward imports. `MPCController` moves to `solvers`, the interval kernel to `common.intervals`, constraints and target snapshots to `models`, rotation bounds to `proofs`, and the run recorders to `mission.records`. `control` now sits below `estimation`, and `evidence` below `mission`.
- [x] Generate figures into `results/<topic>/` from recorded data with `orbexa-figures`: `mission` writes run plots and lifecycle replay, and `comparison` writes matched-arm comparisons.
- [x] Root cleanup and ROS 2 files: `package.xml`, `resource/orbexa`, `setup.cfg`, and `setup.py` installing the ament marker. `requirements.txt` and `install_dependencies.sh` are folded into `pyproject.toml` extras, and the unused `mayavi` and `torch` extras are dropped.
- [x] Folder READMEs with File Structure tables, generated from file headers and the import graph. Docs that described retired code (`swarm-consolidation.md`, `dynamics-fidelity.md`, the analytical cylinder deployment, the rotation-rate evidence path and the CLF/CBF/GP/consensus/PPO sections of `control-foundations.md`) are removed or cut.
- [x] A guide for each layer (listed in `docs/architecture.md`), and `docs/history.md` for the narration worth keeping.

## WS Repository standards (owner rules in `AGENTS.md`)

Runs alongside W2–W8 and must be finished before W10. Each step is its own pull request and must not change behavior.

Baseline at `0fd25e6`: 278 of 340 Python files need `ruff format`. `ruff check` reports 2,263 findings, 1,250 of them auto-fixable. There are 533 module-level `def`s, some of them math helpers that may stay. One of 73 source folders has a README.

- [x] Formatting-only pull request: `ruff format` across the tree. Confirm the AST is unchanged for every file.
- [x] Safe `ruff check --fix` across the tree. The hash-masked proof journal and run records of a capped run are unchanged.
- [x] Rewrite the 695 C408 `dict()`/`list()`/`tuple()` calls as literals. Each file's AST must equal the old AST with only those calls replaced.
- [x] Behavior-neutral manual fixes: a duplicate method, dead locals, `in dict.keys()`, tuple `startswith`, implicit concatenation, shebangs. 199 findings remain.
- [x] Fix the remaining behavior-neutral findings: the 25 `B023` closures now bind their loop values as defaults, plus `UP031`, `RUF007`, `RUF013`, `RUF059`, `RUF009`, `SIM102` and the two unused locals. `orbital_elements` in the deorbit step and the status lookup in the comparison plot are kept because they raise on bad input.
- [x] Decide the findings that change behavior. A refused input stays a `ValueError`, because callers refuse on that type and its docstrings promise it. A broad `except` stays only where a failure becomes a recorded result. Each of the 57 lines carries its rule code and reason, so `ruff check` passes and reports every new finding.
- [x] Classes and callables: convert module-level behavior to classes or callable objects package by package. Module-level functions fell from 533 to 295. Those that stay are stateless math, geometry, check and record helpers, and the entry point of the live worker process.
- [x] File headers: every source file, including `run.py` and `serve.py`, starts with `<file>: <responsibility>` and ends with `Copyright: Aaron John Sabu`. The VECTR Lab comment blocks that the initializer rewrite had dropped are restored.
- [x] Factual class, function and method docstrings, with `Inputs:` and `Outputs:` where the signature does not say enough, one layer per pull request.
- [x] Folder READMEs with File Structure tables. Root README restructured into the standard sections.

## W8 Release-candidate studies (L10–L12)

- [ ] Freeze the release-candidate source and tag `v3.0.0-rc1`.
- [x] Choose a tuned fixed bandwidth on development cases only. Declare the held-out cases before running them. The fixed arms hold 1000/rad, selected by the development bound screen in `docs/nonlinear-mission.md`. `config/heldout-study.json` declares three held-out cases and `config/robustness-study.json` the robustness cases. `orbexa-run-batch` runs either study across restarts.
- [ ] Run the full matched factorial: adaptive/frozen × dynamic/tuned-fixed, for the central case and each held-out case. Include every failure.
  - All twelve arms of the three held-out cases completed on 2026-12-25 and 2026-12-26. The arms of the central case are left.
  - Neither adaptation to drag nor a dynamic bandwidth changed anything in these arms. A fourth case was declared for adaptive arms that also learn the navigation error. Its arms were never run: trials and three development missions showed that learning this error does not change the arrival and can end a mission. The option and the case were removed on 2026-12-27 ([why](../../control-foundations.md#what-adaptation-can-improve)).
- [x] Run complete missions for both synthetic spacecraft.
  - First attempts, 2026-12-25. The two-chaser satellite arrived after 684 updates. Contact was then refused because the contact point differed from the declared point by one rounding step; this is fixed. With the fix, detumbling reached a proved spin bound of 1.03e-5 rad/s at best, above the limit of 1e-5: the bound of each gyro is 1e-5, and two gyros do not narrow it enough. The next runs declare 2e-5.
  - The upper stage with three patches 1.8 m apart stalled 2 to 3 m from its patches. In updates 564 to 571, 710 to 734 and 890 to 894 most renewals found no route that keeps the chasers apart, and after each stored plan the fleet closed only about 2 mm per update. The next run places the patches 2.4 m apart.
  - The stall had two causes. The route of one chaser passed a standing one at 1.43 m, but two narrow fallback tubes need 1.51 m. And the reference was a fixed schedule, to which the performance controller returns with a time constant of about 1 rad. Both are changed ([guide](../../deployment.md#return-after-a-fallback)).
  - The satellite was also tried with input limits of 64,000 m/rad² instead of 100,000. The run failed at update 261. Its fallback laws could follow 28,400 to 30,800 m/rad², but the far routes braked at 50,000 to 60,000. Renewals were refused from update 124 on, the fleet fell 69 m behind its schedule and the last plan ran out. The far braking now follows the limit of its law.
  - The two-chaser satellite completed its mission on 2026-12-25, in one run of 684 updates and 17,652 s of flight. `docs/claims.md` gives the record.
  - With patches 2.4 m apart, the upper stage arrived after 708 updates. In a copy of the run, a lock of 0.5 s and detumbling passed. Its first turn toward the burn direction then overloaded the pads, because the declared pointing gains were too high. The next run declares lower gains and a burn limit of 24 h.
  - The upper stage completed its mission on 2026-12-25, in one run of 708 updates and 40,820 s of flight. `docs/claims.md` gives the record.
  - With patches 1.8 m apart, the upper stage arrived after 728 updates and detumbled. Its last burn arc then ended at a perigee of 88 km, above the aim, and the assembly entered under attitude control, which cannot prove the crossing. The last arc now lasts until the burn is complete, and the final coast starts above the interface ([guide](../../mission-lifecycle.md)).
- [ ] Run the robustness sweep: spin, drag truth, noise, dropout, visibility and actuator error.
  - Three of nine cases completed on 2026-12-26 with commit `0ef8689`. The sweep began again with commit `910df1e`, which restarts each tube after an update. The cases `reference`, `sensor-noise`, `dropout`, `actuator-error`, `low-drag`, `high-drag` and `slow-spin` have completed, and the case `visibility` failed: four chasers lost sight of the target near their patches. `docs/claims.md` gives the record.
  - The case `fast-spin` failed at the lock: the proved moment of one pad exceeded its capacity. A refused lock is now tried with twice the duration, up to `max_lock_duration_s`, and the study metrics report the load.
  - With `peer_links`, a chaser that loses the target now measures the peers that still see it. In trials from the saved state of the failed case the fleet then arrived. `config/visibility-study.json` declares the complete mission, which completed on 2026-12-27.
  - The same measurements replace a good distance sensor. A development mission with 100 times the range errors (`config/range-study.json`) completed on 2026-12-27.
  - A mission without any sensor from 5 to 55 s after the release (`config/outage-study.json`) completed on 2026-12-27. The two missions with such an outage near the arrival are still flying. The two-chaser satellite completed a mission without any sensor from 674 to 760 s (`config/observer-outage-study.json`) on the same day.
- [ ] Audit: matching source and input hashes, the complete grid, and the archived journals.
  - Done on 2026-12-27 for every mission recorded so far ([result](../../claims.md#audit-of-the-records)). The central arms are left.

## W9 Paper results package

- [x] Map each result to its ledger evidence (claim → record hash → figure): `docs/claims.md`. Extend it when the held-out records close.
- [ ] Generate every figure and table from saved evidence through `MissionPlots`, `NonlinearMissionPlots` and `LifecycleRenderer`. Keep the scripts in the package. Keep the outputs out of the commit.
- [ ] Place the assets in `paper/IEEE Aerospace Conference 2025/assets/` per the user's layout, or a new venue folder.
- [x] Write the Bounded result (L9) as stated findings with its bounds: `docs/claims.md`. L7 was still open then.

## W10 Release

- [x] Cut the docs: historical narration is in `docs/history.md`, and a full link check passes.
- [x] Remove dead routes and prototypes no longer reached by the maintained mission. The analytical reproduction APIs are retired with them: 268 modules are reachable and no definition is unreferenced.
- [x] Build the wheel, install it in a new environment and import every module from outside the checkout. `CITATION.cff` exists.
- [ ] Bump the version to `3.0.0` together with the tag.
- [ ] Publish the final Studio recording of the closed mission and export the selected evidence from `./results/` as a release bundle (optionally deposit it on Zenodo).
- [ ] Tag `v3.0.0`. After that, the repository accepts maintenance fixes only.

## Risks

- **L7 may be physically out of reach** for eight-agent interval proofs within 30 ms on commodity hardware. The Bounded exit stops this from blocking the release.
- **L9 is non-identifiable** at approach scale if the thruster bias may drift. The low coasts after capture do give a certified contraction (`estimation/membership/coast.py`).
- **Compute.** Full factorial and robustness runs need hours per arm. They need a dedicated machine, not an ephemeral cloud session. Confirmed on 2026-11-29 and again on 2026-12-09: the cloud container is reclaimed once the session goes idle, which stopped full central runs at update 53 and at update 25 of 1200. A cloud run is not safe even while the session stays active: on 2026-12-23 the machine restarted under an actively watched run at update 306, after 3.9 hours. Since 2026-12-23 a stopped run can be continued with `python run.py --resume <run directory>`. A 12-update central run was killed at update 7 and resumed from its update 5 snapshot. Its proof archive is byte-identical to an uninterrupted run of the same case, and the saved approach differs only in wall times, solver-log hashes, the run path and the resumption record. A copy of the uninterrupted run without its final result was resumed from its last snapshot and completed to the same archive. A 7-update run with one planning worker, killed after its first snapshot and resumed, also matches its uninterrupted twin byte for byte. A snapshot took 1.5 to 3.7 s and 9 to 17 MB in these runs. The saved state in later mission phases is not yet exercised. On 2026-12-09 one survived 153 updates over about 84 minutes before it was stopped for the growth in update time described under W5.
- **W2 failure cascades** to W3 and W4. If W2 exhausts its budget, the closed mission becomes Bounded. W3 and W4 still close their components from the furthest certified prefix.
