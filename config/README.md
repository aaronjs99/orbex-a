# Scenario inputs

The current sensed nonlinear mission uses three explicit inputs:

- `envisat.yaml`: orbital constants, MPC cost/constraints, IPOPT settings and execution grid. `solver.backend` is `casadi`, which solves the same program faster than `gekko` ([comparison](../docs/nonlinear-solver.md#backends)); a file without this option uses `gekko`.
- `spacecraft/envisat.json`: eleven occupied components, eight attachment patches, target mass and inertia.
- `nonlinear-study.json`: the study options and the independently selected truth and noise cases. The command line selects one case and one arm: adaptive or frozen belief, and dynamic or fixed bandwidth.

`NonlinearStudyOptions.controller_config` writes the study's controller settings
over the base YAML: tube gains and bandwidth, docking tolerances, horizon steps and
terminal activation distance. An option that the study file omits uses its default in
`NonlinearStudyOptions`, not the YAML value. The spacecraft file replaces
`target.docking_standoff` and `target.inertia`. Sensing and parameter priors come from
the study options, not from the YAML. A run copies its three input files to `inputs/`
and saves the resolved study options in `study-manifest.json` before motion.

`observer.yaml`, `observer-study.json` and `spacecraft/observer.json` declare the same
mission for another target: a synthetic 1,340 kg satellite and two chasers. The study file
is the one of its
[mission with thrust that turns with the buses](../docs/claims.md#the-same-satellite-with-thrust-that-turns-with-the-buses).
The copy of the YAML file that this mission saved also holds settings that had no effect and
that the loader now refuses. The study differs from the Envisat study only in its identity
and in the spin limit after capture.
`stage.yaml`, `stage-study.json` and `spacecraft/stage.json` do the same for a synthetic
2,810 kg upper stage and three chasers. Its study also declares a longer lock and a
longer time limit for the burns.

The profile uses one payload cluster 300 m from the target, 1.8 m spacing and a
fixed reference clock. Its bandwidth of 1000/rad is the initial value of the
dynamic arms and the constant value of the fixed arms. The terminal COM position
bound is 40 mm; the separate physical relative-speed gate is 10 mm/s. A mechanism
with 100 mm reach closes the remaining contact gap.

The Studio service reads `envisat.yaml` and the spacecraft file, but not
`nonlinear-study.json`. A live run uses the defaults of `NonlinearStudyOptions`
in `mission/profile.py`, the three values from the page and one truth case. The truth case is
fixed except for the true spin rate, which is one of these values. A live run always
has eight chasers. Its settings therefore differ from the study file; for example,
`lambda_per_rad` is 300/rad in a live run and 150/rad in the study file.

In a study, the initial target spin prior is nonzero and independent of the selected
truth. In a live run, the center of the prior and the true spin are the same value from
the page. Physical sigma bounds, processed sensor errors/latency/dropout, actuator
gain/tilt/bias and every case's noise seed are declarations. They are not measured
Envisat telemetry or hardware accuracy. See
[the nonlinear contract](../docs/nonlinear-mission.md).

Each chaser is 130 kg wet (30 kg dry, 100 kg fuel), with a 0.55 m body radius,
0.85 m COM standoff, 0.8 m tip offset, 100 N translation authority and 300 s
specific impulse. These are the defaults of `SpacecraftMissionDesign`, because
`envisat.json` declares no chaser hardware. The target mass is 7827.867 kg. Route
construction, finite-body separation, force/fuel, arm reach, contact load and
disposal gates may refuse a run. A resource cap is not completion.

`near_target_radius_m` optionally sets the distance from the target's COM below
which the planner uses its near-target proposals (30 m by default). The planner
raises it when necessary. It is never smaller than the sum of three lengths: the
distance of the farthest target vertex, the larger of the attachment COM standoff
and the chaser body radius plus clearance, and the half-diagonal of the largest
position box of a fallback plan (about 0.26 m). For the default Envisat that sum is
about 21.7 m, so the radius stays 30 m.

All members must be inside that radius for near tracking. One member inside
requests observed-pose geometry for the whole fleet. The radius only selects
proposals. Changing target geometry, mass, inertia or spin still requires every
original dynamics, sensing, force, fuel, contact and whole-set collision check.
It does not establish arrival for every target.

`heldout-study.json` and `robustness-study.json` use the options of the Envisat study.
The first declares three cases that no development run used, for the comparison of the
four arms. The second declares one reference case and eight cases that each change one
thing: spin, drag, sensor noise, lost measurements, the camera's view or thruster error.
Both files state how their cases were chosen. The [claims](../docs/claims.md) record the
three held-out cases and the missions of the second file.
`visibility-study.json` repeats the case of the robustness study in which chasers lost sight
of the target, now with
[measurements between the chasers](../docs/nonlinear-navigation.md#a-chaser-that-loses-the-target-is-located-by-its-peers).
That mission [completed](../docs/claims.md#the-camera-mission-with-measurements-between-the-chasers).
`range-study.json` repeats the reference case with such measurements and with 100 and 1000
times the range errors. The first of these missions
[completed](../docs/claims.md#a-mission-with-100-times-the-range-errors); the second has only
been flown in a trial of the last updates.
`outage-study.json` repeats the reference case with an outage of all sensors: for 50 s
[after the release](../docs/fleet-fallback.md#new-plans-during-an-outage), until the arrival,
and beyond the arrival with
[further arrival attempts](../docs/arrival-policy.md#further-attempts). Every 20 updates
these missions also
[rehearse a loss of all sensors](../docs/fleet-fallback.md#how-long-a-stored-plan-lasts-without-measurements).
`observer-outage-study.json` flies the small satellite through longer outages, of 150 s
after the release and of 86 s before the arrival, with
[plans computed ahead](../docs/fleet-fallback.md#plans-made-ahead-of-the-motion). In its third
case the sensors never return, and the fleet
[stops its engines](../docs/passive-safety.md#stopping-the-engines-in-time).
`observer-random-study.json` draws 22 missions of the small satellite in which the orbit, the
spin, the drag, the sensor errors, the lost measurements and the thruster errors all change
at once. Its description states the rule of the draws and what the number of missions can
show. It was declared before the first of these missions flew, and
[all 22 completed](../docs/claims.md#twenty-two-random-missions-of-the-same-satellite).
`ahead-study.json` flies the central case with
[plans computed ahead of the motion](../docs/fleet-fallback.md#planning-ahead-of-the-motion)
and a slower deployment. In its second case the sensors fail near the arrival and never return.
Three missions of it failed; in the fourth the fleet
[stopped its engines in time](../docs/claims.md#envisat-when-the-sensors-never-return).
`observer-ahead-study.json` and `stage-ahead-study.json` do the
same with the small satellite and the upper stage, which take less computing.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `envisat.yaml` | Orbital constants, MPC cost and constraints, IPOPT settings and the execution grid. | `models/configuration` loads it | `run.py`, `serve.py`, `orbexa-run-nonlinear`, `orbexa-serve-studio`, `orbexa-identifiability` |
| `observer.yaml` | The orbit and controller settings for a small synthetic satellite with two chasers. | `models/configuration` loads it | `run.py` with `--config` |
| `observer-study.json` | The study profile for that satellite. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `observer-ahead-study.json` | The central case of that satellite with plans that start 12 updates after their observations. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `observer-outage-study.json` | Three cases of that satellite with such plans and a loss of every sensor: for 150 s after the release, for 86 s before the arrival, and without an end. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `observer-random-study.json` | 22 random cases of that satellite with such plans, in which every property changes at once. | `studies/request.py` validates it for a run | `orbexa-run-batch` or `run.py` with `--study` |
| `stage.yaml` | The orbit and controller settings for a synthetic upper stage with three chasers. | `models/configuration` loads it | `run.py` with `--config` |
| `stage-ahead-study.json` | The central case of that upper stage with plans that start 12 updates after their observations. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `stage-study.json` | The study profile for that upper stage. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `heldout-study.json` | Three held-out cases for the comparison of the four arms. | `studies/request.py` validates it for a run | `orbexa-run-batch` or `run.py` with `--study` |
| `robustness-study.json` | One reference case and eight cases with one change each. | `studies/request.py` validates it for a run | `orbexa-run-batch` or `run.py` with `--study` |
| `visibility-study.json` | The camera case of the robustness study with measurements between the chasers. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `range-study.json` | Two development cases with 100 and 1000 times the range errors and measurements between the chasers. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `outage-study.json` | Three cases that lose every sensor, one after the release and two near the arrival. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `ahead-study.json` | The central case with plans that start 14 updates after their observations, and the same mission with sensors that fail 970 s after the release and never return. | `studies/request.py` validates it for a run | `run.py` with `--study` |
| `nonlinear-study.json` | The prospective study profile: explicit options and the independently selected truth and noise cases. | `studies/request.py` validates it for a run | `run.py`, `orbexa-run-nonlinear`, `orbexa-identifiability` |
| `spacecraft/` | The complete target geometry JSON files: components, attachment patches, mass and inertia. | `models/geometry` | `run.py`, `serve.py`, `mission/lifecycle/configuration` |

