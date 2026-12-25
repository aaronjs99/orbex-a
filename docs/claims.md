# Claims and records

The results that the paper may state, each with the record that shows it. A record is
identified by its SHA-256, so a reader can check that a file is the one meant here. The
records are generated data and are not tracked; [mission readiness](mission-readiness.md)
says what each result does not show.

## Record of the central mission

Study `nonlinear-envisat-2026-12-24-v14`, case `central`, adaptive estimate, dynamic tube,
closed on 2026-12-24. The paths are relative to the run folder.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `4042e935c4beede52846c075d1506e745786f1b87e8b057b4415cf40ad5ae521` |
| `source-manifest.json` | `ca4debf261f1ce71f0854fd4af89cfd266953d5277238f195d86b6992c26e732` |
| `study-metrics.json` | `cdd4ffe1556c49802bd573999f548f9d0b673c80a3cd662847ae4d4225f3a19b` |
| `run-result.json` | `476336f6b67e016b681f3cadfff4cf10e4719ecf544abcd0c4be17006d4d77ea` |
| `nonlinear-certificates.jsonl.zst` | `d6b72683099c08cef3055f8d4606355919dfdef2abca102d6d649a2f6183393d` |
| `approach/mission_data.json` | `e63300993fd00179c641ebb0df8fd7d7fd248fa17279846afce4f4c449a20e82` |
| `completion/chaser_attitude.json` | `178f0bb2dacdb372688ed29d2ffee059270dea74157fac66ef8156bd24213dc5` |
| `completion/lifecycle_data.json` | `46b3449abe74189c6f06ed13c670fd59abcccb5531ec053873e84e073e3e0d5f` |
| `completion/complete_mission.json` | `aa4185b142ba606e0da192242a6bcd04a1a51e78ee52dc22efd24ed9fc0de715` |

## Approaches of the other cases

The approaches of the lower and the upper case of the same study arrived on 2026-12-25.
Their later stages are not recorded here. Both are development cases of the study, not
held-out cases. Both runs were resumed from their own saved states.

| Case | File | SHA-256 |
|---|---|---|
| Lower | `study-manifest.json` | `9749aed130ceec7f5602c5adefe0f6eb7589bfefef2a649407a0ea7b1e762174` |
| Lower | `nonlinear-certificates.jsonl.zst` | `7ac56c3b34d6ed83c62c1a92e6cf2f1b47dc5efc40b244513d9dd7c73a73f385` |
| Lower | `approach/mission_data.json` | `e742937110cf81f4e519e68f90b571af6e135f77f94b3d32176f18dd4e91c84a` |
| Upper | `study-manifest.json` | `99ce504409912af84ed96055b5f1cb5e52689c97daa1764e70d0dc686aada48e` |
| Upper | `nonlinear-certificates.jsonl.zst` | `fd2ff94f208fe53b8156cd5a8c0b8fc31887700b2cb166535a70c0b2724d3a92` |
| Upper | `approach/mission_data.json` | `4d6e934ebbd537e2dc3356b021c703b23117d1816d68d8c26badc9b3084ba36d` |

| Quantity | Central | Lower | Upper |
|---|---|---|---|
| Updates until arrival | 870 | 870 | 869 |
| Flight time | 836.6 s | 836.6 s | 835.6 s |
| Updates that flew the stored plan | 1 (the first) | 1 (the first) | 1 (the first) |
| Shortest remaining plan | 26 s | 26 s | 26 s |
| Smallest fallback fuel left of 10 kg | 4.48 kg | 4.50 kg | 4.45 kg |
| Smallest sampled clearance to the target | 0.193 m | 0.195 m | 0.201 m |
| Smallest sampled spacing | 1.484 m | 1.487 m | 1.480 m |

## Results of simulated flight

`orbexa-figures mission RUN` writes the figures into `plots/` and `lifecycle/`.
The figures in `plots/` were rendered from this record. The lifecycle figure was not: the
record needs 6.4 GB of memory to read, and that computer ran out of memory.

| ID | Result | File and field | Figure |
|---|---|---|---|
| L1 | All eight chasers arrive after 870 updates and 836.6 s; no stored plan expires. | `study-metrics.json`: `updates`, `approach_physical_elapsed_s` | `nonlinear_execution_timeline.png` |
| L1 | All 27,840 fleet holds of the approach are proved before they are flown. | `study-metrics.json`: `continuous_execution` | `nonlinear_execution_timeline.png` |
| L1 | The smallest clearance to the target is 0.193 m and the smallest spacing is 1.484 m, sampled along the motion. | `study-metrics.json`: `safety` | none |
| L2, L3 | Contact starts from the proved end of the approach. All eight attachments and one finite lock are admitted. | `lifecycle_data.json`: `attachment` | `nonlinear_finite_contact.png` |
| L4 | Detumbling and disposal use the sensors of the chasers. | `lifecycle_data.json`: `detumbling`, `deorbit` | `lifecycle/` |
| L6 | One record covers 17,856 s from the release to the whole-set crossing of 120 km. | `complete_mission.json`: `result` | `lifecycle/` |
| L7 | Every update is late: 11.5 s in the median for about 0.96 s of flight. From the second update on, the stored plan covers more time than the update takes. | `orbexa-results show RUN` | `nonlinear_execution_timeline.png` |

## Mission of another spacecraft

A synthetic 1,340 kg satellite with two chasers completed its mission on 2026-12-25, in
one run without a resumption. It is a development case. The source is commit `c5a8970`.
Its inputs are `config/observer.yaml`, `config/spacecraft/observer.json` and
`config/observer-study.json` as commit `f3628a9` added them.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `dd21275d5ceed15d1b18b2f6cac33a24f9bbce1a3cb45a2db1a9d72de90cedaf` |
| `source-manifest.json` | `71c59102e1a6ed2124919448aa612501ed8aeed54b3855d4cab72c50a82eaa99` |
| `nonlinear-certificates.jsonl.zst` | `4f0ee0405eed0da8ee31df82bbbc18e5a799e0cee8d16f18764d448911f5d02d` |
| `approach/mission_data.json` | `311576866be75f855847ae87909e31421adbd64778bfb6e826d779e75ff9ac15` |
| `completion/lifecycle_data.json` | `4811757e94fcc9f9338883efef9cf4cc614a6294ada5cb11573a2317236d80bb` |
| `completion/complete_mission.json` | `c2fd18673cf14a7e87003fe174bf4abab016448183e46ba7e9b5ef8923639fb7` |

| Quantity | Value |
|---|---|
| Updates until arrival | 684 |
| Flight time of the approach | 657.7 s |
| Updates that flew the stored plan | 1 (the first) |
| Smallest sampled clearance to the target | 0.296 m |
| Smallest sampled spacing | 1.525 m |
| Detumbling, from 0.042 rad/s to a proved dwell below 2e-5 rad/s | 559 s |
| Burn | 87.8 N requested, 3,932 s, 207 m/s |
| Fuel used in disposal | 114.1 kg of 199.4 kg |
| Largest pad load | 0.74 of the declared capacity |
| Flight time from release to the end | 17,652 s |

The descending crossing of 120 km is proved for the whole state set. The burn ended at a
perigee altitude of 80 km, and the perigee at the end of the record is 83.8 km, so the run
reports the perigee target as not achieved. Every update was late, as in the central case.

### The same satellite with thrust that turns with the buses

In the mission above, the simulated thrust had the commanded direction exactly. Study
`nonlinear-observer-2026-12-25-v2` declares `thrust_pointing`: each bus turns while it
flies, the simulated thrust turns with it, and the actuator bound charges the direction
error ([method](nonlinear-navigation.md#thrust-direction-of-a-turning-bus)). This mission
completed on 2026-12-25 from commit `8fe850b`, after two resumptions from its own saved
states. The three files in `config/` are now its exact inputs.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `676632adaf66fa5fe0e9a1ea5f64153d9da3cf09254c9e9277b04567b7fee181` |
| `source-manifest.json` | `59caa6b0d11558889ef5149ad4a599ba2f0515f705c344f6308364f11399ec93` |
| `study-metrics.json` | `db9c16829560de430ee6d43cbcd61423cc2b309e465d4caf47d2c65dfdffb1ba` |
| `nonlinear-certificates.jsonl.zst` | `d448faf80cd9484cbe7e09be541fac304bb2a50029334cfe41c70cebe1ceca1b` |
| `approach/mission_data.json` | `a5e7f6b030e476eac35e34c257247a9de0b4820fdfd30b30f717a1bf7000e00f` |
| `completion/chaser_attitude.json` | `98241cf9446682c57a134ae47278cc454e086d7874220fe20d083d193bbfc761` |
| `completion/lifecycle_data.json` | `3b8e950f2b9dec31f8d5d92fa6a965205ddcf87299929fec1dcd8595ec122c8b` |
| `completion/complete_mission.json` | `f12081043becfb61ff3e17baac7e773ad1b2e092505d31e074c858b9345533d4` |

| Quantity | Value |
|---|---|
| Updates until arrival | 684 |
| Updates that flew the stored plan | 1 (the first) |
| Smallest sampled clearance to the target | 0.296 m |
| Smallest sampled spacing | 1.525 m |
| Largest bus rate, with a declared limit of 0.05 rad/s | 0.042 rad/s |
| Largest bus angular acceleration, with a declared limit of 0.05 rad/s² | 0.022 rad/s² |
| Burn | 75.8 N requested, 4,274 s, 210 m/s |
| Fuel used in disposal | 111.1 kg of 199.4 kg |
| Largest pad load | 0.49 of the declared capacity |
| Flight time from release to the end | 17,627 s |

The descending crossing of 120 km is proved for the whole state set. The burn ended at a
perigee altitude of 80 km, and the perigee at the end of the record is 73.7 km. Both
missions ended their burn on the osculating perigee, which changes along the orbit. The
current version ends the burn on the perigee predicted at entry.

## Bounded results

These are limits, and the paper should state them as findings.

- **L9, drag on the approach.** No estimator can guarantee a smaller drag range on the recorded
  approach if the thruster bias may drift every 0.24 s. One admissible record fits the whole
  drag prior for 977.9 s at 2.1 m or more, and the approach lasts 836.6 s and stays beyond
  2.19 m. `orbexa-identifiability` computes this from the declared inputs; no flight record
  is needed. `nonlinear_physical_set_widths.png` shows that the drag ranges of the mission did not
  shrink.
- **L9, drag after capture.** On the last two disposal coasts, every admissible satellite
  navigation record is proved to leave at most 43% and 31% of the drag prior.
  `orbexa-identifiability --mission-record completion/lifecycle_data.json` computes this from the
  central mission ([method](drag-identifiability.md#certificate-that-drag-is-identified-on-a-coast)).

- **L7, online deadline.** The deadline is missed in every update. If a new plan comes only
  every 12.5 s, about the time of one update, the stored plan keeps every hold safe, but
  near the target the fleet moves away: from 8.8 m to 15.6 m in 60 updates. This is measured
  in two trials of one mission, not a proved limit, and it assumes that a plan takes no time
  ([timing](mission-readiness.md#identification-and-timing-remain-measurable-obligations)).
  Record: `rare-command-experiment-2026-12-24.json`, SHA-256
  `490e65b5c96ac589d19e449f0c8ee48af24d86227b69e5724a29e24d6afcad0e`.

## Results without a record hash

The development comparison v6 and the results in the [history](history.md) are not supported by
a record that this page can name. The paper should not use them as evidence for the current
mission. The benefit of adaptation (L10) and robustness (L12) have no record yet. For other
spacecraft (L11), only the two-chaser satellite above has one, in two missions.
