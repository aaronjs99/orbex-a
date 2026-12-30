# Claims and records

The results that the paper may state, each with the record that shows it. A record is
identified by its SHA-256, so a reader can check that a file is the one meant here. The
records are generated data and are not tracked; [mission readiness](mission-readiness.md)
says what each result does not show.

The full files of all missions were deleted on 2026-12-30 to save space, after the
[audit](#audit-of-the-records). For most missions the small files, such as the study metrics,
the mission report and the manifests, are kept outside the repository. A hash of a deleted
file still names the file that gave a result, but nobody can check it any more. To repeat a
result, fly the mission again from the commit and the input files that its section names.

## Record of the central mission

Study `nonlinear-envisat-2026-12-25-v17`, case `central`, adaptive estimate, dynamic tube,
completed on 2026-12-25 from commit `4598a03`, in one run without a resumption. The paths
are relative to the run folder. Its inputs are `config/envisat.yaml`,
`config/spacecraft/envisat.json` and `config/nonlinear-study.json`. The simulated thrust
[turned with the simulated buses](nonlinear-navigation.md#thrust-direction-of-a-turning-bus),
the bound on the direction error was charged in every hold, and CasADi solved the planning
problem.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `2c1f10350f79d95039c8478b44ebfa9b466e0e66e15dde48f7494a4ccd0dea3b` |
| `source-manifest.json` | `974cd36795d4b58f544e0c33d505e3c05bb03614d122fabff6c61248fd6ff1e1` |
| `study-metrics.json` | `0a748e790d3278e2d999f122ac7b4a5ee6c055e49680217ace271dc9d1e005c7` |
| `run-result.json` | `8839e6917f8d9560e105ece5b92213a5376ef344a5e16b8108763a77154b9453` |
| `nonlinear-certificates.jsonl.zst` | `3b338f4a6db690d770de5213d5a10530e81f65adbd9e8516ea9586445e64cf21` |
| `approach/mission_data.json` | `0c78c30a4a41f5780a57fc5438d1182524b8efed46f0f14587ed0e9758b4d5d4` |
| `completion/chaser_attitude.json` | `57ae99829f4f15b086b4c28486ecb467af1ac13bf84bdb6ba8d9ebdf17144652` |
| `completion/lifecycle_data.json` | `331166f140ab1f5855b6347d40f121cccdcdb666fcc8f03a13e24b117daa45e0` |
| `completion/complete_mission.json` | `f097675de36cb63feeb7c6fb86819205d1d0734df9f9647f42a31a9af403e3cb` |

| Quantity | Study v17 | Study v14 |
|---|---|---|
| Updates until arrival | 869 | 870 |
| Flight time of the approach | 835.6 s | 836.6 s |
| Updates that flew the stored plan | 1 (the first) | 1 (the first) |
| Shortest remaining plan | 26 s | 26 s |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.48 kg |
| Smallest sampled clearance to the target | 0.197 m | 0.193 m |
| Smallest sampled spacing | 1.487 m | 1.484 m |
| Largest bus rate, with a declared limit of 0.05 rad/s | 0.042 rad/s | 0.042 rad/s |
| Largest bus angular acceleration, with a declared limit of 0.05 rad/s² | 0.022 rad/s² | 0.022 rad/s² |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.32 to 0.41 kg |
| Fuel used in disposal | 614.9 kg of 795.6 kg | 617 kg of 796 kg |
| Largest proved pad load in the lock, of its capacity | 0.94 | 0.93 |
| Largest pad load after the lock, of its capacity | 0.78 | 0.79 |
| Median time of an update | 8.3 s | 11.5 s |
| Flight time from release to the end | 17,864 s | 17,856 s |

In study v17, detumbling took 614 s, from 0.042 rad/s to a proved dwell below 1e-5 rad/s.
The disposal requested 416 N in three arcs of 4,545 s in total and 210 m/s. The perigee at
the crossing is 79.5 km, so the run reports the perigee target of 80 km as achieved. The
attitude control used at most 0.0032 kg of fuel per chaser before contact. That is a
simulated value, not a proved bound.

### The same mission with a declared camera

Study `nonlinear-envisat-2026-12-25-v17-camera` has the same inputs and adds one option,
`sensor_visibility` with `minimum_visible_fiducials` 1, `field_of_view_half_angle_rad`
0.5236 and `boresight` `docking-axis`: a 30 deg camera fixed to the bus. The view of the
target can also be blocked by its own components. The mission completed on 2026-12-25 from
the same commit, in one run without a resumption.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `0bedc77de5d2bc924d1a07fb8214f46a80c126ab86cf3980dcbf0560c1d3163e` |
| `source-manifest.json` | `abed86fa9f8770d2181c5f7743267163e6f308c51d239530b8014f7bf9c27ed0` |
| `study-metrics.json` | `687a260af4d0e2eb4976ef32106f9bdc6b0b922b8757d90429c97976a231e110` |
| `nonlinear-certificates.jsonl.zst` | `3b338f4a6db690d770de5213d5a10530e81f65adbd9e8516ea9586445e64cf21` |
| `approach/mission_data.json` | `461e89ff4585d8b4c735724601d011d632ca70791bae75bb9e10c8d6fce52b5a` |
| `completion/lifecycle_data.json` | `c6134d0cb393ca04ea7d63f9cf858a5a165753b7f7e47f4b7159825e2ded2157` |
| `completion/complete_mission.json` | `30d33368752ae1cfc8158cb76d75ce8a1f92575b4d59813103bf7dde78b70374` |

No chaser lost the target at any sample, so the record holds no gap. The motion is that of
the mission without the camera: the two proof archives are equal, byte for byte. This also
shows that a second run of the same case repeats the first one exactly on this computer.

### The earlier version

Study `nonlinear-envisat-2026-12-24-v14` flew the same case on 2026-12-24 with thrust that
had the commanded direction exactly, and solved with GEKKO. The source is commit `5457d82`.
Its inputs are the three files as commit `532d3c5` has them. The bus rates in the table come from its attitude replay.
The limits on [drag identification](drag-identifiability.md) and the trials with rare plans
were computed from this study. In a copy of the run that was resumed after its last update,
contact began about 7 s after the arrival and the lock was admitted 12.7 s after it. The
proved bounds are at most 6.5 mm/s of the 10 mm/s contact speed limit and 79.6 mm of the
100 mm latch length. The disposal of the run itself had three burns of 1,356, 1,630 and
1,580 s. The ideal impulsive minimum for the same strategy is 579 kg of fuel. At the
crossing every state is at 120.127 km or higher at one instant and at 119.934 km or lower one
second later. The summary, the fuel record, the mission report, the study metrics, a track of
the disposal and the hashes of the full record are kept outside the repository.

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

The approaches of the lower and the upper case of study v14 arrived on 2026-12-25. Their
later stages are not recorded here. Both are development cases, not held-out cases. Both
runs were resumed from their own saved states.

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
On 2026-12-29 it drew the central mission of this table and ten more of the completed
missions below, each from its own record. The command needed 3.5 GB of memory for the central
mission. A run without recorded command times has no `nonlinear_command_timing.png`.

| ID | Result | File and field | Figure |
|---|---|---|---|
| L1 | All eight chasers arrive after 869 updates and 835.6 s; no stored plan expires. | `study-metrics.json`: `updates`, `approach_physical_elapsed_s` | `nonlinear_execution_timeline.png` |
| L1 | All 27,808 fleet holds of the approach are proved before they are flown. | `study-metrics.json`: `continuous_execution` | `nonlinear_execution_timeline.png` |
| L1 | The smallest clearance to the target is 0.197 m and the smallest spacing is 1.487 m, sampled along the motion. | `study-metrics.json`: `safety` | none |
| L2, L3 | Contact starts from the proved end of the approach. All eight attachments and one finite lock are admitted. | `lifecycle_data.json`: `attachment` | `nonlinear_finite_contact.png` |
| L4 | Detumbling and disposal use the sensors of the chasers. | `lifecycle_data.json`: `detumbling`, `deorbit` | `lifecycle/` |
| L5 | The simulated thrust turns with the simulated buses. Every hold charges the bound on the direction error, and no bus breaks a limit of that bound. | `chaser_attitude.json`: `audit` | none |
| L6 | One record covers 17,864 s from the release to the whole-set crossing of 120 km. | `complete_mission.json`: `result` | `lifecycle/` |
| L7 | Every update is late: 8.3 s in the median for about 0.96 s of flight. From the second update on, the stored plan covers more time than the update takes. | `orbexa-results show RUN` | `nonlinear_execution_timeline.png` |
| L8 | With a 30 deg camera fixed to each bus, no chaser loses sight of the target at any sample of the approach. | `approach/mission_data.json` of the camera mission: `sensor_visibility.outages` | none |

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
| Largest proved pad load in the lock, of its capacity | 0.76 |
| Largest pad load after the lock, of its capacity | 0.74 |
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
states. Its inputs are the three files in `config/`; its own copy of `observer.yaml` also
holds settings without effect that were removed later.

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
| Largest proved pad load in the lock, of its capacity | 0.76 |
| Largest pad load after the lock, of its capacity | 0.49 |
| Flight time from release to the end | 17,627 s |

The descending crossing of 120 km is proved for the whole state set. The burn ended at a
perigee altitude of 80 km, and the perigee at the end of the record is 73.7 km. Both
missions ended their burn on the osculating perigee, which changes along the orbit. The
current version ends the burn on the perigee predicted at entry.

**Flown again with the later code.** The same study completed on 2026-12-28 from commit
`a14169d`, in one run without a resumption. The approach is the same to the digits of the
table above: 684 updates, one of them with the stored plan, a clearance of 0.296 m and a
spacing of 1.525 m. The burn of 75.8 N took 4,239 s for 208 m/s and 110.2 kg of fuel. The
largest pad load was 0.76 of the declared capacity in the lock and 0.74 after it, and the
mission ended after 17,651 s.
The perigee at the end is 79.5 km, below the target of 80 km, so this mission reports the
perigee as achieved.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `7d0fc02a34676d2cae79730ed6ce07384ac51258688efb87b8326174afdd34db` |
| `source-manifest.json` | `cbbabfaf820a0da83a04e12e7408ad783c56affe3dfd3c2a60778668d7d98c54` |
| `study-metrics.json` | `7f67659cdcca395801cba4ca81cce9d1377da6239c034637dea68925e4e2b4bc` |
| `nonlinear-certificates.jsonl.zst` | `6f86459c6af35d5a682de6cc8882f47e9bcdde7c2c31a2165284fa4d34e12926` |
| `approach/mission_data.json` | `a21f7c229de249dd86009c7dc41ffdf06af491065e1ab9885727bfb580f1fc2a` |
| `completion/chaser_attitude.json` | `535a9a5366a28b62fd1333c38432925747f1ab495051c86f6f7f1080d9b43234` |
| `completion/lifecycle_data.json` | `36dffee707012fafc4036a9e75e4e1b8333f1b4771ee6a52e69b7d750649ef59` |
| `completion/complete_mission.json` | `dbf75d4009f649892622072f486e584214e3d20bd6674fe6fa74127c285afacb` |

### The same satellite with every plan and command in time

In the missions above, every update took longer than the time that it covers. Study
`nonlinear-observer-ahead-2026-12-26-v3` gives the computations flight time: a plan starts
12 updates after its observations, and every command is computed from measurements that are
at least 0.25 s old
([method](mission-readiness.md#computing-time-of-every-command)). This mission completed on
2026-12-26 from commit `4423090`, in one run without a resumption. Its inputs are
`config/observer.yaml`, `config/spacecraft/observer.json` and
`config/observer-ahead-study.json`.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `d64b8f6945d749b6c88809ec73a69d5c07ef95c1820e4f1d53168c39646ae6d6` |
| `source-manifest.json` | `ab1b4c537a504db1267284129b8e3e2dd77b140f8fcd04cc4ceadd451f948798` |
| `study-metrics.json` | `f2469c24648411ffb3346849d5b95a61ef04c5fdad3e99a04a8440f2d8826334` |
| `nonlinear-certificates.jsonl.zst` | `38388c81c6ceaf631acfb24441c6be1fc2bde5ce9541f15d1c0b67b9f61e69bd` |
| `approach/mission_data.json` | `8ca658b609381caae781b30356175512400ff3dd507869f3e3044c24c5a99988` |
| `completion/chaser_attitude.json` | `353d4db1ed11727daaf82aed5e572e4c04006a0546c171a0b9ece51f4bdeeed0` |
| `completion/lifecycle_data.json` | `313c52953bf23b8d071a230be8954320eb663a4d4814a64e7008ff6937661772` |
| `completion/complete_mission.json` | `7b3ab841fe8f2d04cb667a509e9251b2efc0c57632df6b29d389c83fca5c968c` |

| Quantity | Value |
|---|---|
| Updates until arrival | 722 |
| Flight time of the approach | 694.2 s |
| Commands of the approach, and how many were late | 32,736, none late |
| Least time between a command and its hold | 0.035 s |
| Computing time of all commands of an update, median and largest | 0.39 s and 0.83 s, for 0.96 s of flight |
| Plans that were flown, all ready in time | 60 |
| Computing time of a flown plan, median and largest | 2.7 s and 3.5 s of 11.5 s |
| Shortest remaining plan | 30.3 s |
| Smallest sampled clearance to the target | 0.294 m |
| Smallest sampled spacing | 1.537 m |
| Detumbling, from 0.042 rad/s to a proved dwell below 2e-5 rad/s | 562 s |
| Burn | 71.6 N requested, 4,507 s, 209 m/s |
| Largest turning rate in the disposal, with a declared limit of 0.03 rad/s | 0.0293 rad/s |
| Fuel used in disposal | 110.6 kg of 199.4 kg |
| Largest proved pad load in the lock, of its capacity | 0.91 |
| Largest pad load after the lock, of its capacity | 0.24 |
| Flight time from release to the end | 17,724 s |

The descending crossing of 120 km is proved for the whole state set, and the perigee at the
end of the record is 79.5 km. The 61st plan, begun one update before the arrival, found no
solution and was not needed.

One process computed the commands of both chasers. The computer had four logical processors
(Intel Xeon at 2.3 GHz) and ran other missions, but this process had a higher priority. The
simulated clock stood still during every computation, so this compares recorded computing
times with a schedule. It is not a flight in physical time, and the stages after the arrival
have no such schedule. `nonlinear_command_timing.png` of `orbexa-figures mission RUN` shows
the time of every command and plan.

### The same satellite without any sensor near the arrival

The case `blind-arrival` of study `nonlinear-observer-outage-2026-12-27-v1` **completed** on
2026-12-27 from commit `19b8a70`. It has the options and the seed of the mission above, but no chaser gets
any measurement from 674 to 760 s. The usual arrival is after 694 s. The study file declared
the case before this flight, but after a trial had survived the same outage.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `5406415dae8f53d64bb4550cb56f48a2cbaea46e7c2a6b4d61297ba087fc5259` |
| `approach/mission_data.json` | `7aa9eb74cc7df67aa5009e844eab9b1080ee44721b0b336b2e2e285681c4aade` |

| Time after the release | Largest proved position error on any axis | Largest distance to the center of the target |
|---|---|---|
| 673 s | 0.6 mm | 2.0 m |
| 692 s | 5 mm | 2.8 m |
| 721 s | 47 mm | 4.8 m |
| 760 s, the last update without measurements | 181 mm | 6.5 m |
| 808 s | 0.7 mm | 4.1 m |
| 927 s, the arrival | 0.6 mm | 2.0 m |

| Quantity | Value |
|---|---|
| Updates until arrival | 964 |
| Flight time of the approach | 927.0 s |
| Retreats during the outage, both ready in time | 2 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.41 mm/s |
| Smallest sampled clearance to the target | 0.288 m |
| Smallest sampled spacing | 1.535 m |
| Proved translation fuel per chaser | 0.53 to 0.60 kg |
| Smallest fallback fuel left of 10 kg | 3.73 kg |
| Fuel used in disposal | 110.5 kg of 198.8 kg |
| Flight time from release to the end | 17,727 s |
| Commands that were late with one process for the whole fleet | 34,154 of 47,840, by up to 43.9 s |
| The same with a computer on each spacecraft | 564, by up to 0.79 s |
| Plans that were ready too late | 4, begun at updates 313, 409, 702 and 793 |

At update 794, after the sensors had returned, no plan made ahead was ready, and the runner
proved one from the present boxes. This mission was therefore not flown in real time.

The second retreat was proved until 4 s after the outage, and two later jobs found no other.
A longer outage could therefore have ended this mission. The controller was changed for that
reason, and the [next section](#the-same-loss-of-all-sensors-when-the-fleet-leaves-first)
repeats the case.

### The same loss of all sensors when the fleet leaves first

The same case of the same study **completed** once more on 2026-12-27, from commit `6f1e8d1`.
With this code a fleet without measurements prefers a stored plan that
[leaves the target](fleet-fallback.md#leaving-the-target) to one that stays beside it. Trials
of the same outage came first.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `204c3a6ff6ac3bbe6a760b283f8838dc51c7c98dd17c417d58e42a0116f25f69` |
| `approach/mission_data.json` | `92d03c0d6cdcc6b61e01681163567dc0e301688a6eb90286fc087759974f10c1` |

| Time after the release | Largest proved position error on any axis | Largest distance to the center of the target |
|---|---|---|
| 684 s | 3 mm | 3.2 m |
| 711 s | 39 mm | 5.0 m |
| 738 s | 93 mm | 7.0 m |
| 760 s, the last update without measurements | 143 mm | 8.5 m |
| 778 s | 0.8 mm | 9.5 m |
| 939 s, the arrival | 0.6 mm | 2.0 m |

| Quantity | Beside the target, `19b8a70` | Leaving first, `6f1e8d1` |
|---|---|---|
| Updates until arrival | 964 | 977 |
| Flight time of the approach | 927.0 s | 939.5 s |
| Time for which the last retreat was proved beyond the outage | 4 s | 31 s |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.41 mm/s | 3.54 mm/s |
| Smallest sampled clearance to the target | 0.288 m | 0.292 m |
| Smallest sampled spacing | 1.535 m | 1.534 m |
| Proved translation fuel per chaser | 0.53 to 0.60 kg | 0.54 to 0.56 kg |
| Smallest fallback fuel left of 10 kg | 3.73 kg | 3.69 kg |
| Fuel used in disposal, of 198.8 kg | 110.5 kg | 110.0 kg |
| Largest pad load at the lock, of its capacity | 0.53 | 0.84 |
| Flight time from release to the end | 17,727 s | 17,665 s |

The fleet was further away at the end of the outage, its position error was smaller, and its
plan would have lasted longer. It paid with 12.5 s more until the arrival. The larger pad load
comes from another state at the contact; the two missions do not show whether leaving first
causes it.

The computer was busy with other missions. With one process 32,768 of 46,304 commands were
late, by up to 122 s. With a computer on each spacecraft 14,650 would have been late, by up to
11.3 s. Seven plans were ready too late and were dropped. This is therefore not a flight in
real time either.

### The same satellite without any sensor for 150 s after the release

The case `release-outage` of the same study **completed** on 2026-12-28 from commit
`6f1e8d1`. No chaser gets any measurement from 5 to 155 s. The run was continued once from
its own saved state, after update 16. The study file declared the case before this flight,
but after a trial had survived the same outage.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `bb862673bc6a35351012f7a3061334a2db9c69446d49dd565e77289b805836b6` |
| `approach/mission_data.json` | `9429dbf7519ca08152dd784ad9171c6a6ce88b96164f512049df7435d8b9c168` |

| Time after the release | Largest proved position error on any axis | Distance between the chasers |
|---|---|---|
| 5 s | 8 mm | 1.8 m |
| 58 s | 216 mm | 5.4 m |
| 115 s | 510 mm | 12.2 m |
| 155 s, the last update without measurements | 750 mm | 28.8 m |
| 156 s | 12 mm | 29.3 m |
| 173 s | 3 mm | 36.5 m |

| Quantity | Value |
|---|---|
| Updates until arrival | 1,100 |
| Flight time of the approach | 1,057.9 s |
| Changes to a new stored plan during the outage, all ready in time | 4 |
| Time for which the last of them was proved beyond the outage | 37 s |
| Shortest stored plan during the outage | 22.1 s |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.44 mm/s |
| Smallest sampled clearance to the target | 0.296 m |
| Smallest sampled spacing | 1.556 m |
| Proved translation fuel per chaser | 1.10 to 1.12 kg |
| Smallest fallback fuel left of 10 kg | 2.42 kg |
| Fuel used in disposal | 109.9 kg of 197.7 kg |
| Largest pad load at the lock, of its capacity | 0.76 |
| Flight time from release to the end | 12,025 s |

The fleet drifted apart as the stored plans intended, stayed about 300 m from the target and
closed up again after the outage. Without an outage the approach takes 694 s. This one took
longer for two reasons: the outage itself, and a computer that flew other missions at the
same time. Of the 92 plans made ahead, 26 took too long, most of them near the target, where
the fleet then flew its retreat and had to come back.

At update 675, with all sensors working, the stored plan had only 0.5 s left and no new plan
was ready. The runner then proved a retreat from the present boxes while the simulated clock
stood still. With one process 42,053 of 56,000 commands were late, by up to 284 s. With a
computer on each spacecraft 39,230 would have been late, by up to 44 s. This mission is
therefore not a flight in real time.

### The same satellite when the sensors never return

The case `no-return` of the study `nonlinear-observer-outage-2026-12-29-v2` ended on
2026-12-29 as declared: the fleet **stopped its engines in a drift that is proved clear**. It
flew the package files of commit `8d78327` in one piece. All sensors fail 674 s after the
release, at the end of the approach, and stay off. The mission did not capture the satellite,
so its status is `FAILED` with the message `ENGINES_STOPPED`.

This was not the first flight of the case. Earlier flights used earlier versions of the
[search for a safe stop](passive-safety.md#stopping-the-engines-in-time). In the first of them
the simulated clock stood still during each search, and the engines stopped at 783.7 s.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `771d215f4655f1db91a19fc6f5ed9203444b22d40a660cb2d0e5cf90dd7047ab` |
| `approach/mission_data.json` | `c40a2c101782a91216d9c5bc6a706f32cbcdb3007bddd0fe3c2ff970a57421d7` |

| Time after the release | Largest proved position error on any axis | Distance of the chasers to the center of the target |
|---|---|---|
| 674 s, the last update with measurements | 0.6 mm | 2.0 m |
| 702 s | 7 mm | 2.0 m |
| 738 s, the first missed deadline | 27 mm | 2.0 m |
| 753 s, the second missed deadline | 38 mm | 2.4 m |
| 769 s | 61 mm | 4.4 m |
| 801.0 s, the engines stop | 118 mm | 6.9 m |

| Quantity | Value |
|---|---|
| Plans made ahead without measurements and flown, all ready in time | 6 |
| Plans dropped because a safe stop was already known | 2 |
| Late commands of 38,400 | 0 |
| Smallest sampled clearance to the target before the stop | 0.284 m |
| Smallest sampled spacing before the stop | 1.537 m |
| Time for which the drift is proved clear | 6,052 s, one orbit, as declared |
| Smallest proved distance to the center of the target in this time (needed: 5.51 m) | 6.76 m |
| Smallest proved distance of the two chasers (needed: 1.10 m) | 4.07 m |
| The same two distances in the simulated drift | 6.89 m and 4.37 m |
| Trials of the search for a safe stop | 46, of which 4 proved a drift |
| Computing time of the trials | 113 s, at most 6.5 s for one |

In the first 85 s without measurements no trial proved a drift, because the fleet was still
beside the target. The plans kept it there for 74 s, then the stored retreat led it away.
At 766 s the search had proved a stop at 784 s. While the fleet flew on, it proved later ones
at 795, 799 and 801 s, each at least 4 s before its time.

The search has a computer process of its own in this record. Each trial counts from the update
at which that process would have finished it. The simulation itself computed the trials while
its clock stood still, so this shows that the measured computing times fit, not that the
processes ran side by side.

A proof from the saved state at the stop with `orbexa-passive-safety --orbits 5` lasts longer:
contact with the target is excluded for the first 4.06 orbits, which are 6.8 hours, and contact
between the chasers for all five.

### Twenty-two random missions of the same satellite

Study `nonlinear-observer-random-2026-12-29-v1` (`config/observer-random-study.json`) draws 22
missions in which the orbit, the drag of all spacecraft, the spin, the sensor errors, the lost
measurements and the thruster errors change at the same time. The study file states the rule of
the draws. The rule, the cases and their number were fixed in commit `8c30dff` before the first
flight, no case was exchanged, and every outcome counts. The missions flew on 2026-12-29 from
that commit. They have the options of the
[mission in time](#the-same-satellite-with-every-plan-and-command-in-time), and a fleet that
misses its deadline may try again.

**Result.** All 22 missions **completed**, each in its first attempt to arrive and with the
descending crossing of 120 km proved for the whole state set. If less than 90% of the missions
that the rule can draw completed, 22 in a row would have a probability of less than
0.9²² = 0.098. At least 90% of them therefore complete, with a confidence of 90%. This is a result
about simulated missions of this satellite. It says nothing about another spacecraft, about
values outside the drawn ranges or about hardware.

| Quantity | Range over the missions |
|---|---|
| Flight time of the approach | 692 to 716 s |
| Smallest sampled clearance to the target | 0.293 to 0.296 m |
| Smallest sampled spacing | 1.51 to 1.54 m |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.34 to 3.92 mm/s |
| Plans that were flown, all ready in time | 59 to 60 |
| Longest computing time of a flown plan, of 11.5 s | 5.5 to 11.3 s |
| Largest proved pad load in the lock, of its capacity | 0.37 to 0.89 |
| Largest pad load after the lock, of its capacity | 0.27 to 0.42 |
| Detumbling, from the spin at the lock to a proved dwell | 528 to 587 s |
| Burn of the disposal | 207 to 209 m/s in 2,585 to 4,255 s |
| Fuel used in disposal, of 199 kg | 109.5 to 110.8 kg |
| Perigee at the end of the record | 79.5 km |
| Flight time from release to the end | 11,854 to 17,722 s |

| Case | Eccentricity, 10⁻³ | Drag of the target and the chasers, 0.01 m²/kg | Spin, deg/s | Range error | Measurements lost | Thruster gain error | Arrival | Clearance | Spacing | Pad load in the lock | Late commands with one process |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 01 | 0.99 | 3.6 and 8.0 | 2.32 | 0.51 mm | 4.2% | 0.15% | 694.2 s | 0.294 m | 1.53 m | 0.53 | 1,805 |
| 02 | 0.92 | 3.2 and 2.5 | 2.04 | 0.61 mm | 4.6% | 0.19% | 693.2 s | 0.296 m | 1.53 m | 0.40 | 573 |
| 03 | 0.39 | 3.7 and 5.4 | 2.48 | 0.57 mm | 0.1% | 0.18% | 693.2 s | 0.296 m | 1.54 m | 0.88 | 846 |
| 04 | 1.17 | 2.0 and 7.4 | 2.63 | 0.60 mm | 0.2% | 0.16% | 693.2 s | 0.296 m | 1.54 m | 0.86 | 2,903 |
| 05 | 1.03 | 1.1 and 4.0 | 2.67 | 0.52 mm | 1.3% | 0.18% | 693.2 s | 0.295 m | 1.54 m | 0.78 | 19,451 |
| 06 | 1.54 | 2.5 and 6.2 | 2.54 | 0.72 mm | 3.8% | 0.11% | 716.3 s | 0.295 m | 1.51 m | 0.79 | 20,744 |
| 07 | 1.40 | 3.7 and 4.7 | 2.27 | 0.53 mm | 4.0% | 0.19% | 695.2 s | 0.294 m | 1.53 m | 0.81 | 20,001 |
| 08 | 1.29 | 2.0 and 8.2 | 2.36 | 0.62 mm | 1.6% | 0.16% | 693.2 s | 0.296 m | 1.53 m | 0.57 | 20,213 |
| 09 | 1.22 | 1.7 and 3.5 | 2.49 | 0.58 mm | 3.7% | 0.16% | 695.2 s | 0.294 m | 1.53 m | 0.89 | 5,578 |
| 10 | 0.88 | 1.8 and 4.5 | 2.80 | 0.67 mm | 0.6% | 0.14% | 693.2 s | 0.296 m | 1.53 m | 0.74 | 0 |
| 11 | 0.68 | 1.7 and 7.6 | 2.55 | 0.71 mm | 1.5% | 0.12% | 693.2 s | 0.296 m | 1.54 m | 0.40 | 0 |
| 12 | 0.85 | 3.7 and 5.8 | 2.53 | 0.67 mm | 1.9% | 0.18% | 694.2 s | 0.295 m | 1.53 m | 0.61 | 249 |
| 13 | 0.54 | 2.2 and 2.4 | 2.71 | 0.57 mm | 1.0% | 0.19% | 693.2 s | 0.295 m | 1.53 m | 0.68 | 0 |
| 14 | 1.05 | 1.0 and 3.0 | 2.55 | 0.52 mm | 2.5% | 0.19% | 694.2 s | 0.294 m | 1.53 m | 0.37 | 0 |
| 15 | 1.10 | 1.1 and 3.3 | 2.53 | 0.54 mm | 0.4% | 0.11% | 693.2 s | 0.295 m | 1.53 m | 0.60 | 1,380 |
| 16 | 0.90 | 2.2 and 6.9 | 2.69 | 0.73 mm | 3.9% | 0.16% | 694.2 s | 0.293 m | 1.54 m | 0.54 | 4,928 |
| 17 | 0.70 | 2.0 and 5.9 | 2.15 | 0.56 mm | 2.8% | 0.16% | 693.2 s | 0.295 m | 1.54 m | 0.62 | 11,779 |
| 18 | 0.99 | 2.4 and 2.2 | 2.74 | 0.69 mm | 2.1% | 0.16% | 694.2 s | 0.295 m | 1.53 m | 0.68 | 19,249 |
| 19 | 0.95 | 1.7 and 3.7 | 2.51 | 0.60 mm | 3.6% | 0.11% | 693.2 s | 0.295 m | 1.53 m | 0.80 | 3,657 |
| 20 | 0.77 | 2.9 and 7.0 | 2.09 | 0.74 mm | 2.7% | 0.15% | 693.2 s | 0.295 m | 1.54 m | 0.55 | 12,915 |
| 21 | 1.43 | 2.5 and 2.8 | 2.78 | 0.72 mm | 4.4% | 0.13% | 692.3 s | 0.296 m | 1.54 m | 0.62 | 1,590 |
| 22 | 0.40 | 1.9 and 8.0 | 2.65 | 0.68 mm | 4.4% | 0.15% | 693.2 s | 0.295 m | 1.54 m | 0.85 | 5,289 |

**These missions do not show operation in real time.** The computer ran up to four missions at the
same time. If one process computes for the whole fleet, 153,150 of 720,832 commands would have
been late, by up to 113 s. With a computer on each spacecraft 36,482 would have been late, by up to
10.1 s. The clock of the simulation stands still during each computation, so the motion does not
contain these delays. The [mission in
time](#the-same-satellite-with-every-plan-and-command-in-time) had a higher priority than the other
programs, and these missions did not.

The simulation does drop a plan that is ready too late. This happened twice. In case 06 the plan
begun at update 529 took 12.8 s of the 11.5 s that it had. The fleet flew its stored plan until the
next one was ready, and arrived 21 to 24 s later than in the other cases. In case 07 the plan begun
at update 721 took 13.0 s, but the fleet arrived without it.

No file of these missions is kept. This section holds what remains of their results.

| Case | `study-metrics.json`, SHA-256 | `approach/mission_data.json`, SHA-256 |
|---|---|---|
| 01 | `50ca5b8e84abab8822e99e168b80988688315d924dd23b6070c4c30eedb15491` | `9661b4fb7041153e7e8088b50348f9728126ba0e1ff31a8764cfe8c45ba51d72` |
| 02 | `3ae7319d10a2ab79720cab8a77a1ee689fa974954068bc225aaf6ac0e967b8f2` | `0d354e4f3e2eb5e83d676ce028683378d8cca19f14d6699ee1b0734aa1584714` |
| 03 | `fae3a4ad40fad88ddd79cea5d4545966afb00d2e3cf80effefeb02b3bc78dcd7` | `212ac99aa3a88b4d60c5d494785609a50aa0c2e1cd1057d73397021dcc62ca85` |
| 04 | `fe7bcdc9303436addec1c5ab373eb3d22565dd1202bacc6af10ad6e86d7ecfdb` | `274c8ef9f2ee6d4c84d7f32a26f36eef66a881d4797b3116a8ec175fde0cb65c` |
| 05 | `934a382bf52113bd46aa9a2cbe04574e23e30ed629eb15030a16bf1ca55fa46f` | `1b59749c5fa91c0efe303278fece9e9388f75d8120972606e3dcb3240fec5758` |
| 06 | `849eb00359031a160be112030a5cd6e9459e3533b2a26f185a7ffd516241e99f` | `a52effdb69b8fa128aee92ee564ef822127b02d2ab444d35d588be1d92e79b21` |
| 07 | `8ad43cc20bad8e93c0d31d66f090dc8ecffa40e8e83cd50d3bf915289e5e1907` | `165423d67085fb4c628f8e0fd5de7517d5004e6a3cec690baa164adab0ad8d94` |
| 08 | `691be62a64bd14e4689fa15761157a7c575b8c5cd41bee5be3ff7f925ee9c9e2` | `808d288e4fb9af691ae8ba385ef66b9c5b8bc806d9505a9bc6ee960f97db2f6d` |
| 09 | `b4c118e02b45ed505f704f6079a91e3883c5674480cc255d9ae47a38873458df` | `c4030b0ef556509991f93e428cfae15c4b6233b906494383b4407eaab164c669` |
| 10 | `796350882ef6c8603c515a506589b5f706e86527f86a3ee86453e4b9ecdc730c` | `664201cdf313e2b5c1f167c305561a54cbf0463083112176356423b17fe14fa8` |
| 11 | `cc3c7719c887a3a8f3d318a8ceb0fa0d823aecac3dad0be17f9d5c86c8548735` | `2753b3b4e6d9e7f6827bea4a10be135b2f3fbaf4b9ce184145d3db3c615299ad` |
| 12 | `a2d400d1a710d769de037a3aabb29d80afffe865d7a879c9287d34022140adac` | `010589fa878b663e56f2a10723a4c22d4ef0ec58e8811d9b95b8a13548d082c4` |
| 13 | `7f273a10724f35e16dcd71d2f37c0315edb4b05421f5cbbab8b87b0a0f700a9c` | `54fc2ed989394dbd41e82e762ccd0b30afb34aff68874a01fd3af07f8bbedd1f` |
| 14 | `d2c771fb00b83504cf83e0245510c0efa8f6166326dd6403499ec995812a870e` | `c1080ff0366d54ce0d1c8aee1723be5aa1b43bc8d91cc3cbb236760a71f71d38` |
| 15 | `f7d0b7923b9c27429729f00f6cef72bb1c3b730fea84ba4b34588523d7c3d93b` | `15bc8cbc04f9d829c3a42a6c2e34c3e084db291b8d2bacb23fce18aa9c8faca0` |
| 16 | `bfeceb7dbca616b28396d3a3199810946fb88c95c3ce1fedf342c9cdd86628e2` | `bef86b39b6218111c6ba2abe2be0e832de9a814af228131baa58d65a500a5113` |
| 17 | `6d06294da5e44cf7a914b1cfad2dd733efc14a4c8dd9ab64b3518acca48f0e73` | `0085a9119598990810f568faa07acdac87ece16bc41c38500e8d25e4ebbce8a4` |
| 18 | `e95cf665b935e76931eb21344f947f16f6352755fe0a43e45981adc9aab02d68` | `61641d72346da9851428e07ca9fe313a9c7d0eba8ba9b66c4b5a855667f44fda` |
| 19 | `fbd430516700dba8903a8c9bed0297e636fe4c3c64f697d3c6ab1fb024b9d5f8` | `685b43291e94289e0b98d576ec2b50759b152e83cc281177db1b284ebe941e86` |
| 20 | `fc5bcb09b556bb3c2b4354d09c22ed367b687fe81b52338166963df1c2d56bdc` | `4339ab4ed3c24fc3b35f09bcb3438ce5642898f145759f5ce9a92bedecb8afb0` |
| 21 | `aed20ef15b1d8cc3235f65c50d78cce6ee836b2dabfc151afff96a9ed8c95f96` | `31a63732d6b736554ed7c813c93b354021d74433de905014c0de4eba465cfd25` |
| 22 | `70664b9403682266d400a33e67c7073000087e064a569fb3dfbee00da1649b02` | `33097ebf3bd3f6d37c63d5a4d1ae0adf08ad3af1963ad890b8bd5b9f2011a3a4` |

## Mission of an upper stage

A synthetic 2,810 kg spent upper stage with three chasers completed its mission on
2026-12-25, in one run without a resumption. It is a development case of study
`nonlinear-stage-2026-12-25-v2`. The source is commit `4598a03`. The inputs are
`config/stage.yaml`, `config/spacecraft/stage.json` and `config/stage-study.json`. The
simulated thrust turned with the simulated buses, and CasADi solved the planning problem.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `4f4e2eba41bcf7d720c5582afaad3dd27c8eb1b20af1b8ff57d42e6c2a8c3c8e` |
| `source-manifest.json` | `9b433763cdc10834a08bf4f8c877d114bff8873f286b40ed6986c8ceeabe2f5d` |
| `study-metrics.json` | `bf2f53cde8f6ec8918083d569f2c4bac04e633fa596ef05240d1fb2c42d09600` |
| `nonlinear-certificates.jsonl.zst` | `4a49a4034db09f41efb29ce1c52edc8eff24786d2ec0036e150453b387ade695` |
| `approach/mission_data.json` | `bc4ad02becbc66fa0a0fe62c01e18cacc9847a409767d670ef6a4374fbf469e3` |
| `completion/chaser_attitude.json` | `b4919a2159329e5f3024cea3965f30c498d5c5eddc7f02ffe1d7701fbaca04ad` |
| `completion/lifecycle_data.json` | `c0a2c9539079626c228baf9d089718549df9f960a2cecc6a57f668c85a0c893e` |
| `completion/complete_mission.json` | `ea70550fd9d4a18c681c168b3472f19feaa8a186ea8ee257bc4a9d8996922fe8` |

| Quantity | Value |
|---|---|
| Updates until arrival | 708 |
| Flight time of the approach | 680.7 s |
| Updates that flew the stored plan | 1 (the first) |
| Smallest sampled clearance to the target | 0.296 m |
| Smallest sampled spacing | 1.697 m |
| Largest bus rate, with a declared limit of 0.05 rad/s | 0.042 rad/s |
| Largest bus angular acceleration, with a declared limit of 0.05 rad/s² | 0.022 rad/s² |
| Detumbling, from 0.042 rad/s to a proved dwell below 2e-5 rad/s | 853 s |
| Burns | 61.8 N requested, seven arcs, 10,424 s in total, 209 m/s |
| Fuel used in disposal | 226.9 kg of 299.0 kg |
| Largest proved pad load in the lock, of its capacity | 0.66 |
| Largest pad load after the lock, of its capacity | 0.22 |
| Flight time from release to the end | 40,820 s |

The descending crossing of 120 km is proved for the whole state set. The perigee at the
crossing is 79.5 km, so the run reports the perigee target of 80 km as achieved. Every
update was late: 3.2 s in the median for about 0.96 s of flight, with four missions on one
computer.

### The same stage with every plan and command in time

Study `nonlinear-stage-ahead-2026-12-26-v1` flies this case with plans that start 12 updates
after their observations. Every command is computed from measurements that are at least
0.25 s old. The mission completed on 2026-12-26 from commit `40ba809`, in one run without a
resumption. Its inputs are `config/stage.yaml`, `config/spacecraft/stage.json` and
`config/stage-ahead-study.json`.

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `10cfbc63e4f581c25181a7db68f312954f438f29eab3730eac22a71484a00851` |
| `source-manifest.json` | `ff13e9735668ad8d6ed2d6dd8ce5c7fb706972aa38e4bf23fc728099f175988a` |
| `study-metrics.json` | `8bf0068a86a4e02769a07267225437f03327c12a6826f328992002d400593104` |
| `nonlinear-certificates.jsonl.zst` | `afdfa179bf407f8599c442a7e7c2450ec7c2f77213ef800ea988e11a7126f958` |
| `approach/mission_data.json` | `fb8cc10dc0886273fcdc235d11216c557f9570ba8a2285ba5432635ecb962725` |
| `completion/chaser_attitude.json` | `3b0feb908ad9ef4a2e42a63b6479393a87474e04e8a66354e87a3c14cd4814ce` |
| `completion/lifecycle_data.json` | `6b82ef2c8230f543d11922223d77250b4cb90c8c6cb3547cca1e9ce11aa90aa1` |
| `completion/complete_mission.json` | `f6145cc2f5a6a0a85fe5688c4c1e562bb3f01c6d6379cdee1a03fa902c33135c` |

| Quantity | Value |
|---|---|
| Updates until arrival | 758 |
| Flight time of the approach | 728.8 s |
| Commands of the approach, and how many were late | 35,040, none late |
| Least time between a command and its hold | 0.094 s |
| The same with a computer on each spacecraft | 0.115 s |
| Computing time of all commands of an update, median and largest | 0.52 s and 1.00 s, for 0.96 s of flight |
| Plans that were flown, all ready in time | 62 |
| Computing time of a flown plan, median and largest | 2.4 s and 3.5 s of 11.5 s |
| Shortest remaining plan | 29.3 s |
| Smallest sampled clearance to the target | 0.296 m |
| Smallest sampled spacing | 1.707 m |
| Detumbling, from 0.042 rad/s to a proved dwell below 2e-5 rad/s | 853 s |
| Burns | 74.7 N requested, 8,629 s in total, 209 m/s |
| Fuel used in disposal | 227.4 kg of 299.0 kg |
| Largest proved pad load in the lock, of its capacity | 0.50 |
| Largest pad load after the lock, of its capacity | 0.25 |
| Flight time from release to the end | 35,071 s |

The descending crossing of 120 km is proved for the whole state set, and the perigee at the
end of the record is 79.5 km. The conditions of the timing are those of the
[satellite's mission](#the-same-satellite-with-every-plan-and-command-in-time): one process
for the whole fleet, a simulated clock that stood still during every computation, and no
schedule for the stages after the arrival.

Eight other plans were not flown. The last one was not needed after the arrival. The first
guess of the other seven was refused near the end of docking, because the uncertainty of the
goal exceeded the terminal tolerance although no arrival deadline was set yet. Each time the
fleet flew on along its stored plan and the next plan was accepted. The check now
[waits for the deadline](arrival-policy.md).

## Envisat with a computer on each spacecraft

Study `nonlinear-envisat-ahead-2026-12-26-v2` flies the central case with plans that start 14
updates after their observations. Every command is computed from measurements that are at
least 0.25 s old. The mission completed on 2026-12-26 from commit `5b9c6fd`, in one run
without a resumption. Its inputs are `config/envisat.yaml`, `config/spacecraft/envisat.json`
and `config/ahead-study.json`. It is the third mission of this study. Two earlier ones
[failed](#two-earlier-missions-that-did-not-arrive).

| File | SHA-256 |
|---|---|
| `study-manifest.json` | `f8ad59f84730484a40dd41f4c11d686ae9efa75626677fa9d73b29f2171012b8` |
| `source-manifest.json` | `fbae58311ba6b2758bef7529c71001d5771eca12b8abbd7fca532265aa0b75f6` |
| `study-metrics.json` | `f9bec3c34093e34ff9f669046d3ee5302add8201e280e54b386f917d6e8d4e6c` |
| `nonlinear-certificates.jsonl.zst` | `954e662a8bd1e108c5c0425b7b67649829f0a689e9484421bf4efd112a041ddb` |
| `approach/mission_data.json` | `5f985a85a991927fde99c2279417f2439aec74c486a0a40cdc8d2d340482faf7` |
| `completion/chaser_attitude.json` | `a7fba1a05bc4e3d8d0c4a4c5fe127af3c8f8b5ac5a4d135eed328f8538a96745` |
| `completion/lifecycle_data.json` | `1c39d5b2ebb31d094edc1f060f0c0f2d4507783a53a2a8a3de4a40018bc3ba40` |
| `completion/complete_mission.json` | `a749ce5c249a9626b87da8e3482966914736238c9db21e0bd9bb8fc20574055d` |

| Quantity | Value |
|---|---|
| Updates until arrival | 1,036 |
| Flight time of the approach | 996.3 s |
| Commands of the approach, and how many were late with a computer on each spacecraft | 52,384, none late |
| Least time between a command and its hold, with a computer on each spacecraft | 0.107 s |
| Computing time of all commands of an update on one computer, median and largest | 0.46 s and 0.64 s, for 0.96 s of flight |
| Commands that were late with one process for the whole fleet | 43,916 |
| Plans that were flown, all ready in time | 72 |
| Computing time of a flown plan, median and largest | 7.2 s and 11.2 s of 13.5 s |
| Shortest remaining plan | 14.9 s |
| Smallest sampled clearance to the target | 0.160 m |
| Smallest sampled spacing | 1.488 m |
| Smallest fallback fuel left of 10 kg | 3.38 kg |
| Proved translation fuel per chaser | 0.42 to 0.52 kg |
| Detumbling, from 0.042 rad/s to a proved dwell below 1e-5 rad/s | 612 s |
| Burn | 441.3 N requested, 4,104 s, 209 m/s |
| Fuel used in disposal | 613.6 kg of 794.9 kg |
| Largest proved pad load in the lock, of its capacity | 0.69 |
| Largest pad load after the lock, of its capacity | 0.82 |
| Flight time from release to the end | 17,731 s |

The descending crossing of 120 km is proved for the whole state set, and the perigee at the
end of the record is 79.5 km.

One plan, begun at update 827, was ready after 14.5 s and therefore 1.1 s too late. Its
optimization took 4.6 s, as usual, but the search for its stored retreat took longer. The
fleet flew on along the retreat of the plan before, up to 2.6 m from its stations, and
[returned together](deployment.md#return-after-a-fallback) with the next plan. The last plan
was not needed after the arrival. No plan was refused.

One process computed the commands of all eight chasers on a computer with four logical
processors (Intel Xeon at 2.3 GHz). It had a higher priority than other programs that ran
at the same time. The times for a computer on each spacecraft assume that each one repeats
the shared work and has the speed of this computer
([method](mission-readiness.md#one-computer-on-each-spacecraft)). The simulated clock stood
still during every computation, no radio link is simulated, and the stages after the arrival
have no schedule.

### Two earlier missions that did not arrive

The first of these missions flew from commit `40ba809` and the second from commit `ab3b062`,
both on 2026-12-26. Both **failed**: they did not arrive within 1,200 updates.

| File | First mission, SHA-256 |
|---|---|
| `study-manifest.json` | `bf2c7cf62f517217300ef4f84252d8ab94e8ab3559531e9c6d87bdd767add4a0` |
| `source-manifest.json` | `6b30c00d8b30fbf77dc6edace0f061bd87da05237a70a816328c70dc8c848efb` |
| `study-metrics.json` | `0f2958c8d86b4be3b7b8bfd3735523b3967fb76ee0899fb76c45bcecca66232a` |
| `nonlinear-certificates.jsonl.zst` | `e871dd3696058bbbb84f625fac0a9d91d1aac86cf56e89dfa8bd4ca8a44c8a18` |
| `approach/mission_data.json` | `707b115386a5628025d90ef9ab9ecf7f2fb149def3ec7485c6fd0303abb25fde` |

| File | Second mission, SHA-256 |
|---|---|
| `study-manifest.json` | `a407fb44ca857887620d9c781a8f6aa2ef50674beb730466ca306b0e9140a892` |
| `source-manifest.json` | `7014b97923cdd5cf403adb2460842e3ba965d0552731a80246dbbeaa97d32c10` |
| `study-metrics.json` | `a63fd950d4c5a7eed6a23aaa4520427cca96f1da86d819c0e9e6d187c17211c5` |
| `nonlinear-certificates.jsonl.zst` | `873a781708f25912f11c056816d7f3551434f1cdb60d30ee41c5737babb15bb4` |
| `approach/mission_data.json` | `914fb6ff440ceff454c3c77e0c2bbc53b68ac6497b478cf99ba967ad70decfba` |

| Quantity | First mission | Second mission |
|---|---|---|
| Status | Not arrived after 1,200 updates, 1,154.1 s | Not arrived after 1,200 updates, 1,154.1 s |
| Commands, and how many were late with a computer on each spacecraft | 62,880, none late | 62,880, none late |
| Least time between a command and its hold, with a computer on each spacecraft | 0.082 s | 0.079 s |
| Commands that were late with one process for the whole fleet | 50,752 | 62,453 |
| Plans that were flown, all ready in time | 83 | 82 |
| Computing time of a flown plan, median and largest | 6.6 s and 10.8 s of 13.5 s | 6.8 s and 10.7 s of 13.5 s |
| Plans that were refused | 7, at updates 813, 818, 935, 939, 1,041, 1,102 and 1,163 | 3, at updates 995, 1,029 and 1,077 |
| Plans that were ready too late | none | 1, at update 799, after 14.1 s |
| Shortest remaining plan | 20.7 s | 14.9 s |
| Smallest sampled clearance to the target | 0.376 m | 0.292 m |
| Smallest sampled spacing | 1.486 m | 1.453 m |

All seven refusals of the first mission concern the first guess of `chaser_2`, which lay
inside the distance reserved around a component of the target. The second mission flew with a
correction of this. Its first retreat followed a plan that was ready 0.6 s too late, while
two other programs used the same four processor cores. Its three refusals concern two
chasers that were planned too close for the tubes of the next stored plan. The
[readiness guide](mission-readiness.md#one-computer-on-each-spacecraft) describes the
consequences and the corrections.

### Envisat when the sensors never return

The case `no-return` of the study `nonlinear-envisat-ahead-2026-12-29-v3` flew four times on
2026-12-29. All sensors fail 970 s after the release and stay off. The fleet should then stop its
engines in a [drift that is proved clear](passive-safety.md#stopping-the-engines-in-time), as the
[small satellite](#the-same-satellite-when-the-sensors-never-return) did. The first three
missions found no such stop in time. Each of them ended when the feedback had no proved hold
left, with the message `EXECUTION_REFUSED`. Nothing had touched the target until then. **In the
fourth mission all eight chasers stopped their engines in time**, 14.7 s after the failure, in a
drift that is proved clear for one orbit. The inputs are `config/envisat.yaml`,
`config/spacecraft/envisat.json` and `config/ahead-study.json`.

The missions flew with four versions of the search:

- The first flew from commit `8d78327`. Its search knew the target only as a sphere, and the
  fleet was still inside this sphere.
- The second flew from commit `3177ad1`, whose search also proves drifts [beside the turning
  body](passive-safety.md#which-distance-is-proved).
- The third flew from commit `f46c844`. Its proofs are faster, and it tries several stops at once.
- The fourth flew from commit `752e84e`. Every chaser
  [rehearses only its own part](fleet-fallback.md#new-plans-during-an-outage) of the stored plan,
  and the trials use the result.

| File | First mission, SHA-256 |
|---|---|
| `study-manifest.json` | `ec7656bc94b7234a18a41c3a55243c82451d4e28ba02a6b5560b7478127d301b` |
| `source-manifest.json` | `fefb7e106e2e282ef858caa8fbffcbcef7951e000637414f7e60da6252215c40` |
| `study-metrics.json` | `f9d84c2aff28b0f28f0c0ca2f49148fa434cb750c6d30b4fdc9bb2b5e0b212bd` |
| `nonlinear-certificates.jsonl.zst` | `0bd82cabf95ca3e3efa28d5bafd37bf7ee8da73c9cd4d4a27f0826ca9f0375f2` |
| `approach/mission_data.json` | `206bf128593a16a024364829fd287a95cdec3bbb13f0a20bb5994a0292d78b75` |

| File | Second mission, SHA-256 |
|---|---|
| `study-manifest.json` | `7615cf922eb35f1ebde6956a7db259964ba50e41522eb8ebd3fdff2138755a73` |
| `source-manifest.json` | `80eaaf034cfd6a65b5b71e33a04e55af3e109db9c83be13a0b7316a8a0dd9728` |
| `study-metrics.json` | `4d085fc770db6bdeb770868f1e84778b6d24f01f20f4bb2582b280636304bc31` |
| `nonlinear-certificates.jsonl.zst` | `bdbf3c9f48ae7906071466b9e14757360811bfd19e1ba6bd6635a5c2e5057c01` |
| `approach/mission_data.json` | `306ecd9d63ebdc8e4ee2879166a8d89b5f24e49b46aae49a217027546dcf326d` |

| File | Third mission, SHA-256 |
|---|---|
| `study-manifest.json` | `7abb3e650ce49fdf472491a27ed89fe3f5da4c573b4476b2929d538b682dd34e` |
| `source-manifest.json` | `b1e29c63617c22fde721a708d65a69da2d67acdf036e5c3fe0294b7c27fb6b23` |
| `study-metrics.json` | `b424a7ff0dd4428f56cbd3ab4ff2b56303ec718bd42804d9b049e3c3636b4b3c` |
| `nonlinear-certificates.jsonl.zst` | `d610438a1b8af3e883fa43d657e02fe7e240ff75b02ea6db9bed39c47a92d4dd` |
| `approach/mission_data.json` | `39631cc56f4b3ec32ba37c7ff94e082fb0e5138f1c21961e507cbd7ec96c8324` |

| File | Fourth mission, SHA-256 |
|---|---|
| `study-manifest.json` | `3d5f93e810ca1cccf0ab7b884bf1d107afd99a52b776d910dd5fc02f5db120e1` |
| `source-manifest.json` | `4af53923ad3cd12128cd1bf65c49b7122d5b676d42a036fac91e98eedb4d7824` |
| `study-metrics.json` | `5a5ac7cc9fa5d9a10872d47cd704dbf7efc903f50055c90f03abdbb9ec5834f4` |
| `nonlinear-certificates.jsonl.zst` | `050b7c4e7b7ef9f759b66608ba40e333427e1715ca8bbf2c0eb3a573664c1089` |
| `approach/mission_data.json` | `17749f9bcf681821da77a18b78168b9c855d5d091ffd388175955e43406640d6` |

| Quantity | First mission | Second mission | Third mission | Fourth mission |
|---|---|---|---|---|
| End, after the release | 1,078.6 s | 1,069.4 s | 1,037.8 s | 984.7 s, the engines stop |
| Distance of the chasers to the center of the target when the sensors failed | 3.3 to 4.1 m | 6.2 to 6.9 m | 4.9 to 6.9 m | 3.9 to 6.5 m |
| The same distance at the end | 8.3 to 12.8 m | 12.1 to 14.2 m | 5.7 to 7.1 m | 3.7 to 7.7 m |
| Largest proved position error on any axis when the sensors failed | 0.8 mm | 1.0 mm | 0.8 mm | 1.0 mm |
| The same error at the end | 303 mm | 217 mm | 127 mm | 15 mm |
| Plans made ahead after the failure, and how many of them were flown | 13, of which 2 | 15, of which none | 12, of which none | 1, of which none |
| Trials of the search for a safe stop | 25, none proved a drift | 3, all proved a drift, none in time | 30, all proved a drift, none in time | 9, all proved a drift, 3 in time |
| Computing time of the trials | 98 s, 0.9 to 26.2 s for one | 104 s, 17.6 to 51.9 s for one | 552 s, 4.6 to 33.3 s for one | 78 s, 3.9 to 16.0 s for one |
| Smallest sampled clearance to the target | 0.202 m | 0.365 m | 0.198 m | 0.198 m |
| Smallest sampled spacing | 1.495 m | 1.495 m | 1.495 m | 1.486 m |

The missions differ before the failure too, because a plan is flown only if it was computed
in time. In the second one no plan could be proved at update 981, so the fleet flew a stored
retreat just before the sensors failed.

**The stop of the fourth mission.** The rehearsal of the stored plan began at 971.3 s and took
1.3 s, so the first trials began at 972.6 s, 2.6 s after the failure. Eight processes tried one
stop each. Six of these stops were at most 6 s away, too soon for their proofs, which took 7.5 to
16.0 s. The other two were at 984.7 and 991.5 s, and their proofs were ready at 979.0 and 977.0 s.
A ninth trial proved a third stop between them, at 987.6 s.

At 984.7 s the fleet reached the first of these three stops. At this moment a new plan was
ready, and the fleet took it. The two later stops belonged to the old plan and no longer counted,
so the engines stopped. On the old plan the fleet could have waited 6.7 s longer for its sensors.
This is a property of the search, not of the proof.

| Quantity | Value |
|---|---|
| Last burns | 0.05 cm/s for `chaser_1`, none for the other seven |
| Time for which the drift is proved clear | 6,052 s, one orbit, as declared |
| Smallest proved room beside the turning body of the target | 0.33 m, for `chaser_2` just after the stop |
| Smallest room beside this body in the simulated drift | 0.47 m, for the same chaser |
| Smallest proved distance of two chasers (needed: 1.10 m) | 1.98 m |
| The same distance in the simulated drift | 2.01 m |
| Commands after the failure that were late with a computer on each spacecraft | none |
| The same for the whole approach | 161 of 51,616, by up to 1.04 s |

In the simulated drift all 36 pairs of spacecraft stayed farther apart than proved. The small burn
is needed only because of the time steps of the proof. The proof beside the turning body lasts
215 s, but it counts only for whole steps, and the last whole step ends at 198 s. In the next step,
from 198 to 242 s, only the distance of 21.1 m from the center of the target counts, and the burn
gives `chaser_1` the missing centimeters. With four more output times in this step the same proof
needs no burn.

Afterwards `orbexa-passive-safety --last-burn` repeated the proof from the recorded state. It proved
one orbit with a burn of 0.04 cm/s and two orbits with 0.27 cm/s, both for this chaser. For four
orbits it found no burn.

The mission did not capture the target, so its status is `FAILED` with the message
`ENGINES_STOPPED`. The 161 late commands were from 215 to 235 s and at 661 s after the release.

These are the three trials of the second mission. Each proof was ready after the stop that it was
for, so it could not be used:

| Search began | Stop that was tried | Proof ready |
|---|---|---|
| 971.3 s | 998.2 s | 1,023.2 s |
| 1,022.3 s | 1,039.6 s | 1,040.8 s |
| 1,040.5 s | 1,058.8 s | 1,074.9 s, after the end of the mission |

**A safe stop existed at every checked moment.** The proof of `orbexa-passive-safety
--last-burn` was repeated afterwards for a stop at each of 13 moments of the second mission, from
the failure to 1 s before its end. After each of them, one last burn of every chaser of at most
17 cm/s keeps all spacecraft clear of each other for a whole orbit. In the first 20 s after the
failure, 0.05 cm/s are enough. The search tries the latest stop of the stored plan first. With
eight chasers a trial took longer than the flight to that stop.

**The third mission lost its time before the search.** Every process first waited until one
rehearsal of the stored plan had flown all eight chasers to its end. This took 25.5 s, so the
first trials began 26.8 s after the failure. Each trial then flew the plan to its own stop again.
The stored plan ended 20 s after the first trial began, and the nearest miss was a proof that
was ready 2.9 s after its stop. All but the first of the plans that were made ahead contained
such rehearsals, and every one that was proved was late.

These were the first 13 of the 30 trials. The other 17 belong to retreats that the fleet flew
afterwards. They did not wait for a rehearsal, but each retreat was proved for less than 10 s,
and one trial took 10 to 33 s.

**The second and the third mission did not fly in real time.** When no plan made ahead was ready
at the end of the stored one, the runner [proved a retreat from the present
boxes](fleet-fallback.md#plans-made-ahead-of-the-motion) while the simulated clock stood still.
In the second mission this happened once, at update 1052, for 15 s. In the third one it happened
five times, from update 1057 to update 1075, for 13 to 32 s each. The records of both missions do
not count this time as feedback. For these updates they list no late command with a computer on
each spacecraft, which is wrong. The record of the fourth mission counts such time, but no such
retreat was needed.

Another entry of these records is wrong too. A trial that took longer than the rest of its plan has
the first update after that plan as `ready_q`, although it was not finished then. This concerns the
first and the last trial of the second mission and seven of the first 13 trials of the third one.
The times above are computed from the start and the computing time of each trial, which are right.

## Held-out comparison of the four arms

Study `nonlinear-envisat-heldout-2026-12-25-v2`, commit `0ef8689`, inputs
`config/envisat.yaml`, `config/spacecraft/envisat.json` and `config/heldout-study.json`.
The study declares three cases that no development run used. Each case has four arms:
adaptive or frozen drag estimate, and dynamic or fixed tube bandwidth. All twelve missions
completed on 2026-12-25 and 2026-12-26, with the crossing of 120 km proved for the whole
state set. The arms frozen/fixed of all three cases and frozen/dynamic of `heldout-c` were
continued from their own saved states after an interruption.

**Result.** In each of the three cases the four arms had the same outcome, arrival update
and margins. Neither the drag estimate nor the dynamic bandwidth helped or harmed this
mission.

Files of `heldout-a`:

| Arm | File | SHA-256 |
|---|---|---|
| adaptive, dynamic | `study-metrics.json` | `e92f5d39f4c6b9a7c93331c9eda0512b9839c23574bf1cddad63690ae10ac77c` |
| | `approach/mission_data.json` | `4b4f3acda04a900ffddcb076c4e6c4eedf6310444b3e40a0700e71e4fc1388af` |
| adaptive, fixed | `study-metrics.json` | `90f879de88d69381c8416c6533dd1d0975de10f2a0af407bd4ee8b9c85e88765` |
| | `approach/mission_data.json` | `c2d6e5b540c144cebab3b01e8604ca91d8e7efa197d26a916ae65c2893c90fb6` |
| frozen, dynamic | `study-metrics.json` | `ec2f64174a71499fe5df4aebac5221c6490b7f23e536f80bf7e7c55b5d256d03` |
| | `approach/mission_data.json` | `a0ba3c163118ec50b118af97abed740d6d555a98c7c9dc55457f7646e5a4d215` |
| frozen, fixed | `study-metrics.json` | `0a53af2e1768f557e9f2bd8e01c761190107e7c13ef610df977b8fb66ebb498a` |
| | `approach/mission_data.json` | `7703b0352994dc94365556d5aa51db86cd42724b15d004d577267b17cef61de2` |

Files of `heldout-b`:

| Arm | File | SHA-256 |
|---|---|---|
| adaptive, dynamic | `study-metrics.json` | `4dcd7b83d7f5dca3a76b6915a27f993034e9fd08e74ed7feff34481954f2a728` |
| | `approach/mission_data.json` | `6127b083643830f53689b9e38a2efd6d50e53d44edae8b056ebbe739a5ff256a` |
| adaptive, fixed | `study-metrics.json` | `c14c0929c12e305a10e02ea71caea03195e98bea629a180062f97f540cba1b57` |
| | `approach/mission_data.json` | `bafedc28a5cfe874a2c5563999500a84fcb431e15005a6db2b3c7b6e62b6b011` |
| frozen, dynamic | `study-metrics.json` | `c06fb487ba60ea897592d8abb362a6d532b0c463da9660cd4eac5610966137f9` |
| | `approach/mission_data.json` | `2947795c33d1b8d934bb84a94e3b0d9e6b8474c522104c08d343b91320f0fdcb` |
| frozen, fixed | `study-metrics.json` | `660dcb02b424cafe013b904322e8c5f04b1da63b8c350cc167de8585db0370b6` |
| | `approach/mission_data.json` | `27f2aa11e750955291ca1a9004b97b4399c9807cc3a1e34ba4c74dace23ffb0d` |

Files of `heldout-c`:

| Arm | File | SHA-256 |
|---|---|---|
| adaptive, dynamic | `study-metrics.json` | `b83f9cb51509541774f10ac320c4333ef2d9dc61162a06457617e84b978c56ec` |
| | `approach/mission_data.json` | `15a52a9bc07d9c0e47a1f5a3fed85f4b6fc0041c0ce63f920295c865ec1ff77f` |
| adaptive, fixed | `study-metrics.json` | `57c8656031ac853c7170063c11aa6c3023a1c42f76afad378af62d8c26a92a3e` |
| | `approach/mission_data.json` | `1a6a672d68c0c7ef65b5f7e87250b04f3d866caaba1b374ae683e5194685ed8f` |
| frozen, dynamic | `study-metrics.json` | `63d6a8d709b1319b0bff27d6baf2cdfaa4721734eddcadbee12d7a183eac3d58` |
| | `approach/mission_data.json` | `a2181634a804917caf570fded147a74e7b910b7f7bf505441e891d6b24392a1c` |
| frozen, fixed | `study-metrics.json` | `9e69107aa31152178526cf45b9815a276fa55bb5ce0b6edb03b3eb79e0d93a1f` |
| | `approach/mission_data.json` | `732c6794c4ffc104922ac78850e5e63c4063a5665670056a703dc8c1ded2f480` |

The proof archives of these runs were hashed and read once for the smallest margins, and
then deleted for lack of disk space. The runs can be repeated from the commit and the
inputs, but their archives cannot be read again.

| Quantity, all four arms | `heldout-a` | `heldout-b` | `heldout-c` |
|---|---|---|---|
| Updates until arrival | 869 | 869 | 869 |
| Updates that flew the stored plan | 1 (the first) | 1 (the first) | 1 (the first) |
| Smallest sampled clearance to the target | 0.198 m | 0.197 m | 0.196 m |
| Smallest sampled spacing | 1.485 m | 1.493 m | 1.488 m |
| Proved translation fuel per chaser | 0.35 to 0.44 kg | 0.32 to 0.39 kg | 0.33 to 0.40 kg |
| Smallest fallback fuel left of 10 kg | 4.45 kg | 4.50 kg | 4.49 kg |
| Fuel used in disposal | 608.4 kg of 795.5 kg | 610.5 kg of 796.0 kg | 608.7 kg of 795.8 kg |
| Flight time from release to the end | 17,708 s | 17,636 s | 23,414 s |
| Late updates | 869 of 869 | 869 of 869 | 869 of 869 |

The arms of one case differ far less than the table can show:

- **Adaptation.** The adaptive and the frozen arm flew the same approach to within 6 nm in
  `heldout-a`, 0.3 µm in `heldout-b` and 10 nm in `heldout-c`. The estimator excluded none of
  its four drag candidates, as the [identifiability bound](drag-identifiability.md) predicts.
  It could have changed little in any case: the model error, which includes every drag value,
  holds 0.6 to 0.7% of the bound that drives the tubes in the median and 2.7% at most. The
  measurement error holds 70 to 73% and the thruster error 19 to 23%.
  [What adaptation can improve](control-foundations.md#what-adaptation-can-improve) draws the
  conclusion.
- **Dynamic bandwidth.** The dynamic and the fixed arm flew the same approach to within
  0.08 mm in every case. The dynamic bandwidth went to its declared upper bound of
  1,200/rad and stayed there for 96% of its values, because the
  [best bandwidth](control-foundations.md#the-bandwidth-with-the-smallest-tube) is higher in every
  plan. This holds for tubes that did not yet restart after each update. The largest sliding tube radius is 22.2 m/rad in every arm of `heldout-a`, 22.1 m/rad
  in `heldout-b` and 22.4 m/rad in `heldout-c`.

### The four arms of the central case

The case `central` of study `nonlinear-envisat-2026-12-25-v17` was flown with the same four
arms, from commit `dd7deb0`. It is a development case. Unlike the held-out arms, these tubes
[restart from each navigation box](sensed-tube.md#the-tube-restarts-from-each-navigation-box).
All four missions completed on 2026-12-27 and 2026-12-28. Each was continued from its own
saved states after an interruption: twice in the two fixed arms, once in the two dynamic
ones.

| Arm | File | SHA-256 |
|---|---|---|
| adaptive, dynamic | `study-metrics.json` | `b361d21a6ba02a805004217016b196c0007306b209105171fe1c7be823934e08` |
| | `approach/mission_data.json` | `7ccd083b4828b0ff9d2e23ce555be93651351fd7cc99ab2c5f2e06f0ef9eb8b6` |
| adaptive, fixed | `study-metrics.json` | `b4744b309c3b181795d84fb77c4344d0743ac8c0afb096fec771f568bf070797` |
| | `approach/mission_data.json` | `a3a7f050d8a678020365fd339347cc8affa2858b0800a75f99f885ea3ca9ae28` |
| frozen, dynamic | `study-metrics.json` | `c1d5dc19ef871d45d7e5b88e347e553fc135fb9af920688f1cb5c190686cbf94` |
| | `approach/mission_data.json` | `b8807c9896d88b9feb7910abf87860c74ead3a8189d4b172b7745effd8f23f3b` |
| frozen, fixed | `study-metrics.json` | `b9ca75cdc4e03155f640fa1c578530d2a59bbe0902dc3ebec7aacbd31c035516` |
| | `approach/mission_data.json` | `a3c82a0c0deb27b54c6492f9f9154eb0041c73f2cabdc26f8d4b8a40b392b0a1` |

| Quantity | All four arms |
|---|---|
| Updates until arrival | 869 |
| Updates that flew the stored plan | 1 (the first) |
| Smallest sampled clearance to the target | 0.197 m |
| Smallest sampled spacing | 1.487 m |
| Largest radius of a position tube | 19 mm |
| Largest radius of a sliding tube | 9.7 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg |
| Fuel used in disposal | 614.9 kg of 795.6 kg |
| Flight time from release to the end | 17,864 s |
| Late updates | 869 of 869 |

- **Adaptation.** The adaptive and the frozen arm flew the same approach to within 0.08 µm.
  No drag candidate was excluded. The model error holds 0.7 to 1.4% of the bound that drives
  the tubes in the median and 3.1% at most.
- **Dynamic bandwidth.** Here the optimizer changed the bandwidth: from 1,000/rad at the
  release down to 160/rad between 140 and 300 s and up to 1,194/rad from 460 s on. The
  approach stayed within 1.1 mm of the one with the fixed bandwidth, and every number of the
  table is the same to the digits shown. The bandwidth therefore matters little for this
  mission even where the optimizer is free to choose it.

`orbexa-figures comparison central RUN... --case central` checks that the four arms have the
same source and inputs and draws them. Its report names the two declared cases of the study
that were not flown with this version.

## Robustness study

Study `nonlinear-envisat-robustness-2026-12-25-v2`, inputs `config/envisat.yaml`,
`config/spacecraft/envisat.json` and `config/robustness-study.json`. The study declares a
reference case and eight cases, all with the adaptive arm and a dynamic bandwidth. Each of
the eight changes one property of the reference case and has its own noise seed.

The study began with commit `0ef8689`. Two cases had completed when the controller changed
on 2026-12-26: each tube now [restarts from the navigation box](sensed-tube.md) after an
update. A third case completed later that day. The change was tried on a saved state of
`heldout-c`, not on a case of this study, but the first results of the reference case and
the slow spin were known.

The study began again from the reference case with commit `910df1e`, so that all nine cases
fly once with one controller. All nine have ended. Seven completed and two failed: the
[camera case](#the-camera-that-lost-the-target) near the arrival and the [fast
spin](#the-fast-spin-that-was-refused-at-the-lock) at the lock. Both completed later, the
first with measurements between the chasers and the second with a longer lock. The three
missions with `0ef8689` and the cases `actuator-error`, `sensor-noise`, `low-drag`,
`high-drag` and `fast-spin` with `910df1e` were continued from their own saved states after
an interruption.

| Case, commit | File | SHA-256 |
|---|---|---|
| `reference`, `0ef8689` | `study-metrics.json` | `35d0e170fe94f8e33899944df0b0acf200863d418bb515c2d30390c741a8cc0e` |
| | `approach/mission_data.json` | `ef1377cd3ff580de5e589539b5b951b43cd1857e98c41404134d81650ded62cb` |
| `slow-spin`, `0ef8689` | `study-metrics.json` | `e4e7d4acf20008c6650be6dd54225b32971c471a630bc6c0b26b3a88a5ec424d` |
| | `approach/mission_data.json` | `5d8bf925926bd6a3c5cf26ebe68b9000bfe010343738a8eb3202fa0ca290b9d1` |
| `fast-spin`, `0ef8689` | `study-metrics.json` | `a48c58e03f75174f5b1b2f01ec404a633acccb1e9bd6d79ba42cbd134084479c` |
| | `approach/mission_data.json` | `5f180bbf32f83cd0210f6f9b94083807a771128d24efd630a4af1962a40b175f` |
| `reference`, `910df1e` | `study-metrics.json` | `961b0de7cd8a6a967f41dafa52d0ec8e875fc7d2aac8c76251c08ec43367f1f3` |
| | `approach/mission_data.json` | `28b1d16117500a469ea48aa41bdc7b733c7c7118e49f5a31d42d19305ccfb893` |
| `dropout`, `910df1e` | `study-metrics.json` | `e99cce9a18660d1dc262ad10cf0e3e31050f5415b2ebd7bb580b5abf51ca7a17` |
| | `approach/mission_data.json` | `ca40171420bcf83134857d8cb9fdeb32f56a53c4370abfffe80f97db10d70865` |
| `actuator-error`, `910df1e` | `study-metrics.json` | `128447df132e57252b946feac55e22fd54703ed3f37f6f9b0edf8ed3c8942bdc` |
| | `approach/mission_data.json` | `21c2b16129a3f10b282dd81ba34440d4a09018450e6e488eac7b3689e26312e7` |
| `sensor-noise`, `910df1e` | `study-metrics.json` | `98b193ef833572c49b178bc7c695cab449872015829d8f8928e0233fa547d9b1` |
| | `approach/mission_data.json` | `2ae1ca1313f916f3d967818da6164184d89ed239d444647b7c7138b1a6b64a83` |
| `low-drag`, `910df1e` | `study-metrics.json` | `99c933592db0c19e49151a5df9a68e156426557b8e92e51b328dddc1d6337878` |
| | `approach/mission_data.json` | `1a5b62a57e6bf5665cce33e1cd4e6dd8e81cb7214a21419abc9bdad227566ee8` |
| `high-drag`, `910df1e` | `study-metrics.json` | `1cb2a3abf1cad181627468ce804f9e79824df8e0a7a2354a920241f2573c73b3` |
| | `approach/mission_data.json` | `f483c92c8372eb4075373d125e91d5085cb8dfe8728c476b2259d3099a5bc90e` |
| `slow-spin`, `910df1e` | `study-metrics.json` | `8f37678836e4b6769351d11a73066d6f29f7ed1e1af0c6771e933e64047579f4` |
| | `approach/mission_data.json` | `044ef32a5b03380b205167f88554d8d195d4a582b0178255731015947eb6bca7` |
| `fast-spin`, `910df1e`, failed | `study-metrics.json` | `b9cf5c759e64342017894c874424d14caefb3d2696e784c4600a950dd7d1a2bb` |
| | `approach/mission_data.json` | `4448d1e14d5e4edd778a403705e3ef4f97a89cebeb80a13d5c87056982f38033` |
| `visibility`, `910df1e`, failed | `study-metrics.json` | `53931466ff3ff35bb50cb6a484ed9d81b3879a05748c50dc4f8a2172df8e723c` |
| | `approach/mission_data.json` | `f5c80f5881a27272222e2db8eeed8b274620ff520ace2dd30b72fec01facebb9` |

| Quantity | `reference`, `0ef8689` | `slow-spin`, `0ef8689` | `fast-spin`, `0ef8689` | `reference`, `910df1e` |
|---|---|---|---|---|
| Spin of the target | 2.4°/s | 1.987°/s | 2.813°/s | 2.4°/s |
| Updates until arrival | 869 | 869 | 877 | 869 |
| Updates that flew the stored plan | 1 | 1 | 10 | 1 |
| Smallest sampled clearance to the target | 0.185 m | 0.199 m | 0.191 m | 0.186 m |
| Smallest sampled spacing | 1.488 m | 1.494 m | 1.477 m | 1.488 m |
| Largest radius of a position tube | 90 mm | 91 mm | 89 mm | 16 mm |
| Largest radius of a sliding tube | 21.8 m/rad | 22.3 m/rad | 21.9 m/rad | 9.8 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.32 to 0.38 kg | 0.39 to 0.51 kg | 0.34 to 0.43 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.51 kg | 4.33 kg | 4.46 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.81 | 0.81 | 0.78 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 612.6 kg of 796.1 kg | 612.8 kg of 794.8 kg | 615.0 kg of 795.6 kg |
| Flight time from release to the end | 17,867 s | 17,809 s | 23,432 s | 17,867 s |

The restart changed the tubes and almost nothing else: the two reference missions have the
same arrival update, and their fuel, clearance and spacing differ by less than 0.1%. The
faster spin cost eight more updates and nine more fallback updates.

The next table has the completed cases of the restarted study. In `dropout` every
measurement is lost with a probability of 5%. In `actuator-error` the thrusters have twice
the gain and alignment error, and the stored plan allows for 1.5 times the acceleration
error. In `sensor-noise` the range and bearing errors are 1.5 times as large. The
controller is given the larger bounds in these two cases, so they do not test errors beyond
the declared ones. In `low-drag` and `high-drag` the target and the chasers have 0.4 and
1.6 times the drag of the reference case. The controller is not told, and both values lie
inside its declared range. In `slow-spin` the target turns with 1.987°/s.

| Quantity, commit `910df1e` | `reference` | `dropout` | `actuator-error` | `sensor-noise` | `low-drag` | `high-drag` | `slow-spin` |
|---|---|---|---|---|---|---|---|
| Updates until arrival | 869 | 869 | 869 | 870 | 869 | 870 | 869 |
| Updates that flew the stored plan | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 3.36 mm/s | 3.49 mm/s | 3.55 mm/s | 3.34 mm/s | 3.28 mm/s | 3.14 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.190 m | 0.191 m | 0.195 m | 0.196 m | 0.186 m | 0.199 m |
| Smallest sampled spacing | 1.488 m | 1.485 m | 1.485 m | 1.481 m | 1.487 m | 1.485 m | 1.494 m |
| Largest radius of a position tube | 16 mm | 16 mm | 16 mm | 19 mm | 18 mm | 17 mm | 15 mm |
| Largest radius of a sliding tube | 9.8 m/rad | 9.7 m/rad | 9.8 m/rad | 10.5 m/rad | 9.8 m/rad | 10.2 m/rad | 9.8 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.34 to 0.43 kg | 0.37 to 0.45 kg | 0.34 to 0.43 kg | 0.34 to 0.43 kg | 0.34 to 0.43 kg | 0.32 to 0.38 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.46 kg | 4.43 kg | 4.46 kg | 4.46 kg | 4.46 kg | 4.51 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.78 | 0.78 | 0.79 | 0.78 | 0.79 | 0.81 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 614.8 kg of 795.7 kg | 614.8 kg of 795.4 kg | 614.9 kg of 795.6 kg | 615.0 kg of 795.6 kg | 615.0 kg of 795.6 kg | 612.6 kg of 796.1 kg |
| Flight time from release to the end | 17,867 s | 17,866 s | 17,863 s | 17,867 s | 17,866 s | 17,867 s | 17,809 s |

Lost measurements changed almost nothing, because every sensor measures 16 times
between two updates. The larger thruster error cost about 0.03 kg more fuel per chaser.
The larger sensor errors widened the position tubes by about a sixth and cost one more update.
The slower spin saved up to 0.05 kg of fuel per chaser.
The two drag cases differ from the reference no more than the other cases do. The whole
declared range of the drag is smaller than the declared thruster bias
([guide](drag-identifiability.md)).
`orbexa-figures cases NAME RUN...` draws these numbers beside their limits.

### The fast spin that was refused at the lock

In the case `fast-spin` the target turns with 2.813°/s instead of 2.4°/s. The approach was
complete after 869 updates, all eight pads touched and bonded, and the contact ended 848.0 s
after the release. The mission then **failed**. The proof of the lock did not show that the
pad of `chaser_2` can carry its load, so the lock did not start.

- The approach kept its limits. The smallest sampled clearance was 0.201 m and the smallest
  spacing 1.480 m. The largest contact speed bound was 3.56 mm/s, and 10 mm/s are allowed.
  Six updates flew the stored plan. The fuel bound was 0.38 to 0.50 kg per chaser, and at
  least 4.39 kg of 10 kg of fallback fuel were left.
- The limit is the moment of a pad, 5 N m. The lock brakes the relative motion within 0.25 s.
  Its proof allows for every relative velocity that the measurements leave possible.
- The earlier mission of this case with commit `0ef8689` was already close to this limit. The
  study metrics did not show the load of the lock. Read afterwards from the lock proofs, the
  largest one was:

| Missions | Largest proved pad load in the lock, of its capacity |
|---|---|
| `reference`, `dropout`, `actuator-error`, `sensor-noise`, `low-drag`, `high-drag` | 0.93 to 0.94 |
| `slow-spin`, both commits | 0.79 |
| `fast-spin`, `0ef8689` | 0.98 |
| `heldout-a`, `heldout-b`, `heldout-c`, adaptive with dynamic bandwidth | 0.85, 0.74, 0.86 |

A lock that is refused is now [tried with twice the duration](finite-contact.md). From the
recorded contact of the failed mission, the lock is proved with 0.5 s and 0.65 of the capacity. With
the recorded contact of the earlier mission the new code gives the same lock as before. The
study metrics and `orbexa-results table` now report the load.

The case was then flown again as a complete mission. It **completed** on 2026-12-28 from
commit `00a1399`, with the same inputs. Its controller is newer than that of the other cases,
and the lock was changed because this case had failed, so this mission is not a held-out one.
The run was continued four times from its own saved states: after the updates 302 and 413, and
twice after the arrival.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `dde21baec193c2b5c6f1a429f57b8b9de2ecec165e8e33023799279db4fca26e` |
| `approach/mission_data.json` | `1eb830bd1cc6fb917af2d1a08775440270e852bb43410b7f4cf279832e1ca60a` |

| Quantity | `fast-spin`, `910df1e`, failed | `fast-spin`, `00a1399` |
|---|---|---|
| Updates until arrival | 869 | 869 |
| Updates that flew the stored plan | 6 | 3 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.56 mm/s | 3.40 mm/s |
| Smallest sampled clearance to the target | 0.201 m | 0.200 m |
| Smallest sampled spacing | 1.480 m | 1.480 m |
| Largest radius of a position tube | 14 mm | 14 mm |
| Proved translation fuel per chaser | 0.38 to 0.50 kg | 0.38 to 0.50 kg |
| Smallest fallback fuel left of 10 kg | 4.39 kg | 4.40 kg |
| Lock of 0.25 s | refused | refused |
| Largest proved pad load in the lock of 0.5 s, of its capacity | not tried | 0.65 |
| Largest pad load while the spin stops, of its capacity | | 0.79 |
| Time in which the spin stops | | 638 s |
| Fuel used in disposal | | 615.3 kg of 795.0 kg |
| Flight time from release to the end | 848 s | 23,491 s |

### The camera that lost the target

In the case `visibility` each chaser has a camera with a half-angle of 0.5 rad (28.6 deg) that
points at the center of the target. The mission **failed** after 867 updates, 834.6 s after
the release and 1 s before the end of the usual approach.

- From 767 s on, four of the eight chasers lost the target one after the other and did not
  see it again. They were 2.2 to 2.5 m from the center of the target. All eight patches were
  then outside the cone, because the cone covers less of the target the closer the chaser is.
- Without measurements, the proved position error of the first of them grew from less than
  1 mm to 29 mm on its widest axis in 66 s.
- The arrival limits could then not be met. No update after 863 had a plan, and the fleet flew
  its stored plan. In the fourth of these updates the position error exceeded the error that
  the stored plan allows for, and the mission stopped without another command.
- Until then the fleet kept its limits. The smallest sampled clearance was 0.189 m and the
  smallest spacing 1.489 m.

The visibility check was repeated along the flown path with other cameras. A half-angle of
35 deg toward the center of the target never loses it. Neither does a camera fixed to the bus
along the docking axis with 18 deg. The central case
[completed with such a camera](#the-same-mission-with-a-declared-camera) of 30 deg.

The other remedy is a measurement between the chasers: a chaser that loses the target
[is located by its peers](nonlinear-navigation.md#a-chaser-that-loses-the-target-is-located-by-its-peers).
Four trials on 2026-12-26 continued the saved state of update 841 of the failed mission, when
the chasers had already lost the target. They used the arrival limits that were corrected on
the same day.

| Trial | Peers measured | Error of the range and of each bearing component | Largest contact speed bound (limit 10 mm/s) | Arrival by the deadline |
|---|---|---|---|---|
| No peers | 0 | | 24.1 mm/s | No |
| Fine sensor | 2 | 1 mm and 0.001 | 3.5 mm/s | Yes |
| Coarse sensor | 1 | 5 mm and 0.005 | 5.4 mm/s | Yes |
| Coarser sensor | 1 | 10 mm and 0.01 | 6.4 mm/s | Yes |

With the fine sensor the bound is close to that of the reference case, 3.4 mm/s. These are trials of
the last 28 updates, not missions.

### The camera mission with measurements between the chasers

The complete mission **completed** on 2026-12-27, in study
`nonlinear-envisat-visibility-2026-12-26-v1` with commit `ffef636`. It repeats the failed case
with the same truth, seed and camera. A chaser that loses the target measures up to two peers
that see it, with errors of up to 5 mm in range and 0.005 in each bearing component. The study
file declared the case after the failure and before this flight, and predicted that it would
complete.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `f89fa354cd00137cad993bc56c5677c2eb6c735179ab2d8fce1082016631efb7` |
| `approach/mission_data.json` | `e7ebb0155c04e4c9f911bdc4d0cc9df55903c986d85c832b6ba8736ac9aa6734` |

The same four chasers lost the target and did not see it again before the arrival. The table
gives the largest proved position error on any axis after each of them lost the target.

| Chaser | Lost the target at | Time without the target in view | Without peers, failed | With peers, completed |
|---|---|---|---|---|
| `chaser_5` | 767.2 s | 68.4 s | 29.3 mm | 3.1 mm |
| `chaser_4` | 784.1 s | 51.5 s | 17.3 mm | 3.0 mm |
| `chaser_8` | 787.0 s | 48.6 s | 12.3 mm | 3.1 mm |
| `chaser_1` | 798.0 s | 37.6 s | 7.3 mm | 2.2 mm |

| Quantity | `reference`, `910df1e` | Camera and peers, `ffef636` |
|---|---|---|
| Updates until arrival | 869 | 869 |
| Updates that flew the stored plan | 1 | 1 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 4.45 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.189 m |
| Smallest sampled spacing | 1.488 m | 1.489 m |
| Largest radius of a position tube | 16 mm | 15 mm |
| Largest radius of a sliding tube | 9.8 m/rad | 10.0 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.34 to 0.43 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.46 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.78 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 615.5 kg of 795.6 kg |
| Flight time from release to the end | 17,867 s | 17,877 s |

The four blind chasers therefore arrived with position errors of 2 to 3 mm, and the mission kept
the margins of the reference case. The four other chasers saw the target all the time. In the
[next mission](#a-mission-without-any-sensor-after-the-release) none does for a while.

### A mission without any sensor after the release

The case `release-outage` **completed** on 2026-12-27, in study
`nonlinear-envisat-outage-2026-12-27-v4` with commit `4afbfd0`. It is the reference case of the
robustness study with the same truth and seed, but no chaser gets any measurement from 5 to
55 s after the release. The fleet is then 300 m from the target, and its chasers are 1.8 m
apart. The study file declared the case before this flight.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `485c9a57caf82a8e8982657c34d8067a0629ddafd4c7ea2a0911275d907d6cf4` |
| `approach/mission_data.json` | `73d6c67ecf5105ec08256f8aba1af5b763c04983969eef96f2ccaeca1315de8b` |

| Time after the release | Largest proved position error on any axis | Spacing of the box centers |
|---|---|---|
| 4.8 s, the last update with measurements | 8 mm | 1.79 m |
| 19.2 s | 72 mm | 2.06 m |
| 38.5 s | 174 mm | 3.22 m |
| 54.8 s, the last update without measurements | 278 mm | 4.92 m |
| 55.8 s | 10 mm | 4.95 m |
| 115.4 s | 5 mm | 1.82 m |

| Quantity | `reference`, `910df1e` | No sensor from 5 to 55 s, `4afbfd0` |
|---|---|---|
| Updates until arrival | 869 | 869 |
| Holds that flew a stored plan | 32 of 27,808 | 1,111 of 27,808 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 3.26 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.188 m |
| Smallest sampled spacing | 1.488 m | 1.494 m |
| Largest radius of a position tube | 16 mm | 321 mm |
| Largest radius of a sliding tube | 9.8 m/rad | 56.1 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.45 to 0.56 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.33 kg |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 615.0 kg of 794.7 kg |
| Flight time from release to the end | 17,867 s | 17,866 s |

During the outage the optimizer flew 42% of the holds and the stored plans the rest, and the
chasers drifted apart. The fleet then closed up again and arrived on time. The next mission
loses its sensors near the target, where there is less room.

### An arrival without any sensor

The case `blind-arrival` of the same study **completed** on 2026-12-27, also from commit
`4afbfd0`. No chaser gets any measurement from 815 s after the release until the arrival at
835.6 s. The stages after the arrival have their own sensors, which worked. The study file
declared the case before this flight, but after a trial of the last updates with a frozen drag
estimate and a fixed bandwidth had arrived.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `96d2b55987f191eceec383ff36331dd1286a369723229c765d67a04c364a6707` |
| `approach/mission_data.json` | `a0277d530fbd047a9302fa5708ebc7fdb86d9ca50a51a630361ec9b8f3d24752` |

| Time after the release | Largest proved position error on any axis |
|---|---|
| 815 s, the last update with measurements | 0.6 mm |
| 821 s | 1.5 mm |
| 827 s | 2.9 mm |
| 833 s | 4.9 mm |
| 835.6 s, the arrival | 6.0 mm |

| Quantity | `reference`, `910df1e` | No sensor from 815 s on, `4afbfd0` |
|---|---|---|
| Updates until arrival | 869 | 869 |
| Holds that flew a stored plan | 32 of 27,808 | 32 of 27,808 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 6.79 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.185 m |
| Smallest sampled spacing | 1.488 m | 1.488 m |
| Largest radius of a position tube | 16 mm | 16 mm |
| Largest radius of a sliding tube | 9.8 m/rad | 9.8 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.34 to 0.43 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.46 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.78 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 612.5 kg of 795.6 kg |
| Flight time from release to the end | 17,867 s | 23,429 s |

The fleet did not retreat, because its stored plans stayed proved without measurements. It
arrived at the planned time with twice the contact speed bound of the reference case. The
later end comes from the disposal. It burned with 328 N instead of 416 N and took 21,967 s
instead of 16,405 s.

### An arrival in the second attempt after a loss of all sensors

The case `late-arrival` of the same study **completed** on 2026-12-28, also from commit
`4afbfd0`. No chaser gets any measurement from 800 to 845 s after the release, so the outage
covers the usual arrival at 835.6 s. The run was continued twice from its own saved states:
after update 646 and, at the arrival, after update 1,001. The study file declared the case
before this flight, but after trials of the last updates.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `ce121b06fb2882bdadc147b6035c6cbd3a2ea882bc2990bd488c37c277564641` |
| `approach/mission_data.json` | `2867e93833c3c3360bd88d63413e62fb7864a4393c7e961f2678c02defcddb52` |

| Time after the release | Largest proved position error on any axis | Largest distance to the center of the target |
|---|---|---|
| 800 s | 0.7 mm | 3.2 m |
| 815 s | 4.0 mm | 3.2 m |
| 831 s | 11 mm | 3.2 m |
| 844 s, the last update without measurements | 30 mm | 4.9 m |
| 845 s | 1.2 mm | 5.0 m |
| 962.6 s, the arrival | 0.6 mm | 3.2 m |

| Quantity | `reference`, `910df1e` | No sensor from 800 to 845 s, `4afbfd0` |
|---|---|---|
| Updates until arrival | 869 | 1,001 |
| Flight time of the approach | 835.6 s | 962.6 s |
| Arrival attempts used | 1 | 2 of 6 allowed |
| Holds that flew a stored plan | 32 of 27,808 | 1,548 of 33,169 |
| Shortest stored plan | 26.4 s | 15.5 s |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 3.01 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.185 m |
| Smallest sampled spacing | 1.488 m | 1.488 m |
| Largest radius of a position tube | 16 mm | 49 mm |
| Proved translation fuel, largest of the chasers | 0.43 kg | 0.54 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 3.58 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.80 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 613.3 kg of 794.8 kg |
| Flight time from release to the end | 17,867 s | 17,744 s |

The optimizer flew on for the first 31 s without measurements. Then the fleet retreated on
its stored plan, up to 5.0 m from the center of the target, and missed its first deadline.
Its sensors came back, it returned and arrived 127 s later than planned, with a smaller
contact speed bound than the reference case.

### A mission with 100 times the range errors

This mission **completed** on 2026-12-27, in study `nonlinear-envisat-range-development` with
commit `2552f40`. It is the reference case of the robustness study with the same truth and
seed. The noise and the constant part of every distance are 100 times as large: up to 50 mm
each instead of 0.5 mm. The part that grows with the distance stays at 20 ppm. Every chaser also measures its two nearest peers, with errors of up
to 1 mm in range and 0.001 in each bearing component, so the
[directions of all chasers together](nonlinear-navigation.md#directions-from-several-chasers-replace-the-distance)
give the distance. This is a development run, not a held-out case: trials of the last updates
[came first](arrival-policy.md#directions-instead-of-distances), and
`config/range-study.json`, the file that the mission read, entered the repository after the
flight.

| File | SHA-256 |
|---|---|
| `study-metrics.json` | `665b0de864be502e05f2deb713bd333b0727df3161643fa4c4a60510efe75253` |
| `approach/mission_data.json` | `9bfe6321238e181b8b60821402ff825a8d568a9df58911c8ce741286eb7e99c7` |

| Quantity | `reference`, `910df1e` | 100 times the range errors, `2552f40` |
|---|---|---|
| Largest proved position error on any axis | 11 mm | 41 mm |
| The same, after 400 updates | 1.7 mm | 30 mm |
| The same, after 700 updates | 0.8 mm | 3.0 mm |
| The same, in the last five updates | 0.8 mm | 1.2 mm |
| Updates until arrival | 869 | 869 |
| Updates that flew the stored plan | 1 | 3 |
| Largest contact speed bound in the arrival (limit 10 mm/s) | 3.38 mm/s | 3.78 mm/s |
| Smallest sampled clearance to the target | 0.186 m | 0.187 m |
| Smallest sampled spacing | 1.488 m | 1.493 m |
| Largest radius of a position tube | 16 mm | 45 mm |
| Largest radius of a sliding tube | 9.8 m/rad | 9.7 m/rad |
| Proved translation fuel per chaser | 0.34 to 0.43 kg | 0.34 to 0.43 kg |
| Smallest fallback fuel left of 10 kg | 4.46 kg | 4.46 kg |
| Largest pad load while the spin stops, of its capacity | 0.78 | 0.78 |
| Fuel used in disposal | 615.0 kg of 795.6 kg | 615.1 kg of 795.6 kg |
| Flight time from release to the end | 17,867 s | 17,868 s |

Far from the target the directions of eight chasers that are 1.8 m apart say little about the
distance, and the position error stays large. It shrinks as the fleet comes near, so the
arrival is almost as exact as with the usual sensor.

## Bounded results

These are limits, and the paper should state them as findings.

- **L9, drag on the approach.** No estimator can guarantee a smaller drag range on the recorded
  approach if the thruster bias may drift every 0.24 s. One admissible record fits the whole
  drag prior for 977.9 s at 2.1 m or more, and the approach lasts 836.6 s and stays beyond
  2.19 m. `orbexa-identifiability` computes this from the declared inputs; no flight record
  is needed. `nonlinear_physical_set_widths.png` shows that the drag ranges of the central
  mission got only 0.000005% narrower.
- **L9, drag after capture.** On the last two disposal coasts, every admissible satellite
  navigation record is proved to leave at most 26% and 31% of the drag prior.
  `orbexa-identifiability --mission-record completion/lifecycle_data.json` computes this from the
  central mission ([method](drag-identifiability.md#certificate-that-drag-is-identified-on-a-coast)).

- **Drift without engines.** If all engines stop during the outage of the
  [satellite mission that leaves first](#the-same-loss-of-all-sensors-when-the-fleet-leaves-first),
  57 s after the sensors failed, no two spacecraft can touch for five orbits. In the
  [central mission](#record-of-the-central-mission) contact is excluded for a whole orbit after a
  stop in the first 96 s. After a later stop it is not excluded while the fleet passes or leaves
  the target, for 27 minutes at most. Two missions flew this: the fleet of the
  [small satellite](#the-same-satellite-when-the-sensors-never-return) and the
  [eight chasers of Envisat](#envisat-when-the-sensors-never-return) stopped their engines by
  themselves and drifted.
- **A last burn before the drift.** If every chaser may make one last burn at the stop, 31 cm/s
  are enough after each of the 43 stops that were checked in the central mission, and 7.7 cm/s
  after each of the 48 of the satellite mission. No two spacecraft can then touch for one orbit
  from the stop on, although many of these stops are beside the turning target. For both items
  `orbexa-passive-safety --last-burn` reads `approach/mission_data.json` and draws
  `engines_off.png` ([method and all results](passive-safety.md)). None of these burns was flown.
  The one of 0.05 cm/s in the [Envisat mission without
  sensors](#envisat-when-the-sensors-never-return) was.
- **L7, planning without delay time.** In the central mission of the
  [first record](#record-of-the-central-mission) every update took longer than the time that
  it covers. If a new plan comes only every 12.5 s, about the time of one update, and begins
  a retreat at once, the stored plan keeps every hold safe, but near the target the fleet
  moves away: from 8.8 m to 15.6 m in 60 updates. This is measured in two trials of one
  mission, not a proved limit, and it assumes that a plan takes no time
  ([timing](mission-readiness.md#identification-and-timing)).
  Record: `rare-command-experiment-2026-12-24.json`, SHA-256
  `490e65b5c96ac589d19e449f0c8ee48af24d86227b69e5724a29e24d6afcad0e`. Plans that are made
  ahead of the motion remove this limit
  ([record](#envisat-with-a-computer-on-each-spacecraft)).

## Audit of the records

From 2026-12-27 to 2026-12-29 every mission that this page names with a record hash was
checked against the repository and against its own files, the failed ones included. The only
exceptions are the lower and the upper case of study v14, whose files no longer exist.

- **Source.** The package files of each mission equal those of the commit that this page
  names.
- **Inputs.** The configuration, spacecraft and study files of each mission are versions that
  the history holds. The study of the
  [mission with a declared camera](#the-same-mission-with-a-declared-camera) is the only
  exception. That section states its one additional option.
- **Files.** The files that remained of a finished mission had the hashes that were noted when
  it ended.
- **Grid.** The twelve arms of the held-out comparison and the four arms of the central case
  are all present, each with status `COMPLETED`, 869 updates and 27,808 holds.
- **Archives.** In every completed mission the number of holds admitted before the motion
  equals the number of holds completed.
- **Hashes.** This page cites 235 hashes. A file or its archived copy was found for 220 of
  them. Nine more belong to proof archives that had been deleted for lack of disk space, and
  the manifests still named them. The other six belong to the
  [lower and upper case](#approaches-of-the-other-cases) of study v14.

## Results without a record hash

The development comparison v6 and the results in the [history](history.md) are not supported by
a record that this page can name. The paper should not use them as evidence for the current
mission.
