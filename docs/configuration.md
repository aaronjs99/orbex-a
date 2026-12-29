# Configure a mission

Envisat is the default target, but the controller is not tied to it. A mission uses
three explicit files: an orbit/controller YAML, a spacecraft JSON, and a study
JSON. Each run writes to a new directory under the gitignored `data/` folder. Module
paths in this guide are relative to `scripts/`, the folder of the `orbexa` package.

```bash
python run.py --config my-orbit.yaml --spacecraft my-spacecraft.json --study my-study.json --case central --adaptation adaptive --bandwidth dynamic
```

## Which file controls what

| Input | Declare |
|---|---|
| Orbit/controller YAML | Fleet count, reference orbit, MPC input limits, chaser separation, target clearance and solver settings. Use `target.shape: composite_spacecraft`. Every input limit must be finite. `orbit.time_periapsis` must be 0, because the reference clock starts at perigee. |
| Spacecraft JSON | Oriented box enclosures for every occupied component, their uncertainties, attachment patches, target mass/inertia and chaser hardware. Include solar arrays and appendages. |
| Study JSON | Deployment, tube gains/bandwidth, horizons, parameter priors, sensing, actuator uncertainty, observation windows, contact/disposal settings, update cap and independently selected physical cases. |

The YAML loader refuses a setting that it does not know and names it. The study loader
does the same for the fields in `options` and `cases`. A misspelled setting in these
places cannot fall back to its default unnoticed. A side in
`mpc.state_bounds` other than `lower` or `upper` is refused too. An older YAML file must
drop these settings, which had no effect on a mission: `seed`, `total_anom`,
`num_update_steps`, `orbit.initial_conditions`, `target.initial_angular_velocity`,
`target.center`, `target.limits`, `target.tolerance`, `target.assignment_strategy` and
the four `mission.rendezvous_*` settings.

A case can hold its own `options`. They are written over the options of the study for that
case only. In a group such as `sensor` the members that the case does not name stay as
they are:

```json
{"case_id": "dropout", "initial_eccentricity": 0.001, "target_sigma_m2_kg": 0.024,
 "chaser_sigma_m2_kg": 0.054, "target_spin_deg_s": 2.4, "seed": 7,
 "options": {"sensor": {"dropout_probability": 0.05}}}
```

`orbexa-figures comparison` accepts only cases without their own options, and it needs all
four arms of every case. `--case CASE` limits it to the cases that were flown. For a sweep
of cases with options use `orbexa-figures cases NAME RUN...`.

The study's `options` replace the corresponding YAML values: the release state, the tube
gains and bandwidth, the docking tolerances, the horizon steps and the terminal
activation distance. This also holds for an option that the study omits: its default in
`NonlinearStudyOptions` (`mission/profile.py`) applies, not the YAML value. The
spacecraft file replaces `target.docking_standoff` and `target.inertia`.

The run records the resolved values, the source, the input files and their hashes before
motion. Changing the model requires new evidence: a result for one target does not
qualify another. When a run ends, it writes `study-metrics.json`. This file also reports how
evenly the chasers [share effort and fuel](fleet-equity.md).

## Spacecraft and fleet

`config/spacecraft/envisat.json` declares only the target: its components, attachment
patches, mass and inertia. With such a file, the chaser hardware comes from the
defaults of `SpacecraftMissionDesign`
(`mission/lifecycle/configuration/design.py`). To declare other chaser hardware, use
the wrapper below. `geometry` is a complete `SpacecraftGeometry` record with the same
structure as `envisat.json`; it is an object, not a file path.

```json
{
  "schema": "orbexa.spacecraft-mission.v1",
  "description": "Identify the target, geometry sources and sizing assumptions",
  "geometry": {},
  "vehicle_design": {
    "chaser": {
      "dry_mass_kg": 30,
      "fuel_kg": 100,
      "body_radius_m": 0.55,
      "gripper_offset_m": 0.8
    },
    "com_standoff_m": 0.85,
    "arm_reach_m": 0.10,
    "translation_force_n": 100,
    "attitude_nozzle_force_n": 3,
    "attitude_moment_arm_m": 0.4,
    "specific_impulse_s": 300,
    "detumbling_gain_nm_s": 2000,
    "pointing_attitude_gain_nm": 500,
    "pointing_rate_gain_nm_s": 8000
  }
}
```

Replace the empty `geometry` with the complete components and patches; an empty
object is refused. The numbers above are the default values of the vehicle fields.
They are not a recommended size for another mission. Target mass and inertia
belong in `geometry.metadata.mass_properties`, as `nominal_mass_kg` and the
positive-definite 3 × 3 `inertia_kg_m2` matrix.

Write `schema` exactly as shown. The loader then requires every field of
`vehicle_design` and refuses any other field there. It refuses a file with a
`geometry` entry whose `schema` is missing or different, and any unknown name in a
component or an attachment patch. A file that holds only the geometry uses the default
chaser hardware. The `design` entry of the run's
`study-manifest.json` shows the chaser hardware that the run used.

Set `num_chasers` in the YAML. The target must declare at least that many valid
patches. `run.py` uses the declared number; the Studio service always runs eight
chasers. The planner checks every declared component and every pair of chasers. The
study uses one hardware design for all chasers. A fleet with different vehicles would
need a design for each chaser.

## Deployment, spin and uncertainty

A duration in rad is an angle of the reference orbit. One controller update covers
`anom_step`, which is 0.001 rad or about 0.96 s in the shipped YAML.

In the short form, the whole fleet starts as one payload cluster.
`options.release_distance_m` is its distance from the target, and
`options.release_pitch_m` is the spacing of the chasers inside it. The approach begins
with the carrier transfer, which moves the cluster close to the target.
`options.carrier_transfer_duration_rad` sets the duration of that transfer without
changing the start geometry. It is 0.18 rad when omitted; the shipped study declares
0.54 rad. The duration selects a reference. It does not relax the nonlinear,
stopping-path, sensing or fuel checks.

The short form puts the cluster on the third axis of the reference frame. For another
carrier position, another release direction, selected patches or different route timing,
supply `options.deployment` with the named fields of `CompositeDeploymentOptions`
(`mission/approach/deployment/component.py`). Its `carrier_center_lvlh_m` is required.
When this object is present, it controls the deployment, and the short-form distance
and pitch are unused. If the short-form duration is also supplied, it must match the
duration in that object. A field that the object omits keeps the value that the short
form has with a pitch of 1.8 m and a duration of 0.18 rad. The speed, acceleration and
tube settings schedule a route. Its feasibility still requires the controller and
admission checks.

After the carrier transfer, each chaser flies to its staging point, `staging_offset_m`
(2 m by default) in front of its patch. Docking starts once every chaser passes the
staging checks. Their tolerances are `staging_position_tolerance_m` and
`staging_velocity_tolerance_m_per_rad` in `options.deployment`, 0.2 m and 15 m/rad when
omitted. In the same group, `return_distance_m` (0.04 m) is the distance from the reference
at which the fleet [returns to it](deployment.md#return-after-a-fallback),
`rejoin_distance_m` (0.1 m) the distance at which its schedule can also change, and
`fallback_tube_radius_m` (0.11 m) sets the room that a moving chaser leaves for the
fallback tubes of its neighbors.

The [fallback plan](fleet-fallback.md) brings every chaser to a stop when no new command
is admitted. Close to the target, the planner first searches with its own stopping
durations of 480 to 1024 holds. `options.near_refuge_extra_holds` can declare longer
ones, for example `[1536, 2048]` as in the shipped study. The values are distinct
increasing integers above 1024. They count base feedback holds of
`anom_step / feedback_substeps`, about 30 ms each in the shipped YAML. The planner
tries them for a departure only after its shorter ones have given no plan. Every extra
candidate still needs its full pose, nonlinear, input, geometry, entry and fuel
proof, and the declared clock must cover its entire stop and final hold. The default
is an empty list, which leaves only the first search.

`options.nominal_body_spin_rad_s` declares the target spin that the controller expects,
as three body-axis components. A case declares the true spin in the same way with
`body_spin_rad_s`. When a vector is omitted, `nominal_spin_deg_s` or
`target_spin_deg_s` gives a spin about the body z axis instead. Every case must still
declare a positive `target_spin_deg_s`, even when it also has a vector.

`initial_target_spin_prior` is a top-level entry of the study JSON. Its
`center_rad_s` and `radius_rad_s` declare a box that contains the initial spin. When it
is omitted, the box is the nominal spin plus or minus 0.002, 0.002 and 0.008 rad/s. The
box must contain the true spin of the selected case and stay within
`options.target_rate_bound_rad_s`.

`NonlinearStudyOptions` (`mission/profile.py`) lists every study option with its
default. These also need an explanation:

- `maximum_updates`: the largest number of approach updates (1200 by default).
  `run.py --steps` can lower it for one run but cannot raise it.
- `planning_period_updates` (1 by default): the optimizer plans in update 1 and then in
  every update after this many. The updates in between fly the stored fallback plan. It
  shows how a mission behaves when commands are rare
  ([timing](mission-readiness.md#identification-and-timing)).
- `planning_ahead_updates` (0 by default): with a positive number, each plan starts this
  many updates after its observations, and the fleet flies the stored plan until then. A
  plan that was not ready in time is dropped, so the result depends on the speed of the
  computer. Other programs on the same computer slow the plans down too. The number must
  be smaller than both horizons below
  ([planning ahead](fleet-fallback.md#planning-ahead-of-the-motion)).
- `rendezvous_horizon_steps` and `docking_horizon_steps`: the number of time points in
  the optimizer's horizon, 8 and 6 by default.
- `terminal_activation_distance_m` (0.25 m by default, 0.02 m in the shipped study): once
  every chaser's nominal center is this close to its docking position, the runner fixes
  the arrival deadline and the terminal constraints apply; see
  [arrival](arrival-policy.md). Before that, the YAML value
  `mission.docking_position_weight_factor` (6 when omitted, 2400 in the shipped YAML) sets how
  fast the fleet closes in. With an earlier, smaller weight the fleet would have needed about
  960 updates from its stations to a distance of 0.25 m. A deadline that began there forced a
  sprint that the optimizer could not hold.
- `arrival_attempts` (1 by default): the number of arrival deadlines that a mission may
  use. A missed deadline ends the mission when none is left
  ([further attempts](arrival-policy.md#further-attempts)).
- `blind_rehearsal_updates` (0 by default): with a positive number, the mission computes
  after every so many updates how long its stored plan is proved if all sensors fail at that
  moment. This changes nothing in the flight
  ([rehearsal](fleet-fallback.md#how-long-a-stored-plan-lasts-without-measurements)).
- `drift_end_orbits` (0 by default): with a positive number, a fleet in which no chaser has a
  measured position any more stops its engines while its drift is proved to stay clear for
  this many orbits. If it is not clear without, every chaser first makes one short
  [last burn](passive-safety.md#a-small-last-burn). That ends the mission. The option needs
  `planning_ahead_updates`
  ([stopping in time](passive-safety.md#stopping-the-engines-in-time)).
- `near_target_radius_m` (30 m by default): the distance from the target's center of
  mass below which the planner uses its near-target methods. The planner raises it for a
  large target or chaser; see [scenario inputs](../config/README.md).
- `controller_parameter_prior`: the intervals of `eccentricity`, the target drag
  constant `alpha` and the chaser drag constant `beta` in the optimizer's nominal model.
- `target_sigma_prior_m2_kg` and `chaser_sigma_prior_m2_kg`: the intervals of the
  physical drag parameter, which is the drag coefficient times the area divided by the
  mass. The true values of the selected case must lie inside them.
- `initial_target_orientation_error`, `target_rate_bound_rad_s` and
  `target_acceleration_bound_rad_s2`: bounds on the target's initial attitude error, its
  spin rate and its angular acceleration. The acceleration bound times the age of the
  last attitude measurement widens the spin interval, and so uses up docking tolerance.
  It is checked against the proved attitude motion at every update, and a bound that is
  too small stops planning. The shipped study declares 0.0005 rad/s². In its three cases the
  proved value was at most 0.00047 rad/s² at the release and about 0.0001 rad/s² near docking.
  The default of 0.005 rad/s² only widened the predicted docking goal, by up to 18 mm of the
  40 mm tolerance.
- The complete `sensor` record. Its `processing_delay_s` (0 by default) is the time that every
  packet waits before its use, so that the command of a hold can be computed meanwhile. With
  a positive value the record of each update says how many commands were late
  ([computing time of every command](mission-readiness.md#computing-time-of-every-command)).
- The command-dependent actuator error bounds
  `actuator_gain_error`, `actuator_axis_error_rad` and `actuator_bias_m_per_rad2`.
- `fallback_actuator_error_m_per_rad2`: the largest input error per axis that every
  fallback plan covers, 300 m/rad² by default. A start is refused when the actuator
  bounds above give more than this at the largest allowed command. A larger value makes
  the fallback tubes wider.
- `thrust_pointing`: when declared, the actuator bound also charges the thrust direction
  error that comes from the attitude of the bus. Its four fields limit the error of the
  measured attitude and rate, the body rate and the angular acceleration. The simulated
  thrust then turns with the simulated bus, and the mission stops when it turns further
  than the charged error. The chaser attitude stage fails when the replayed attitude
  breaks a limit. When omitted, the thrust keeps its commanded direction and only the
  fixed mounting error `actuator_axis_error_rad` is charged. The complete actuator error
  at the largest allowed command must stay below
  `fallback_actuator_error_m_per_rad2`. A study that declares `thrust_pointing` needs a
  larger value of it or a smaller `mpc.input_bounds`. See
  [thrust pointing](nonlinear-navigation.md#thrust-direction-of-a-turning-bus).
- `sensor_visibility`: when declared, a chaser gets no range or bearing measurement
  while too few attachment patches are in its view, and the fleet gets no target pose
  measurement while no chaser sees the target. When omitted, a chaser sees the target
  whenever it is within sensor range. `boresight` centers the field of view on the target
  (`target-center`, the default) or on the chaser's docking axis (`docking-axis`). See
  [sensor visibility](nonlinear-navigation.md#sensor-visibility). With `peer_links` in the
  `sensor` option, a chaser that loses the target
  [is located by its peers](nonlinear-navigation.md#a-chaser-that-loses-the-target-is-located-by-its-peers).
  With `peer_links_in_view` the chasers that see the target measure their peers too, and
  their [directions replace the distance](nonlinear-navigation.md#directions-from-several-chasers-replace-the-distance).
  `hidden_target_s` in the `sensor` option hides the target from single chasers at declared
  times (s), as if their sensors had failed. For example, `{"chaser_2": [[5, 55]]}` does so
  for one chaser from 5 to 55 s. `dropout_bursts_s` stops every measurement of the fleet.
- `initial_orbit_conditioning`: whether the first satellite-navigation (GNSS)
  measurements narrow the eccentricity interval. `enabled` does this in every arm and
  `disabled` in none. The default `legacy` does it only in adaptive arms. The shipped
  study uses `enabled`.
- `membership_policy`: how an adaptive arm tests drag candidates against the
  observations. The default `independent-holds-v1` allows a new actuator error in every
  hold. `linked-affine-window-v1`, which the shipped study uses, assumes one fixed error
  law per chaser and tests its last `membership_window_holds` (8) holds together. For
  each candidate and chaser it may split the set of possible errors into at most
  `membership_max_nuisance_cells` (2) parts. For each candidate it computes at most
  `membership_max_flow_evaluations_per_candidate` (256) motion bounds. A candidate that
  these limits leave undecided is kept. In the recorded central approach the 43 tests excluded
  nothing, as the [identifiability bound](drag-identifiability.md) predicts, and an update with
  a test took about 0.8 s longer in the median. The tests stay, because they can also refute
  the declared model.
- `near_feedback_subdivisions`: a positive integer that divides the base feedback hold
  near the target, 1 by default and 4 in the shipped study. The executor obeys the
  shorter certified hold. This is a faster control rate, not interpolation between
  recorded points.
- `planning_workers`: how many chasers are planned at the same time, from 1 to 8 (8 by
  default). With one worker, each chaser sees the new plans of the chasers before it.
  With more, all chasers see the plans of the last update. The step from one worker to
  more can therefore change the result, not only the speed.
- `fallback_fuel_reserve_kg` (10 kg by default): the fuel per chaser that one fallback
  plan may use. It cannot exceed the chaser's tank.

## Contact, detumbling and disposal

Use `options.completion` in the study JSON to change the settings of the later stages
without changing spacecraft hardware. A missing field keeps the default of its stage.
An unknown field or an invalid value is refused before any motion. The run directory
then keeps the refusal as its result, so start the corrected study in a new directory.

```json
{
  "contact": {
    "handoff_rule": "load_bounded_finite_lock",
    "max_duration_s": 60,
    "max_step_s": 0.005,
    "lock_duration_s": 0.25,
    "max_lock_duration_s": 1
  },
  "detumbling": {
    "rate_tolerance_rad_s": 0.00001,
    "dwell_s": 30,
    "max_duration_s": 1200,
    "control_step_s": 1
  },
  "deorbit": {
    "target_perigee_altitude_m": 80000,
    "entry_interface_altitude_m": 120000,
    "control_step_s": 2,
    "coast_sample_step_s": 30,
    "max_burn_s": 21600,
    "burn_window_half_angle_rad": 0.8,
    "max_coast_orbits": 2
  }
}
```

The names above are fields of the stage dataclasses `FiniteContactOptions`,
`DetumblingOptions` and `DeorbitOptions`. Hardware force, moment arm and specific
impulse remain in `vehicle_design`; the contact settings cannot override them.

`contact.max_step_s` is the longest time that one contact command is held. It
therefore sets the rate of the contact controller: 0.005 s gives 200 commands per
second. The program divides each hold further for the numerical integration and for the
interval proof. This division does not change the control rate. A longer allowed stage
duration is a budget, never evidence that the stage passed its checks.

Setup also refuses settings with which detumbling or a disposal burn can never
complete. Leave `deorbit.burn_force_n` out, because the throttle planner selects
the burn force. Keep `detumbling.control_step_s` and `deorbit.control_step_s` at
or below 12.8 s, the longest hold whose attachment loads can be proved.

An optional `sensing` object declares the sensors that observe the captured assembly in
detumbling and disposal. Its fields are those of `AssemblySensorBounds`: the largest
rate, attitude, position and velocity errors, and `outages_s`. Each outage is a pair of
start and end times in seconds after the first observation of the assembly. During an
outage no chaser delivers a measurement:

```json
{"sensing": {"outages_s": [[20, 30], [300, 420]]}}
```

Without this object each stage uses the default error bounds and has no outage.
[Attached flight](attached-flight.md) explains what the controller uses in an outage.

Disposal ends when the assembly passes the entry-interface altitude on its way down.
It does not establish atmospheric breakup, demise or a safe ground footprint. A
different target also needs valid patches, mass/inertia and load capacities; selecting
another mesh cannot qualify the new mission.

The environment model has Earth's central gravity, the oblateness term J2 about Earth's
inclined axis, and a declared exponential atmosphere that rotates with Earth. Other
orbit and target properties can be declared. This does not add other celestial bodies,
flexible appendages or contact effects outside the model. A solid-component envelope is
not a flexible-body model.

## Current evidence

Two synthetic spacecraft completed missions from the release to the 120 km entry interface:
a 1,340 kg satellite with two chasers and a 2,810 kg upper stage with three. The claims
record the missions of the [satellite](claims.md#mission-of-another-spacecraft) and of the
[upper stage](claims.md#mission-of-an-upper-stage). `config/observer-study.json` is the study
of the satellite in which the simulated thrust turns with the simulated buses. To fly it:

```bash
python run.py --config config/observer.yaml --spacecraft config/spacecraft/observer.json --study config/observer-study.json --case central --adaptation adaptive --bandwidth dynamic
```

To fly the upper stage:

```bash
python run.py --config config/stage.yaml --spacecraft config/spacecraft/stage.json --study config/stage-study.json --case central --adaptation adaptive --bandwidth dynamic
```

These properties of a declaration mattered:

- Patches in one row need enough distance. At 1.8 m the fallback search often found no
  route that keeps the neighbors apart, and the approach stalled. The routes now leave
  more room there, and the fleet returns to its reference after a fallback
  ([guide](deployment.md#return-after-a-fallback)). With both changes the upper stage
  also arrived at 1.8 m, after 728 updates. The shipped declaration uses 2.4 m.
- The input limits must leave room for the feedback of a fallback plan. Each tracking law
  keeps a part of the limit for sensing, sampling and actuator errors, and the reference
  can use only the rest. For the satellite, in m/rad² and with an actuator allowance of
  300, this rest is:

  | Input limit | Far laws | Narrow near laws | Closest law |
  |---|---|---|---|
  | 100,000 | 64,400 to 66,800 | 44,750 to 57,750 | 27,450 |
  | 80,000 | 44,400 to 46,800 | 24,750 to 37,750 | 7,450 |
  | 64,000 | 28,400 to 30,800 | 8,750 to 21,750 | none |

  At 64,000 the satellite had no fallback route from 24 m on. At 100,000 it completed its
  mission.
- The spin limit after capture (`rate_tolerance_rad_s`) must be one that the gyros can
  prove. Two gyros with an error of 1e-5 rad/s each did not prove a limit of 1e-5.
- The pointing gains must ask for a torque that the pads can carry. With a gain of
  38 N m/rad, the first turn of the upper stage asked for 80 N m. The load limits cut this
  to about 2 N m, and the turn overshot until the spin itself overloaded the pads. With
  1.6 N m/rad and 290 N m s/rad, the same turn settled.
- The upper stage locked with a `lock_duration_s` of 0.5 s. With 0.25 s, the load
  check of the lock refused one pad. A refused lock is now
  [tried with twice the duration](finite-contact.md), up to `max_lock_duration_s`.
- `max_burn_s` must cover the coasts between the burns. The upper stage needs about 10 h.

See [mission readiness](mission-readiness.md).
