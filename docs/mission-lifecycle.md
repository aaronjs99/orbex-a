# Physical mission lifecycle

## Current nonlinear handoff

The ordinary [sensed nonlinear mission](nonlinear-mission.md) continues through
`complete_nonlinear_mission`. It requires a successful saved approach, timely
whole-set terminal entry, consecutive accepted terminal dwell and the complete
source-bound admitted-hold journal. An incomplete prefix or failed terminal gate
cannot authorize attachment. The adapter supplies the literal executed endpoint,
original reference clock, remaining tanks and declared design to
[finite compliant capture](finite-contact.md).

Some terms recur below. A hold is one control interval with a constant command.
The hold journal has one full record for each executed hold. Source-bound means
that every journal record must match, by digest, the compact record saved with
the approach. An enclosure is a set that contains every state allowed by the
declared model and its error bounds. A whole-set check covers that complete set,
not only the simulated state. Dwell is the time, or the number of updates, for
which a condition must hold without a break.

The target and all eight buses move through finite deployment, compliant
contact, adhesion and a finite load-bounded lock before rigid assembly. Actual
poses continue into external thruster detumbling, finite burn and coast. A
failed stage stops continuation; successful delivery requires the actual
descending entry-interface event. These are representative numerical spacecraft
and pad models, not measured Envisat material properties, a flight-qualified
gripper or a disposal approval.

The nonlinear adapter keeps the same force law through contact and assembly:
central gravity, the J2 term for the Earth's oblateness and vector drag in a
co-rotating atmosphere. It also keeps the original inclined physical axes. It
supplies acceleration beyond central gravity through the environment callback;
configured gravity-gradient torque remains separate. A direct lifecycle without
that callback uses its declared central-gravity baseline.

## Interfaces and state conventions

`CaptureModel`, `DetumblingSimulator`, and `DeorbitSimulator` are independently
injectable stages. `MissionLifecycle` composes them, stops on failure, and keeps
the stage results. `MissionLifecycleStore` writes `lifecycle_data.json` with
schema `orbexa.physical-mission-lifecycle.v2`. No module selects an input path,
output path, observed spacecraft identity, or mission dataset.

`CompleteMissionRunner` adds upstream free-bus attitude control and translation
propellant accounting. It accepts an injected physical approach runner or a
saved successful approach. `CompleteMissionStore` reserves a new output directory
and records completed stages atomically. The lifecycle file and the mission summary name
the saved approach by its path and SHA-256. Files of version 1 repeat the whole approach
and every assembly state; the figure command reads both versions. Expected stage
exceptions and ordinary rejected outcomes retain the last completed physical state and its
history.

Positions and translational velocities during contact and after attachment use
meters and meters per second in the retained fixed physical Earth-centered
inertial (ECI) basis. The nonlinear model declares its J2 and atmosphere
rotation axes in that basis; they need not be global `z`. Approach relative
states use the commanded reference-orbit frame. The scalar-last quaternion maps
each body basis, or the post-lock assembly basis, to physical ECI. Angular
velocity is the inertial body angular velocity, expressed in body components, in
rad/s. Euler/anomaly derivatives are never treated as physical spin.

Let `q` denote the recorded unwrapped anomaly, `ν` its physical rate in rad/s,
`C` the rotation from the local-vertical, local-horizontal (LVLH) frame to ECI,
`x` the recorded relative position, and `x'` its recorded anomaly derivative.
Let `r_t` and `v_t` denote the target's physical position and velocity. Let `k`
be the positive orbit-normal unit vector. The nonlinear adapter uses the actual
saved target Cartesian state and original commanded reference clock:

$$
r_c=r_t+Cx,\qquad v_c=v_t+C\nu(x'+k\times x).
$$

The frame-rate term is required even for a stationary reference-frame point.
No analytical target ephemeris is substituted for the actual nonlinear state.
For analytical reproduction only, the fixed ECI basis is chosen coincident with
the initial LVLH basis. Its elliptical model uses `x` opposite the transverse
direction and `y` radially outward. With orbital radius `r(q)` and its anomaly
derivative `r'(q)`, that analytical adapter uses

$$
r_t=C(0,r,0)^T,\qquad v_t=C\nu(-r,r',0)^T.
$$

This radial-axis convention also defines the direction used for the physical
target's gravity-gradient torque.

The recorded target kinematics must cover every approach sample. For an
analytical record, the target inertia, the clock parameters, the final anomaly
rate and the final rotation frames must also agree with the capture model and the
approach orbit. For a nonlinear record, the physical model and the reference
clock must be the saved ones. The final recorded quaternion and body rate then
start the capture stage. The body rate is used as recorded, without a cross-check.

Both torque-free and gravity-gradient rigid target records are supported.
Prescribed Euler motion requires independently supplied `CaptureTruth`; it cannot
silently become a physical torque-free target. Assembly gravity-gradient torque
inherits the physical approach setting unless explicitly configured otherwise.

## Representative geometry and mass

The Envisat design uses the 7827.867 kg target mass and full inertia tensor in
[the source-qualified geometry declaration](envisat.md). Bus, solar wing and
appendages remain separate occupied components throughout approach and capture.

Each chaser starts with 30 kg dry mass and 100 kg propellant. Its 0.55 m
spherical envelope uses the specific inertia `0.4 R² I`, giving an initial
wet inertia of `diag(15.73, 15.73, 15.73)` kg m². Fuel distribution is
approximated as proportional to the dry mass distribution. The complete runner
subtracts conservative translational consumption and modeled attitude-nozzle
consumption before capture; capture receives the remaining tanks.

The tracked point is the actual chaser center of mass (COM). The 0.85 m COM
standoff and 0.8 m inward gripper offset leave a nominal 50 mm tip gap. The
declared 100 mm closure reach must cover the admitted position and orientation
errors as well as that gap. No free-flight COM is placed inside the hull.

### Held-command propellant bound

The nonlinear `NonlinearTranslationAccountant` binds the approach to every
completed hold in its source-bound proof archive, verifies exact clock coverage
and actual endpoint alignment, and rebuilds conservative fuel from applied-input
boxes. It does not infer inputs from outer means or use the journal of the
analytical Carter–Humi model. See
[the continuation contract](finite-contact.md#nonlinear-mission-continuation).

For hold $j$, let $U_{ij}$ bound the absolute anomaly-acceleration command in
component $i$ (m/rad²), let $\bar\nu_j$ bound the anomaly rate (rad/s), and
let $\bar\Delta t_j$ bound its physical duration (s). The initial wet mass $m_0$
bounds later mass. The sum of absolute body-nozzle forces $F_{1j}$ is bounded
for any proper attitude by

$$
F_{1j}\le m_0\bar\nu_j^2\sqrt{3\sum_i U_{ij}^2},\qquad
\Delta m\le\frac{\sum_j F_{1j}\bar\Delta t_j}{g_0 I_{sp}}.
$$

Here $g_0$ is standard gravity and $I_{sp}$ is specific impulse. Square roots
and sums are rounded outward; applied-input means are insufficient for this
bound. The installed-force and fuel gates remain binding. The attitude replay runs
at the initial wet mass and at the mass left after this debit.
Without a journal accountant, `CompleteMissionRunner` uses one global allowance:
the force $3m_0\bar\nu^2U$ over the whole approach. Here $U$ is
`CompleteMissionOptions.input_component_bound` and $\bar\nu$ bounds the anomaly
rate of the whole approach. Both methods give conservative fuel debits under the
recorded actuation assumptions, not measurements of consumption.

## Attachment gates and conservation

The target is **unprepared**. Assigned surface points are planning coordinates,
not docking ports or hardware mounted on the target. The default interface uses
representative chaser-carried compliant adhesive pads, with finite positioner
reach, speed, acceleration, force and power. All nine bodies respond to contact
wrenches. Unilateral compression, closing damping and friction precede adhesion;
adhesion begins only after actual touch, preload and dwell. With the default
handoff rule, the finite lock can start once every bond has stayed fully engaged
for the declared dwell of 2 s. The optional `settled_passive` rule also requires
small relative speed, spin and residual energy throughout that dwell. The full
parameter and observation contracts are in
[finite compliant capture](finite-contact.md).

Capture requires the approach's consecutive terminal dwell, successful mission
completion, recorded tube containment, physical safety, and docking phase. It
checks the **current** nominal center and componentwise position/sliding tube,
not a maximum radius from a future prediction horizon. The actual state must
belong to that tube. The entire current position tube must fit the known
surface-anchor latch reach, stay outside the surface, and leave finite bus and
pairwise bus clearance. The physical closing-speed bound includes the anomaly
clock, rotating LVLH basis, tube velocity bound, and target spin. It also
reserves the admitted spin error times the gripper offset.

Direct `CaptureOptions` admission defaults are 0.001 m/s relative speed,
0.01 rad orientation error and 0.0001 rad/s spin error. The nonlinear adapter
explicitly uses 0.01 m/s, 0.01 rad and 0.001 rad/s, with the declared 40 mm
whole-position terminal profile. These are precontact admission limits. The
tighter limits of 0.0001 m/s, 0.00001 rad/s and 0.0001 J residual energy apply
only when `FiniteContactOptions.handoff_rule` is `settled_passive`. The default
`load_bounded_finite_lock` rule does not test them. After either rule, the finite
lock brakes the relative motion that remains.

The approach controls translation; the separate
[chaser attitude controller](chaser-attitude.md) records actual bounded nozzle
couples, quaternion/spin evolution and fuel. The complete runner requires that
controller's successful final attitudes and rates. The nonlinear adapter uses causal
past navigation observations for
the separate attitude replay and declared biased contact observations. Actual
physical states determine its final gates.

Finite contact records external impulse/work, propellant flux, positioner work,
bond-engagement work, spring energy and dissipation. Linear/angular momentum and
energy/work balance gates must pass. The finite lock then brakes the remaining
relative translation and rotation to zero over its declared duration, 0.25 s by
default. Force, moment, power, acceleration, travel and geometry limits apply
during this motion. The actual component positions and orientations at its end
define the assembly. The bodies have no relative velocity at that point, so the
change to one rigid body applies no impulse. The stored pad energy is not
removed; it stays in a separate ledger. No body is placed at a nominal patch.

Interval enclosures of the declared model must pass before each contact step,
before the lock starts and before each attached hold of a finite-contact
assembly. The sampled contact guards are additional numerical checks. So are the
load audits of the recorded detumbling, burn and coast states. These audits
compute the loads on every pad from the actual nozzle forces, the environment and
the motion of each body, and compare them with the same bond capacities. A failed
check also stops the mission. None of these results qualifies a real structure or
adhesive.

### Mass properties of the assembly

Let `m_i`, `p_i`, `v_i`, `J_i`, and `ω_i` denote the component wet mass, centroid,
velocity, centroidal inertia in common body axes, and inertial spin. Let `M`
be total mass, `c` the combined COM, `V` its momentum velocity, and `d_i=p_i-c`
the component lever arm. All positions in the following expressions share
one inertial or body basis as appropriate. The mass, COM, momentum velocity,
composite inertia and angular momentum about the combined COM are:

$$
M=\sum_i m_i,\quad c=M^{-1}\sum_i m_ip_i,\quad
V=M^{-1}\sum_i m_iv_i,
$$

$$
J=\sum_i\left[J_i+m_i(\|d_i\|^2I-d_id_i^T)\right],\qquad
H=\sum_i\left[J_i\omega_i+d_i\times m_i(v_i-V)\right].
$$

All intrinsic spin momenta, including the chasers', and all lever arms are
retained.

Whole-tube bus and pair gates are centered on the **recorded nominal COM**,
using the current component radii; actual-vehicle gates are checked separately.
Centering those boxes on an outward-displaced actual state could incorrectly
admit an inward unsafe corner.

## External torque, force allocation, and fuel

`ThrusterSystem` represents signed, bounded channels as opposed nozzle pairs.
Each fueled chaser carries three translation channels and three two-nozzle
torque couples. Their directions follow that chaser's actual mounting frame.
`ThrusterSystem.for_assembly` defaults to 10 N per translation channel, 0.2 N per
torque nozzle and a 0.1 m couple lever arm. The vehicle design can declare other
values; the default Envisat design uses 100 N, 3 N and 0.4 m. These are
**per-channel** limits, not a guaranteed total bus force or a sourced hardware
design. Default specific impulse is 300 s. Continuous throttling, available
pressure, clear exhaust, and sufficient electrical/thermal support are
assumptions.

Let `f_j` be a signed nozzle force, `a_j` its fixed unit direction, `b_j` its
position relative to the current COM, `Isp_j` its specific impulse, and `g₀`
the standard acceleration 9.80665 m/s². The allocator solves bounded weighted
least squares for the requested force and torque, then propagates the
**applied** wrench and absolute nozzle mass flow:

$$
F=\sum_j a_jf_j,\qquad \tau=\sum_j b_j\times a_jf_j,\qquad
\dot m_{\mathrm{fuel},j}=-\frac{|f_j|}{Isp_jg_0}.
$$

Allocation residuals, saturation, rank, tank depletion, and failures are
recorded. Commands are uniformly reduced before a hold can consume unavailable
fuel.

A finite-contact assembly adds two load checks before any motion. The first check
computes the pad loads at the current state, including environmental and inertial
loads. It scales all commands down together until every load is within 0.98 of
its declared capacity. The second check proves with interval enclosures that the
loads stay within this reserve throughout the hold. It tries the scaled commands
at the factors 1, 0.75, 0.5, 0.25, 0.125 and 0, in this order, and uses the first
one that passes. The step is refused if the loads at zero command already exceed
the reserve, or if no factor passes. The declared force and moment capacities stay
unchanged. The load audits of each applied endpoint and of the recorded history
must also pass.

A custom actuator layout can be injected; a missing torque axis or
insufficient wrench rank fails explicitly. Reaction wheels are not treated as
an external angular-momentum sink.

Let `Q=(u,s)` denote the vector and scalar quaternion parts, `ω` the body rate,
and `τ_g` the optional gravity-gradient torque. With `τ_env` denoting the
aggregate extra environmental torque about the current assembly COM, including
intrinsic component torques and the moments of their additional forces, the
integrated rigid equations during each frozen-mass substep are:

$$
\dot Q=\tfrac12(s\omega+u\times\omega,-u\cdot\omega),\qquad
J\dot\omega=\tau+\tau_g+\tau_{\mathrm{env}}-\omega\times J\omega.
$$

Fuel depletion uses symmetric splits around each fourth-order Runge–Kutta (RK4)
substep, recomputing mass, COM, parallel-axis inertia, and force lever arms.
Removed fuel carries the local co-rotation angular momentum. The structure stays
fixed while its COM coordinate changes. This finite-step variable-mass
approximation omits tank flow, slosh and plume coupling; it is not a full
open-system multibody model. The angular audit separately records external
torque impulse and the co-rotating mass-removal contribution, rather than
silently resetting spin or claiming remaining-body angular momentum is conserved
while fuel leaves.

`RateDampingPolicy` requests dissipative external torque `-Kω`. Its optional
`compensate_gravity_gradient` flag subtracts the known modeled gravity-gradient
torque. Composite-spacecraft completion enables this flag for both detumbling
and `ThrustPointingPolicy`. `AttachedAssembly.gravity_gradient_torque_body`
and the integrator share the same full-inertia expression, evaluated with the
current fuel-dependent mass properties. Both policies leave the flag off by
default. The saved policy parameters show which case a run used.

Let `e_r^B` denote the unit radial direction expressed in the assembly body,
`r` its orbital radius, `μ` the central gravitational parameter, `J` the
current inertia, `K>0` the rate damping gain and `T` rotational kinetic energy.
The compensated request and the ideal continuously evaluated, frozen-mass
energy identity are

$$
\tau_g=\frac{3\mu}{r^3}\,e_r^B\times(Je_r^B),\qquad
\tau_c=-K\omega-\tau_g,\qquad
\dot T=-K\|\omega\|^2+\omega^T\tau_{\mathrm{env}}.
$$

With zero aggregate extra environmental torque this reduces to
`T_dot = -K ||omega||²`. Zero intrinsic component torques alone are insufficient:
nonuniform environmental forces can still produce a moment about the assembly COM.
Pure rate damping leaves `τ_g` as a persistent forcing term; near zero spin,
the scale `||τ_g||/K` can exceed the rate gate. Increasing the duration alone
does not remove this mechanism. Compensation assumes the declared orbit,
attitude and current mass properties are known. Allocation limits and the
actual held wrench remain authoritative; no continuous-feedback identity is
substituted for their numerical records. Within a hold the gravity-gradient
torque continues to evolve in the dynamics, while the commanded compensation
is held from the control endpoint. Fuel splitting and its co-rotation flux
remain unchanged and are audited separately.

The default completion gate is a rate norm at or below `1e-5 rad/s` for 30 s,
within 1200 s. A control step counts toward this dwell only when the rate is
within the limit at its start and at its end. When the assembly carries an
enclosure, as after every finite capture, the whole set of possible rates during
the step must also stay within the limit. A step that does not count resets the
dwell to zero. Without an enclosure, as in a direct call with one state, only the
step endpoints are checked, which is not a continuous-time proof. Both orbital
translation and quaternion attitude continue through this phase.

## Finite-burn deorbit and terminal event

The deorbit stage computes osculating orbital elements from the position and
velocity of the assembly COM. These elements describe the two-body orbit that
fits one position and velocity. The saved records use the actual state. For an
assembly with an enclosure, the apoapsis plan, the pointing and the burn cutoff
use an estimated state instead. It is the center of the enclosure after the
measurements of the chaser-carried sensors have narrowed it. Let `r` and `v`
denote the position and velocity, `μ` Earth's gravitational parameter, `ε`
specific energy, `h` specific angular momentum, `e` the eccentricity magnitude,
`p` the semilatus rectum, and `r_p` the perigee radius:

$$
\epsilon=\tfrac12v^Tv-\mu/\|r\|,\quad h=r\times v,\quad
e=\left\|\frac{v\times h}{\mu}-\frac{r}{\|r\|}\right\|,\quad
p=\|h\|^2/\mu,\quad r_p=p/(1+e).
$$

An apoapsis vis-viva calculation supplies an impulsive reference and an ideal
fuel lower bound for the planned strategy. It is not the simulated maneuver. If
the tanks hold less than this lower bound, the stage refuses the maneuver. The
stage coasts toward the next apoapsis and starts bounded quaternion pointing
control 600 s in advance by default. It keeps one fixed assembly-body axis near
the retrograde tangential direction. This axis is `thrust_axis_body` of the
pointing policy, `+x` by default, unless a planner selects another one. Thrust
does not start before the planned apoapsis time. It acts only while the pointing
error is at most 0.02 rad and the pointing rate error at most 0.0005 rad/s, both
by default. An optional `burn_window_half_angle_rad` also limits thrust to an arc
around apoapsis; it is off by default. The limit ends when the perigee falls below the
entry interface. From then on the assembly enters before it reaches another apoapsis,
so the burn continues until it is complete. The Cartesian state, variable mass,
attitude, force allocation, fuel, and actual perigee are integrated through the
finite burn. No impulsive orbital velocity reset is used.

The Envisat study uses an arc of 0.8 rad on each side of apoapsis and a `max_burn_s`
of 21600 s, which includes the unpowered arcs. The locked assembly weighs about
8.8 t and gets about 440 N of thrust. One continuous burn would last more than
4800 s and would push for much of that time far from apoapsis. From the state after
detumbling, the planner predicts that such a burn meets the 10% fuel reserve before
it reaches the target perigee, so it refuses the maneuver. With the arc, a numerical
flight from the same state needed three passes and 611 kg of the 772 kg on board,
and reached the entry interface after 4.6 h. That flight had no interval enclosure
and no attachment-load proof.

`DeorbitOptions` declares the other limits of the stage. The stage refuses a start
with a body rate above `max_initial_rate_rad_s`, 0.00005 rad/s by default. During
pointing and burn it fails when the body rate exceeds `max_body_rate_rad_s`,
0.1 rad/s by default. With an enclosure, both limits apply to the whole set of
possible rates, and the second limit must hold throughout every step, also in the
coasts. The stage also fails when the burn has not started within
`max_alignment_s` (1800 s) after the planned apoapsis, when it has not ended within
`max_burn_s` (7200 s) after its start, or when the coast to the interface takes
longer than `max_coast_orbits` (two orbital periods).

The optional `max_slew_rate_rad_s` limits the rate of the turn to the burn attitude. It
caps the attitude term of the pointing law at the damping term of that rate, so a long
turn stops to accelerate there. The proved load of a hold grows with about the square of
the body rate, because the measured rate has an error in proportion to the rate. Without a
limit, three development missions of the small satellite stopped here on 2026-12-26: the
turn of 1.4 rad reached 0.068 rad/s, and the bound on the pad load then exceeded the
capacity even without thrust, although the computed load was 12% of it. A turn that is
already so fast cannot be braked with a proof, so the limit must act before. With a limit of
0.03 rad/s, the [next mission](claims.md#the-same-satellite-with-every-plan-and-command-in-time)
completed; its turn reached 0.0293 rad/s.

Composite completion injects `AxialBurnPlanner`: the force direction is selected
from the installed nozzle directions and body axes using the actual assembly
mass center. A large projection of nozzle force onto an axis does not establish
that the same force and required torque can be delivered together. In particular,
chasers attached to one face can create a large force lever when thrusting
parallel to that face.

Let `W` denote the six-row installed force/torque matrix about the current COM,
`u` signed nozzle commands, `u_max` their installed limits, `d` a candidate unit
body direction and `s` the scalar axial force. The capacity problem is the
linear program (LP)

$$
\max s\quad\text{subject to}\quad
Wu=(sd,0),\qquad |u|\le u_{\max},\qquad s\ge0.
$$

The planner first requests 0.65 of this coupled capacity (`command_fraction`).
It passes the request through the operational allocator for one control hold. If
the allocator cannot deliver that wrench within the residual tolerance, the
planner repeats the test at the smaller multiples in `force_backoff_scales`,
from 0.95 down to 0.125. A second LP then minimizes total modeled fuel flow at
the accepted request, with all six wrench equalities and the same channel
bounds. Among the accepted directions, the planner selects the one with the
lowest allocator fuel flow per newton. The saved plan retains
capacity/minimum-flow witnesses, operational allocation, owner fuel rates and
residuals. These are numerical planning calculations, not interval proofs or
guarantees of future fuel balance. Pointing maps the selected
**fixed body axis** to the moving retrograde direction, and the same axis
defines the requested burn force. Bounded attitude motion, actual allocation,
changing tanks/inertia, pointing/rate gates and orbital events remain
authoritative at every hold.

`FiniteBurnThrottlePlanner` then compares 0.65, 0.8, 0.9 and 0.95 of the accepted
request. With the defaults, the largest of these forces is at most 0.6175 of the
coupled capacity. A Cartesian two-body preview starts at the predicted
osculating apoapsis, applies retrograde **transverse** thrust, decreases total
mass and uses the operational allocator's static owner-specific fuel rates.
Each preview stops at the first aimed perigee, descending entry, burn-duration
cap or owner fuel reserve. The declared reserve is 10% of the fuel that each
owner holds at planning. Selection minimizes predicted fuel among candidates
reaching the aimed perigee, and saves every candidate including refused previews.
If no candidate reaches it, no burn is authorized. The preview does not
change nozzle ratings, installed tanks, the burn-duration cap, pointing gates or
final orbital events.

This forecast includes finite-burn timing that an impulsive rocket-equation
allowance omits. Its static allocation and omitted attitude/inertia evolution
remain approximations; the 10% reserve is a planning margin, not a bound on
their errors. The predicted apoapsis is never assigned to the actual spacecraft.
The actual orbital state, bounded attitude maneuver, changing mass/inertia,
allocator and tanks are propagated independently. Only this propagation decides
the perigee result and the descending-interface event.

The oblateness of Earth moves the osculating perigee by several kilometers along
one orbit. The perigee at the end of the burn is therefore not the perigee with
which the assembly enters. Once the osculating perigee is below the interface, the
stage predicts, for every hold with thrust, a flight without further thrust from the
controller's state to the interface (`EntryPerigee`). The burn stops when the
perigee at that crossing falls to the aimed altitude. The stop time inside a hold is
a root of this prediction. For an assembly with an enclosure, the controller's state
is the estimated state, so the actual perigee can differ from the prediction. The
aim is therefore `perigee_margin_m` below `target_perigee_altitude_m`: 500 m below
80 km by default. If fuel is exhausted after an entry-intersecting orbit has
already been reached, the model can coast to the interface and separately report
`target_perigee_achieved=False`. Otherwise it reports fuel failure.

Successful completion requires a descending crossing of the configured 120 km
entry interface. Merely lowering altitude or perigee is not completion. The
crossing is established in one of two ways:

- **State with an enclosure**, as after every finite capture. Consecutive holds
  without propellant flow, normally those of the final coast, must bracket the
  crossing for the whole set of possible states: one enclosed position set lies
  entirely above the interface, a later one lies entirely at or below it, and
  every swept set between them descends. A hold with propellant flow breaks the
  series, because the COM position jumps when the fuel masses change. The stage
  therefore starts the final coast before the first hold with propellant flow that
  could end at or below the interface, even when the burn is not complete. The holds
  are not cut at the interface, so the last hold can end slightly below 120 km. That
  hold closes the bracket; it is not a model of atmospheric flight.
- **State without an enclosure**, as in a direct call with one state. An event root
  locates the crossing, both in the coast and in the powered phase, and the run
  stops there.

The perigee guides burn cutoff; it is not the hard delivery event. The final
`target_perigee_achieved` flag compares the actual osculating perigee at the end of
the flight with 80 km, without the margin. It can still be false, for example when
fuel runs out first. The result retains that flag and the explicit entry/perigee
outcome message.

An initially entry-intersecting bound orbit can coast to that descending
interface without requiring unused burn authority or fuel. The entry endpoint
and the requested perigee target remain separate outcomes. For a state without an
enclosure, entry and burn cutoff can fall in the same held command. Both roots
are then located within the original hold and the earlier event wins; entry wins a
numerical tie.

The 120 km interface is an explicit rounded model boundary. NASA's published
Starliner example uses 400,000 ft, or 121.92 km; an interface is a convention,
not a universal atmospheric edge. The mission model ends there. Heating,
breakup, demise, impact, geographic targeting and public-risk assessment are not
modeled. The nonlinear continuation keeps its declared central/J2/vector-drag
law through this event; capture does not change its force parameters. Its radial
exponential atmosphere is a study force law, not an atmospheric reentry model.
Direct calls without an extra-environment callback use central gravity only. The
two-body osculating-element, vis-viva and burn-preview formulas are planning
references; actual configured propagation and the terminal event decide
completion.

For the representative 1000 kg target orbit with eccentricity 0.18 and 300 km
initial perigee, the impulsive reference to an 80 km perigee is about 57.74 m/s.
A single 12 kg chaser carrying 4 kg fuel at 300 s specific impulse cannot
provide the approximately 19.67 kg ideal fuel need of that combined mass. The
single-chaser lifecycle therefore reports a fuel limit. A fleet result must be
evaluated with the actual allocator and finite burn; an ideal rocket-equation
budget alone is insufficient.

## Use and records

The nonlinear continuation takes the approach result, the runner that produced it
and the complete source-bound hold archive:

```python
from orbexa.mission.lifecycle.nonlinear.coordinator import complete_nonlinear_mission


def complete(approach, runner, closed_hold_archive):
    return complete_nonlinear_mission(
        approach,
        nonlinear_runner=runner,
        hold_records=closed_hold_archive,
    )
```

An incomplete approach returns an incomplete result. Every other continuation must
pass the arrival and source checks in
[the nonlinear continuation contract](finite-contact.md#nonlinear-mission-continuation).
A check that fails before the first stage raises `ValueError`. A refusal in a
later stage returns an unsuccessful result that keeps the completed stages.

`CompleteMissionRunner` in `orbexa.mission.lifecycle.coordinator` joins the stages. It
replays the bounded attitude controller of every chaser before the attachment.
`CompleteMissionOptions.input_component_bound` is required. It bounds each
component of every held translational command, in m/rad². The approach positions are
the chaser centers of mass.

No installed command runs this class alone. The `orbexa-run-nonlinear` command and
every live job of `orbexa-serve-studio` run the nonlinear approach and then
`complete_nonlinear_mission`, which uses the same class for the later stages.
Every path keeps its assumptions in the output.

`assembly_history` in `orbexa.evidence.records.lifecycle` joins the attachment state with
the detumbling and deorbit records. It gives ordered SI state records with phase, time, COM
position/velocity, quaternion, body rate, component fuel, current mass, COM
offset, inertia, angular momentum, and rotational energy. Deorbit records add
osculating elements, altitude and perigee altitude. Stage control records
contain requested and applied wrenches, each nozzle command, tank flow, and
angular audits. The assembly description supplies component centroids and
mounting rotations. `AttachedAssembly.component_states(state)` supplies physical
component poses for renderers using the current COM offset, without duplicating
a dynamics model in the UI. Configuration and declared assumptions are
serialized.

Synthetic endpoint fixtures can exercise latch conservation, allocation,
detumbling, finite burns, failures and terminal events. Their qualification
provenance must say that they are synthetic: the lifecycle figures and the
Studio look for the word `SYNTHETIC` in `qualification_provenance` and label
such a result. These fixtures do not establish a successful approach with
adaptive dynamic-tube MPC (ADTMPC). Repository instructions keep such
engineering probes and generated outputs in the gitignored `data/` and
`results/` folders, out of commits.

## Primary references

- [NASA/JPL, Fundamentals of Orbital Mechanics, chapter 7](https://spsweb.fltops.jpl.nasa.gov/portaldataops/mpg/MPG_Docs/MPG%20Book/Release/Chapter7-OrbitalMechanics.pdf): Cartesian orbital invariants and vis-viva relations.
- [NASA Glenn, Ideal Rocket Equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/ideal-rocket-equation/): ideal mass-ratio and velocity relation used for a budget reference.
- [NASA, Small Spacecraft In-Space Propulsion](https://www.nasa.gov/smallsat-institute/sst-soa/in-space_propulsion/): thrust, specific impulse and propulsion tradeoffs; this does not validate the representative bus/nozzle layout.
- [NASA NTRS, Space Attitude Determination and Control](https://ntrs.nasa.gov/api/citations/20240009554/downloads/Space%20Attitude%20Development%20Control.pdf): rigid-body rotational dynamics and attitude-control context.
- [NASA, Starliner Begins Re-entry](https://www.nasa.gov/blogs/commercialcrew/2024/09/06/nasas-coverage-continues-starliner-begins-re-entry/): the example 400,000 ft entry-interface convention.
- [NASA Orbital Debris Program Office, Debris Reentry](https://orbitaldebris.jsc.nasa.gov/reentry/): atmospheric breakup and survivability are distinct analyses below an entry-interface handoff.
