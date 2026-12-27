# Finite compliant capture

The ordinary `CaptureModel` path admits a qualified physical approach, deploys chaser-carried positioners over finite time, integrates contact between the target and the entire fleet, and completes a finite load-bounded lock. It requires no target docking fixture. Pad compatibility, strength and actuator properties are declared study assumptions. They are not established material properties of present-day Envisat or a qualified flight gripper.

The general six-degree-of-freedom contact-force/moment scope is described by Glaese and Tobbe, [Contact dynamics math model, NASA-CR-179147 (1986)](https://ntrs.nasa.gov/citations/19870016368). The code's compliant adhesive-pad law and numerical parameters are separate representative assumptions. The target hull and buses remain rigid, and the finite-bandwidth positioners have negligible moving mass. Positioner reaction work is included explicitly.

A successful lifecycle requires a successful `attachment.audit.finite_contact` report and retains its actual body histories. A target whose record declares no component geometry is refused with `unsupported_target_geometry_at_capture`.

## Physical model

All target and chaser translations, quaternions, body rates and remaining fuel are integrated simultaneously in physical seconds. The target responds to every contact force. The admitted approach endpoint supplies the literal starting center-of-mass (COM) positions and velocities. An explicit `CaptureTruth` supplies the inertial target boundary; the adapter does not reconstruct a different orbit when it is provided.

Each pad has an outward surface gap `g`, compression `d=max(-g,0)`, normal force `k_n*d+c_n*max(-g_dot,0)` while touching, and regularized dissipative friction opposing tangential slip. Adhesion is exactly zero before touch and preload dwell. A bond stores its actual engagement deformation/orientation reference, ramps over finite time, and contributes bounded translational and rotational springs/dampers. Tensile, shear, moment, compression, positioner reach/speed/acceleration/force/power, fuel and geometry violations refuse capture and retain the recorded prefix.

For an engaged pad, the declared bounded force and tip-couple measurements also
constrain its carried strain through the spring/damper equations. This
same-clock intersection preserves every state compatible with the prior and
declared sensing errors; it introduces no more accurate sensor. Zero activation
supplies no inverse strain information, and contradictory measurements refuse
before motion. The principal rotation-log branch remains an explicit gate.

The prediction also carries the adhesive wrench as a redundant state. Let
$\delta$ be displacement from the retained engagement rest pose,
$u=\dot\delta$ its target-frame rate, $\theta=\log Q$ the relative
rotation vector and $\sigma$ the relative angular velocity. For the declared
translation and rotation stiffness/damping coefficients, write

$$
B=k\delta+cu,\qquad M=k_r\theta+c_r\sigma,
\qquad F_{\rm adhesive}=-\alpha B,\quad C_{\rm adhesive}=-\alpha M.
$$

Here $\alpha$ is bond activation. Bounded measured force/couple supports
intersect these same equations when activation is strictly positive. The
held prediction carries their exact derivatives,

$$
\dot B=ku+c\dot u,\qquad
\dot M=k_rJ_l^{-1}(\theta)\sigma+c_r\dot\sigma,
$$

where $J_l^{-1}$ maps relative angular velocity to rotation-log rate on the
admitted principal branch. This retains measured spring/damper correlation
through the hold; independently rebuilding their sums from broad boxes loses
that information. Strain, uncertain rest poses, energy and all strength gates
remain active. A newly engaged stress-free spring still has damping wrench
$B=cu$, $M=c_r\sigma$; it is not initialized to zero wrench.

The deformation and damping use the rotating target frame. Action and reaction have consistent spatial moments, including the finite separation of compliant anchors. This prevents artificial angular momentum from tangential force. The ledger records external impulse/work, propellant momentum/energy flux, positioner work, engagement work, spring energy and compression/friction/bond dissipation. Local coordinates follow the actual target center of mass along nonrotating Earth-centered inertial (ECI) axes, and the ledger includes the inertial force of this accelerating origin. This keeps orbital-scale coordinates out of the short-range balance subtraction.

Before adhesion, bounded thrusters provide physical stationkeeping and attitude control using the supplied observations and measured pad loads. Their commands, saturation and propellant use are recorded. Their free-flight commands fade to zero as the bond engages; they do not continually cancel the bond's damping. A finite search accommodates uncertainty in global hull pose, using local range and force channels to approach slowly and establish preload.

`FiniteContactOptions.handoff_rule` decides when the finite lock may start. The
default, `"load_bounded_finite_lock"`, permits this handoff after every pad has
stayed fully engaged for the declared dwell and the continuous contact, geometry,
fuel and interface-load gates pass. The optional `"settled_passive"` rule also
requires small relative speed, spin and residual energy throughout that dwell.
Both rules only make the lock eligible. Attachment success still requires the
complete finite lock to pass. Each contact record names the rule it used. The
default rule makes no claim that the adhesive settles passively.

The lock receives the complete carried state, tip velocity, mounting and
strain-energy bounds. Over its explicit duration $T$, it brakes relative
translation and rotation with $g(t)=1-t/T$ and displacement profile
$f(t)=t-t^2/(2T)$. Write total body-frame angular momentum as
$H=I(t)\Omega+h_{\mathrm{internal}}(t)$, where $I$ is the moving assembly
inertia, $\Omega$ its common spin and $h_{\mathrm{internal}}$ the declared
relative-motion momentum. The common spin obeys

$$
\dot\Omega=I^{-1}\{\tau_{\mathrm{external}}-\dot I\Omega
 -\dot h_{\mathrm{internal}}-\Omega\times(I\Omega+h_{\mathrm{internal}})\}.
$$

The lock preserves each uncertain initial relative rotation $A_{j0}$ as
an immutable parameter and integrates an attitude increment $D_j$, with
$A_j(t)=D_j(t)A_{j0}$ and $D_j(0)=I$. The identity increment is a
coordinate choice; the physical attitude remains uncertain. Positioner
extension and its derivatives retain the same initial extension and speed
graph instead of subtracting independent orbital-position boxes. In
particular, for the initial reference-frame lever $\ell_j$, relative spin
$\sigma_j$ and initial extension rate $\dot x_{j0}$, the displacement
profile derivative has the exact initial identity
$d_f(0)=A_{j0}\dot x_{j0}+\sigma_j\times\ell_j$.
The incremental derivative subtracts this baseline before interval
evaluation. Dropping either term would change the mechanism dynamics.
The carried scalar pad gap intersects its same-event geometric cover;
neither attitude, gap, extension nor twist is reacquired from truth.

Acquired contact history must retain its complete last proof and chain
identity, exact accepted duration, original physical clock origin and equal
target/chaser/lock boundary clocks. A supplied initial-graph fixture requires
an explicit marker and cannot claim an acquired chain. These local value
checks do not replace an independent audit of the full history and its sources.
The package contains no program for that audit.

An earlier contact step records the SHA-256 of its proof, its checks, its commands and the
observation that conditioned its start, but not the full proof. A full proof can be computed
again from these and compared with its hash.

The pads carry the braking force. The proof must allow for every relative velocity in the
carried set, and that part of the load falls as $1/T$. A lock that is refused with
`lock_duration_s` is therefore tried with twice the duration, as long as that is at most
`max_lock_duration_s`. Nothing moves before a complete proof, so a refused attempt costs
computing time only. The audit keeps the duration and the refusal of every such attempt.
The recorded contact of the [fast spin](claims.md#the-fast-spin-that-was-refused-at-the-lock)
shows the effect. The capacity of a pad is 5 N m.

| Lock duration | Largest proved pad moment, whole carried set | Largest pad moment, simulated end state alone |
|---|---|---|
| 0.25 s | more than 5 N m, refused | 0.79 N m |
| 0.5 s | 3.23 N m | 0.81 N m |
| 1 s | 2.19 N m | 0.83 N m |

The simulated end state needs almost the same moment at every duration, because its remaining
relative motion is small and the pads mainly hold the chasers on their circles around the
spin axis. The rest of the bound is uncertainty.

The complete lock is proved from its immutable initial state, resolved
configuration and source before any lock motion. The executed integration must
then give exactly the numerical endpoints that this advance proof recorded.
Newton–Euler reactions, mechanical power, travel, positioner speed and
acceleration, geometry and physical load bounds gate every held interval. A
refusal at any interval of the advance proof therefore starts no lock motion. The
lock uses no propellant, so every mass stays fixed.

The fixed-mass lock uses the exact COM identities $\sum m_i r_i=0$ and
$\sum m_i u_i=0$ before interval evaluation. Subtracting one common central
acceleration from every component preserves COM acceleration, reactions,
torque and work; the position-dependent gravity difference and the original
environment/domain checks remain. This avoids fictitious reaction bounds
from independently evaluating a shared orbital acceleration.
Remaining pad spring energy has a whole-set ledger, retaining the uncertain
rest poses and carried strains. The final actual poses define the rigid assembly, with
zero residual relative velocity at the modeled lock endpoint. The eight buses touch at
different proved times within one coupled flow. Each bus carries its own mass and
inertia and acts on the target through its compliant pad from its engagement on.
`attachment_sequence` records the mass, center of mass and inertia of the target with
the buses engaged so far, as one rigid body at their locked positions with the fuel set
at the lock. One common lock then makes all eight joints rigid. No planned
patch or nominal trajectory replaces those poses. This is an ideal internal
encoder/servo mechanism model; actual mechanism tracking and material
qualification are separate obligations.

For an actual tip force $F$, tip couple $C$, moving target-body anchor
$a$, positioner extension $x$, and body rotations $R_t,R_j$, the
interface power is

$$
P=F^T(R_t\dot a-R_j\dot x)+C^T(\omega_j-\omega_t).
$$

The lock bounds this power and its absolute time integral over every held step.
The same step proofs bound what each pad carries through the lock. Force impulse,
couple impulse about the pad surface point and absolute work are each at most the sum
over the steps of step duration times the proved peak; `pad_transfer_upper` records
them with the peaks. `relative_momentum_upper` records each body's momentum relative to
the rigid assembly motion at the start, which the brake removes, and at the end, which
is zero because $g(T)=0$. Forces are finite, so no velocity jumps at either end.
The active mechanism explicitly permits work in both directions. The 0.1 mJ
limit (`max_lock_energy_j`) applies only to the `settled_passive` rule, where it
limits the residual kinetic energy before the handoff. It is not an actuator
energy capacity and does not bound the finite lock. Finite work and power
accounting still do not qualify a real actuator's battery, thermal capacity,
servo tracking or attachment material.

## Representative configuration

`FiniteContactOptions` is injectable through `CaptureModel(contact_options=...)` and `CompleteMissionOptions.finite_contact`. Its ordinary starting values include:

| Property | Value |
| --- | --- |
| Maximum duration / internal step | 60 s / 5 ms |
| Extension speed / acceleration | 20 mm/s / 20 mm/s² |
| Positioner force / power limit | 400 N / 20 W |
| Touch speed / local range-error reserve | 1 mm/s / 2 mm |
| Surface search depth / pad radius | 20 mm / 25 mm |
| Normal compression stiffness / damping | 2000 N/m / 700 N s/m |
| Maximum pad compression / preload | 3 mm / 1 N |
| Friction coefficient / regularization speed | 0.5 / 1 mm/s |
| Bond translation stiffness / damping | 20000 N/m / 1000 N s/m |
| Bond rotation stiffness / damping | 500 N m/rad / 300 N m s/rad |
| Bond tensile / shear / moment capacity | 250 N / 250 N / 5 N m |
| Preload / engagement / settling dwell | 0.5 s / 1 s / 2 s |
| Handoff rule | `load_bounded_finite_lock` |
| Residual relative speed / spin, `settled_passive` only | 0.1 mm/s / 10 microrad/s |
| Residual kinetic energy, `settled_passive` only | 0.1 mJ |
| Finite lock duration, first and largest attempt | 0.25 s, 1 s |

The standoff, gripper offset, arm reach, remaining mass and actuator limits still come from the vehicle/mission configuration. A 0.85 m COM standoff with a 0.8 m gripper offset begins with a 50 mm tip gap. These parameters must be sized against the actual endpoint enclosure (the set of possible approach end states), pose error, relative speed and subsequent loads. Numerical successful contact does not establish hardware strength.

## Observation and environment callbacks

`capture(..., contact_feedback=callback)` calls `callback(time_s, snapshot)`. The snapshot has `target: ContactBodyState`, `chasers: {id: ContactBodyState}`, `positioner_encoders: {id: {extension_body_m, extension_velocity_body_m_s}}`, `contact_gaps_m: {id: outward_gap}`, and `contact_wrenches_eci: {id: {force_n, couple_nm}}`. The callback supplies estimated/measured versions of those channels. It changes commands, never physical plant state. Body estimates must name the exact fleet and current physical clock. `CaptureModel.capture` requires this callback. The low-level `FiniteContactSimulator.run` accepts none and then records exact feedback as an assumption. Omitted injected wrench channels mean zero measured force; omitted range channels require slow search over the declared surface uncertainty. If the encoder channel is omitted, the positioner loop uses the exact simulated extension and velocity.

A callback object can also have an `observation_support()` method that returns the error bounds of its measurements as `ContactObservationBounds`. The simulator then intersects its carried set with the bounded measurements before each step.

`capture(..., contact_environment=callback)` and `CompleteMissionRunner.complete(..., contact_environment=callback)` use `callback(time_s, bodies_by_name)`, where names are flat `target` plus every actual chaser id. It must return every body's `acceleration_eci_m_s2` beyond central gravity and optional intrinsic `torque_body_nm` beyond configured gravity-gradient torque. The interval proofs accept only the typed `NonlinearEnvironment` described below, so finite capture refuses any other callback. `CaptureModel.capture` requires one. Body torques use each body's own axes. The callback retains the caller's physical ECI basis, including an explicitly inclined axis for the J2 term of the Earth's oblateness if applicable. It survives into `AttachedAssembly`, the equations of motion of controlled detumbling and burn, deorbit coasts and joint-load reconstruction, so J2 and vector drag need not switch off at capture.

The separate saved-trajectory attitude replay accepts `observation_callback` on `ChaserAttitudeTracker.track`; `CompleteMissionRunner.complete(attitude_observations=...)` forwards it. It supplies sensed target and bus attitudes/rates to held feedback, records the observations, and keeps physical replay integration/final gates distinct. It remains a decoupled rotational replay with its documented inertia/depletion scope.

## Nonlinear mission continuation

`orbexa.mission.lifecycle.nonlinear.coordinator.complete_nonlinear_mission(approach, nonlinear_runner, hold_records=...)` composes the ordinary post-approach stages from the live runner's executed truth, original commanded clock, declared vehicle and full admitted hold journal. The `orbexa-run-nonlinear` command and every live job of `orbexa-serve-studio` call it after the approach. The model, clock and design come from that runner. Incomplete approaches stay incomplete. The adapter uses the declared 40 mm whole-position profile, 10 mm/s relative speed, 10 mrad orientation and 1 mrad/s spin admission limits; it retains the configured 100 mm mechanism reach and the configured contact handoff rule, `load_bounded_finite_lock` by default.

Every complete approach must first pass `verify_nonlinear_arrival`. This check reads the saved records. It is not a new proof of the motion. It has these rules:

- The approach fixed its arrival deadline once and never moved it.
- An endpoint of an approach update counts as admitted only in the docking phase, after the deadline was fixed, and with a `VALID` navigation record. The recorded position and velocity bounds of every chaser must meet the docking tolerances. Together they must also keep the relative speed at or below 0.01 m/s. The separate contact-speed and reach bounds must pass.
- The first admitted endpoint is no later than the deadline. Every endpoint at or after the deadline is admitted.
- The approach ends with an unbroken series of admitted endpoints. This series is at least as long as the declared dwell.

The check computes the contact-speed and reach bounds again from the saved navigation and tube records. The result must equal the saved record. This record also holds two SHA-256 hashes of source code. One covers `mission/safety/target_bounds.py`. The other covers `common/layout.py` and every Python file in `mission/approach/physical`, `mission/attached`, `mission/contact` and `mission/lifecycle`. An approach recorded with another version of one of these files is therefore refused. The guide `arrival-policy.md` explains the deadline and the dwell.

`NonlinearTranslationAccountant` checks the source result identity, the complete exact contiguous hold clock, every complete decision identity and commit, source actuator/sensor IDs, all component and peer geometry coverage, delivered-input containment and actual saved endpoint alignment. It rebuilds conservative fuel allowances from each saved applied-input box and the original clock's outward physical duration. It does not infer commands from outer means, use the journal of the analytical Carter–Humi model, or re-execute the independent interval witnesses. Those full witnesses remain producer evidence. The compact `fleet_hold_records` omit geometry certificates; retain the full `executor.journal` or the producer certificate archive as well. Serialize with numeric-aware utilities such as `orbexa.common.serialization.plain`; converting NumPy arrays with `default=str` loses the physical boundary.

The contact start set carries the fuel uncertainty of the translation accounting. The numerical fuel already pays the proved upper debit of the approach and the replayed attitude use, and the real translation debit lies between zero and its bound, so each bus starts with the interval from its numerical fuel to its installed fuel. The attitude use is a replayed value, not a bound. The outward physical time of the endpoint is recorded with the transfer. The contact and assembly laws do not depend on absolute time, so this width stays a constant offset.

`NonlinearEnvironment` evaluates the same declared point central/J2/co-rotating-vector-drag law and supplies only its acceleration beyond central gravity. The original inclined physical axes remain unchanged. The drag area per mass CdA/m stays constant as declared in the approach. Its numerical radius domain extends to an 80 km altitude event bracket, with unchanged force parameters, while the mission stops at the descending 120 km interface. This extension does not establish atmospheric disposal physics.

`PastNavigationAttitudeObserver` uses the latest past `VALID` navigation record whose physical-time upper endpoint is no later than the replay query. Before delivered packets it uses and counts the declared initial navigation prior. It propagates the observed pose/rate center with rigid-body dynamics, and with gravity-gradient torque when the approach used it. The orbit follows the midpoint model of the public physical bounds, independently of the selected point truth. It never interpolates future target truth. It adds bounded own-bus errors of 0.3 mrad and 10 microrad/s. The finite-contact sensor realization supplies a shared satellite-navigation (GNSS) position bias below 1 m and velocity bias below 2 mm/s, individual camera position bias below 3 mm, relative velocity errors of 0.05 mm/s, 1 mrad target pose and 0.1 mrad/s target-rate errors, the same own-bus errors, a 1 mm local range bias, positioner encoder errors of 1 µm per axis and 0.1 µm/s, and explicit pad wrench biases. These are synthetic processed-product assumptions. Actual states still determine every physical gate. The completed result exports their contracts and environment continuity in `completion_audit`.

## Evidence limits

All occupied target components, spherical bus envelopes, finite pad/positioner
segments and peer buses remain active during contact. `ContactStepEncloser`
gates each held step with an interval Picard inclusion of the declared coupled
contact equations: a set that contains every solution that starts in the carried
set. The Arb library supplies the outward-rounded interval arithmetic. The proof
retains unilateral contact branches, regularized friction, growing bonds, fuel
and positioner states. Whole-step component, bus, arm and pad separation and
physical load/travel limits must pass before numerical propagation. Exact
rational clocks preserve adjacency, engagement and settling dwell. The carried
endpoint set also covers the numerical endpoint. Sampled guards are additional
checks and can also refuse a step.

After lock, the allocator checks joint loads **before** each controlled step.
At fixed assembly state $z$, each joint wrench is affine in the signed nozzle
commands $c$: $w_i(c)=b_i(z)+B_i(z)c$. The bias retains the actual environment,
gravity gradient, angular velocity and component inertia. Tensile/compressive
half-space limits and shear/moment norm limits define a convex strength set.
When a nozzle is at its limit, many command vectors give the same wrench, and some
hold large opposed forces on different chasers that only load the joints. The
allocator therefore keeps the smallest command vector (Euclidean norm) that gives
the wrench of the bounded least-squares solution, up to a millionth of the nozzle
limits. If this search finds no solution, it keeps the first one. The load checks
below apply in both cases.

After this bounded allocation and the fuel scaling, the allocator
tests the zero-command and candidate loads. If zero is within the declared
0.98 utilization reserve, bisection finds a common scale $0\le\gamma\le1$
with every $w_i(\gamma c)$ within that reserve. It then independently recomputes
the full actual loads, applied wrench and fuel rates. An unsafe zero-command
state, unavailable reserve or failed final check refuses propagation. A refused
ray is not a proof that every other command distribution is infeasible.

The declared physical capacities, including the 5 N m moment limit, are the
limits for the numerical audits of applied endpoints and recorded histories. The
0.98 fraction is a stricter reserve for choosing a command. It applies at the
current state and again in `AttachmentLoadEncloser`: whole-step fuel,
COM/inertia, angular and pose bounds enclose joint loads throughout that hold.
If this proof fails, the allocator tries smaller common scales of the command,
down to zero, and refuses the hold when none passes. A coast hold of an assembly
with an enclosure needs the same proof at zero command. The typed nonlinear
environment retains inclined J2, vector drag and co-rotation; unsupported
callbacks or altered model declarations refuse. The pose envelope includes the
complete held angular-rate bound, including an interior spin peak. The audits of
actual endpoints and recorded controlled and coast states are numerical checks
at those states only. An exceeded capacity in an audit also stops the mission.

`TerminalContactBoundary` builds the set of possible states at the start of
contact. It uses the last navigation record and the last tube sample of the
approach. The navigation record must be `VALID`, must use the original clock and
must belong to the exact final event of the approach. For each chaser, the
boundary intersects the relative-state set of this record with the tube around the
nominal center. It refuses disjoint sets. It then rotates the result into the
inertial frame with the rotation and rate of the original clock. The attitude and
spin sets come from the observed target pose and rate. For each chaser they are
widened by the admission limits for orientation and spin error. The final set also
covers the simulated starting state.

The contact chart stores the full absolute target ephemeris and genuinely
target-relative chaser translations. The exact target-local translation is a
coordinate zero. Target acceleration appears in the absolute ephemeris and
is subtracted from each relative acceleration; local momentum/work ledgers
include the accelerating-origin terms. Shared target-position error is
retained once.

Redundant rotation-matrix and pad-gap states preserve observed dependencies:
$\dot R=R[\omega]_\times$ and the exact geometric gap derivative accompany
the quaternion/body equations. Supported current measurements intersect the
carried set; they never reset it to the physical point. The fixed-normal
tangent projector retains exact normal cancellation, and friction is bounded
by its analytic $\|F_f\|\le\mu F_n$ cone. Finite proof refinements and
numerical integration substeps remain separate from the held sensor/control
interval.

`AssemblyStateEnclosure` carries the set of possible post-lock states through
controlled and zero-thrust intervals. `AttachedAssembly.parameter_enclosure` holds
the sets of uncertain geometry and inertia. They stay fixed after the lock, and a
changed declaration is refused. Bounded chaser-carried gyros, star trackers and
GNSS position and velocity receivers condition the common assembly state; the
target supplies no receiver. The default error bounds are 10 microrad/s for a
gyro, 0.3 mrad for a star tracker, and 1 m and 3 mm/s for GNSS position and
velocity. Multiple deterministic sensor supports are intersected without assuming
independent noise or averaging away their biases. The detumbling dwell and the
body-rate limits of the deorbit stage apply to the whole carried set. The control
torques and the pointing limits use the center of this set.

A successful robust entry handoff needs a contiguous coast bracket whose
entire initial position set is above the interface and whose entire final
set is at or below it. Every intervening swept set must satisfy
$r^Tv<0$. Powered split-depletion steps invalidate a continuous bracket
because their COM coordinates can jump; a fresh zero-depletion coast must
establish it. A point root from the numerical integrator is insufficient.

These implementations and local qualifications remain conditional on their
supplied initial sets and declared rigid/contact/mechanism models. An
uninterrupted source-bound full mission and its independent archive audit
remain necessary; component fixtures cannot replace them.

The model does not resolve arm moving mass, flexible appendages, adhesive microstructure, thermal/material compatibility, plume interaction, manufactured mechanism qualification or atmospheric demise. Exact-state reproduction, sensor-biased numerical boundaries, full mission execution and hardware evidence remain distinct.
