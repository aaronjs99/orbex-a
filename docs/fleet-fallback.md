# Finite nonlinear fleet feedback fallback

The fallback is a stored plan for the whole fleet. The runtime uses it whenever
no performance command is admitted. A performance command is a command that the
optimizer proposes to continue the approach. Under the fallback, every chaser
slows down, moves to its refuge and holds there for a finite time. A refuge is a
region around one fixed holding point. File names in this guide are relative to
`scripts/`, the folder of the `orbexa` package.

`control/fallback/refuge.py` proves a sampled feedback tracking tube over a declared
finite domain. The tube is a region around the reference that the true state
cannot leave while the stated bounds hold. The rest of `control/fallback/` admits
complete fleet routes ending in a holding region. It also admits performance
actions, as one transaction for the whole fleet.
`mission/safety/` constructs exact C2 (twice continuously differentiable)
polynomial routes, bounds the actual nonlinear drift with Arb interval arithmetic,
and computes the space that each target component can occupy.
`mission/execution/blackout.py` propagates the state bounds through a bounded
sensor blackout without a solver or flow service.

These modules provide a conditional finite safety contract. They do not make
the ordinary approach recursively feasible, replace a physical deadline
scheduler, prove capture, or authorize stopping physical time after a failure.

## State, clock and reference

The supported actual transformed plant is

\[
 p'=v,\qquad v'=F(q,p,v,\theta)+u+\epsilon_u.
\]

Here q is the fixed commanded reference clock in radians, p is in metres, v is in
metres per radian, and u is in metres per radian squared. A different kinematic
position row or input matrix requires a sound transformation or a different
theorem.

The reference has proved jets r, r', r'' (position, velocity and acceleration) and
an acceleration Lipschitz bound J. `ReferenceBounds` encloses the true jets on the
whole finite window. Declared reference evaluation errors cover the samples used
by the controller. `C2RefugeReference` uses exact rational quintic Hermite
coefficients, exact C2 joins, and Bernstein convex-hull bounds for the complete
jets. Its final piece is one exact constant point in the common frame. A holding
point 300 m away therefore does not rotate with the target.

Define e=p-r, w=v-r', s=w+Lambda e and

\[
 T(q)=\{|e|\le\omega,\ |s|\le\phi\},\qquad
 V_e=\phi+\Lambda\omega.
\]

At the actual sample, with bounded measured p_m,v_m, evaluate and hold

\[
 u_k=r''_k-\widehat F(q_k,p_m,v_m)
       -\Lambda(v_m-r'_k)
       -\beta\,\operatorname{sat}((v_m-r'_k+\Lambda(p_m-r_k))/\phi).
\]

Products above are componentwise, and sat limits each component to [-1, 1]. Every
actual actuator value and binary64 command conversion lies in the returned
applied-input interval. Rounding and physical actuator errors have separate
explicit budgets. Construction rederives the certificate; a stored success flag
never grants execution permission.

## Exact sufficient inequalities

Bounds include nonlinear mismatch W=|F-Fhat|, nominal derivative bounds
L_p,L_v,L_q, nominal numerical error epsilon_F, sensing errors epsilon_p,
epsilon_v, reference evaluation errors delta_p,delta_v,delta_a, and total
actuator plus conversion error eta. All bounds cover the full state tube,
sensor-expanded domain, hardware input box, and finite clock scope.

Let A_r bound |r''|, V_r bound |r'|, tau be the largest hold, and D_v be a
candidate bound on |v'|. The code computes

\[
 E=W+\epsilon_F+\eta+\tau L_q
   +L_p(\epsilon_p+\tau(V_r+V_e))
   +L_v(\epsilon_v+\tau D_v),
\]
\[
 D_w=\min\{D_v+A_r,\ E+\delta_a+\tau J
                   +\Lambda(V_e+\epsilon_v+\delta_v)+\beta\},\quad
 D_s=D_w+\Lambda V_e,\quad
 \epsilon_s=\epsilon_v+\delta_v+\Lambda(\epsilon_p+\delta_p).
\]

It verifies, using exact rational comparisons,

\[
 \Lambda\omega-\phi\ge0,
\]
\[
 D_v-[A_r+\delta_a+\Lambda(V_e+\epsilon_v+\delta_v)+\beta+E]\ge0,
\]
\[
 \beta-[E+\delta_a+\tau J
       +\Lambda(\epsilon_v+\delta_v+\tau D_w)
       +(\beta/\phi)(\epsilon_s+\tau D_s)]\ge0.
\]

The complete evaluated command range, including all error budgets, must lie
inside the hardware input interval. The full true and sensor-expanded tubes
must lie inside the supplied nonlinear model domains.

The second bound on relative acceleration retains the cancellation of the
held reference acceleration. In
\(e_v'=F-\hat F+\epsilon_u+(\hat r''_k-r''(q))
-\Lambda(\hat v_k-\hat r'_k)-\beta\operatorname{sat}(\hat s_k/\phi)\),
the four terms are bounded respectively by \(E\),
\(\delta_a+\tau J\), \(\Lambda(V_e+\epsilon_v+\delta_v)\), and
\(\beta\). Both relative-acceleration bounds hold before the hypothetical
first exit, so their componentwise minimum is valid. The first bound,
\(D_v+A_r\), applies where it is the tighter one. The separate absolute
acceleration self-bound, hardware input bound and fuel debit still apply.

Before a hypothetical first exit, the acceleration self-bound controls sample
displacement. Saturation is 1/phi-Lipschitz, giving the sliding-boundary inward
inequality. Since e'=s-Lambda e, the position-boundary inequality is inward too.
This first-exit argument proves invariance of T(q) through the finite scope.
The certificate records the margin of each of the three inequalities on every
axis. A negative margin refuses the certificate, and no controller is built from
it. A missing reference or drift bound raises an error.

`NonlinearZeroDriftBounds` provides a conservative executable construction:
Fhat=0, so all nominal Jacobians and numerical errors are exactly zero, while W
encloses the entire actual nonlinear drift. A declared extra acceleration bound
is added to W. The provider evaluates the shared central/J2,
vector drag, rotating-frame and fixed-clock algebra with Arb on validated
target ephemeris segments. It never uses sampled maxima or numerical target
resets. More informative nominal drift bounds can use the same theorem.

## Whole fleet geometry

`FleetGeometryOracle` checks every named component and every peer (another chaser)
on the same exact hold clock. Missing components, partial continuous segments,
changed source identities and negative clearances refuse admission. A successor
plan or a prepared replacement is also refused if it changes a body radius or a
component, or lowers a clearance. The chaser radius must enclose the complete
current physical configuration of the chaser. The caller declares this radius;
the oracle does not measure it.

`OccupiedGeometryBounds` supplies an axis-aligned bounding box (AABB) for each
component and optional
`OccupiedProjection(component_id,direction,projected_interval)` records.
Directions are fixed nonzero rational vectors; exact unit normals are
unnecessary. For a proved positive projected gap g along n,

\[
 \operatorname{distance}^2\ge g^2/(n^T n).
\]

The checker first compares the exact AABB distance with the required separation,
which is the physical radius plus clearance. It uses the projections of a
component only when the AABB distance is not enough. It keeps the largest bound
and stops at the first one that proves strict separation. The projections retain
free space next to a tilted component face that an AABB fills.
`CompositeOccupiedBoundsProvider` projects every exact expanded vertex, so
declared component uncertainty is already included once.

The pose source is injectable. `AnyProperTargetPose` analytically encloses
arbitrary proper target rotations for distant refuges. For use near the target,
`AttitudePoseBoundsProvider` takes each queried validated swept-quaternion box,
encloses its rotation matrix with Arb and multiplies it by C_ref(q)^T. The
reference clock is an explicit constructor argument. The provider verifies
complete attitude segment coverage and same target/model/clock identities.
The maintained attitude flow keeps the true quaternion at unit length. Its box is
therefore used without normalization, and every matrix entry is limited to
[-1, 1]. A box from another declared flow is normalized first. If such a box can
contain zero, the conservative all-proper-rotation enclosure is used instead.
Future numerical attitude previews never supply occupied admission bounds.

Repeated interval queries cache only continuous proof payloads. A plan, controller,
oracle or reference route is written once: an assignment after its constructor raises
an error (`common/immutability.py`). A certificate is a frozen dataclass, which refuses
an assignment too. The identity of each is therefore computed once, and no lookup hashes
it again. The nested model and request dictionaries of a flow certificate must not
change after construction, because its identity covers them. Cache entries and retained
query windows are bounded.

`construct_patch_refuge_candidates` prepares a finite set of complete joint
routes before installation. It accepts exact initial reference jets, complete
initial enclosures, supplied outward vectors and two common fixed reference
frame tangent vectors. Each candidate applies one common tangent offset to
every agent and constructs exact C2 retreat references followed by holding.
It returns `PatchRefugeSearchResult` with a complete plan or explicit per-candidate
refusals. Success requires initial-box entry as well as every invariant,
component, peer, force and fuel check.
Neither fixed outward vectors nor tangent offsets bypass swept geometry.
The finite candidate budget bounds preparation work; search never happens at
the failure boundary.

## Complete fallback and performance transaction

Construct `RefugeController(original_builder)` for every fleet member/window,
then `FleetFeedbackSegment`, `FleetFallbackPlan(segments, geometry_oracle)`.
The plan verifies common clocks, complete geometry, reference continuity,
invariant-set inclusion across gain/tube changes, terminal constant holding,
and the fuel required through the complete remaining finite route.

`plan.suffix(q)` restricts an already proved route without calling providers.
Its reference, tube, model and geometry remain unchanged, their original global
proofs cover a superset, and the source plan identity is recorded. It does not
grant state entry into a different reference.

Each complete held command must fit one installed feedback segment. It must not
last longer than the maximum hold of any controller in that segment. A scheduler
clips the next hold at `plan.segment_at(q).end`, or chooses reference proof
windows aligned to its hold grid. Clipping preserves the original maximum-hold
inequalities and still advances physical time to the exact requested endpoint.

`FleetAdmissionRuntime` requires whole-box initial entry before motion. For each
hold it first computes the stored fallback command. It then checks the
`PerformanceProposal`, if one is ready. The proposal binds its exact start/hold,
current observation/context identities, applied-input boxes, actual attempt, and
a complete successor plan. The successor is the fallback plan that starts at the
end of the hold. Every actual nonlinear flow must match the entire request and
physical source identities. One shared geometry transaction proves all complete
swept sets. Every endpoint must belong to its successor feedback region, and the
remaining fuel must cover the hold and the complete successor. Only then does the
runtime choose PERFORMANCE for the whole fleet.

On solver failure, unavailable performance flow service, stale proposal,
missing proof or rejected successor, the runtime returns the stored fallback
command as FALLBACK_TRACK, or as FALLBACK_HOLD once the plan has reached its final
holding piece. The actual failed attempt remains in `HeldFleetDecision`. After the
hold, `commit` verifies the executed decision/clock and observation consistency.
It then updates the fuel and installs the successor in one step. Independent
per-chaser acceptance is not supported.

## Prospective performance successors

`ProspectiveFleetEndpoint.from_flows` in `orbexa.mission.safety.planner` describes
the proved end of one performance hold. It carries one complete nonlinear
held-flow certificate for every chaser of the declared fleet (eight in the Envisat
study), the target hold and physical-time endpoint, exact shared clocks,
applied-input requests and original observation/controller identities. It requires
the full global input uncertainty: every applied-input box must have a half-width
of at least 300 m per rad squared on every axis. The narrower, command-dependent
input sets of navigation cannot create a successor entry. The coordinator stores
the installed plan, clock value, fuel, pending decision, disturbance and
navigation estimate before its first proof call. It compares them after the flow
proofs, after the fuel bounds and after the preparation of a new successor. If one
changed, it raises an error and the run ends as an assumption failure.

`NonlinearSafetyPlanner.prepare_successor(projection, sensing_prior=estimate,
certificate_sink=sink)` returns a proved plan and compact witness linkage. It
uses exact flow endpoint sets and their midpoints to choose reference jets.
It does not create a future navigation estimate, assume a future sensor
arrival, mutate the active runtime, or install the candidate. The entire
endpoint set must fit the new entry, and the fleet transaction described above
still checks the original performance sweep, hardware, complete successor and fuel.

The planner compares the estimated distance between each chaser's center of mass and
the target's center of mass with a near radius. The near radius is the study option
`near_target_radius_m` (30 m by default). It is larger if the target size, the
chaser radius plus clearance (or the docking standoff, if that is larger) and the
refuge position tube together need more.

- If no chaser is inside the near radius, the geometry uses the
  all-proper-attitude component enclosure.
- If at least one chaser is inside, the geometry of the whole fleet uses the
  observed target attitude. The planner continues the current observed pose/rate
  inclusion from its real observation clock across the proposed hold and the
  complete retreat/holding interval. Geometry queries the validated quaternion
  windows at the future times. The witness retains both the target tail
  initialized at the projected endpoint and the complete target forecast used by
  that attitude inclusion.
- If all chasers are inside, the planner searches the near-patch candidates.
  Otherwise it searches the far candidates, even if some chasers are inside. Both
  searches are described below.

The full `fallback_successor` witness, including its projection, references,
controllers and geometry proof, must be accepted by the supplied sink before
preparation returns. The caller owns durable acknowledgment or inclusion of
the complete witness in its staged-before-motion envelope. Only a subsequent
accepted performance transaction and `commit` install the successor. An
unavailable or refused builder leaves the stored feedback policy available.
Before it calls the builder, the coordinator tries the rest of the installed plan,
which is its suffix from the end of the hold. It keeps the suffix if every
predicted endpoint lies inside it and the fuel left after the hold covers it. This
avoids unnecessary preparation work. Building a new reference always requires a
fresh complete proof.

The far profile `original-60k` uses lambda=200, omega=0.15 m exactly,
phi=30 m per rad, beta=22000, Dv=120000 m per rad squared and a declared
sensing budget of at least 30 mm/6.5 m per rad. All chasers share one duration T.
T is the larger of 1600 feedback holds and 3 max(norm(v))/60000, rounded upward to a
multiple of 64 feedback holds. (1600 holds are 0.05 q for the configured hold of
1/32000 q.) The exact quintic starts with declared acceleration -3v/T and stops at
p+Tv/4 plus 2 m outward, away from the target. A finite holding interval of at
least 320 feedback holds follows. Every actual case still needs all nonlinear,
input, geometry, entry and resource inequalities. The sensing budget is declared
in advance. It is not fitted from future truth.

## Same-time peer geometry

Fallback polynomial references retain their common exact clock. For each pair,
the geometry proof subtracts the position polynomials before applying an exact
Bernstein convex hull on every shared piece/window. With p_i=r_i+e_i and
|e_i|<=omega_i, the resulting relative-position enclosure is

\[
 [r_i(q)-r_j(q)]+[-(\omega_i+\omega_j),\omega_i+\omega_j].
\]

Its distance from zero is a valid whole-window peer lower bound. The checker
takes the larger of this bound and the distance between the two swept boxes,
then applies the same finite-body radii, clearance and minimum center distance.
Every position error remains independent; there is no formation constraint or
shared-disturbance assumption. The peer bound is used only for fallback plans.
Component checks and the geometry of performance flows do not use it.

The full certificate stores all source polynomial coefficients, reference and
controller identities, exact windows, frame/clock identities, and each actual
omega. The coefficient digest must match the original analytic reference-bound
proof. Partial, stale or uncovered sources refuse. A plan, its geometry oracle,
its controllers and its reference routes are each written once, and a suffix
reuses them. Subtracting at the same time avoids counting shared motion at
different times as relative closing motion. It keeps both complete error tubes.

`NonlinearSafetyPlanner.retain_runtime` can retain an already committed plan
across an outer planning update. It checks the exact current clock, no pending
action, complete future scope, remaining fuel, original nonlinear proof sources,
and unchanged fleet/model/frame/clock/sensor/actuator/hardware declarations.
Current observations must still satisfy their original sensing budget and
consistency checks. Whole navigation-rectangle entry is not required again:
the runtime already owns the relational physical invariant. A separate
`fallback_reuse` archive acknowledgement references the installed plan; it does
not claim a new installation or a new full proof. If the check fails, the mission
runner records `REUSE_REFUSED` and prepares a fresh fallback. If that preparation
fails too, the runner records `REPLACEMENT_REFUSED` and keeps the installed plan. At
the start of a run there is no installed plan, so a failed first preparation stops
the run with `INITIAL_REFUGE_REFUSED`.

The far constructor tries its candidates in this fixed order. It selects the first
one that passes every check.

1. `acceleration-prefix` is optional. It is tried only for a prospective successor,
   and only when the study option `far_contingency` is set. Each reference first
   keeps a constant acceleration for `coast_holds` feedback holds (16 by default).
   This acceleration is the midpoint of the proved acceleration range in the last
   segment of the performance flow. Each of its components is limited to
   `acceleration_limit_m_per_rad2` (50000 by default) in both directions. The
   acceleration then changes at a constant rate for `transition_holds` holds (64 by
   default), and coordinated braking follows. This candidate can need a longer
   target forecast than the others. If that longer forecast stays unresolved, the
   search starts again without the candidate, and the record contains
   `abandoned_optional_forecast`.
2. `coordinated-50k-10k` brakes the shared motion and the relative motion of the
   fleet separately, as described below.
3. `coordinated-retimed-9of10`, `coordinated-retimed-4of5` and
   `coordinated-retimed-2of3` repeat candidate 2 with its common duration multiplied
   by 9/10, 4/5 and 2/3. A slow common stop can run into a target component, and a
   shorter stop can avoid it. A scaled duration is rounded upward to a multiple of 64
   feedback holds and is never shorter than 1600 holds. A duration that was already
   tried is skipped.
4. `original-60k`, `medium-60k` and `medium-63k` are the independent-braking
   alternatives described below.

The coordinated candidates use lambda=200, omega=0.15 and phi=30. The reference
generator `mission/safety/braking.py` separates each initial velocity into the
fleet mean and its difference from that mean. Shared velocity is eased to zero over
a common duration; velocity differences are eased to zero over a relative duration
that is shorter or equal. A shared 2 m outward displacement cancels in every peer
difference. The reference is piecewise polynomial with exact C2 joins and a finite
constant-reference hold. Allocation targets of 50000 for common braking and
10000 for relative braking, in m per rad squared, choose the durations. Both are
rounded upward to a multiple of 64 feedback holds, and the common duration is at
least 1600 holds. The targets are proposals, never thrust ratings or force
certificates. The target ephemeris covers the longest proposed route that fits the
finite clock domain. A candidate that exceeds this domain is refused.

The three independent-braking alternatives stop every chaser on its own route.
`original-60k` uses omega=0.15 and phi=30 with a 60000 reference-duration target,
which is the divisor of 3 max(norm(v)) in the duration T above. `medium-60k` uses
omega=0.12 and phi=24 with the same route. `medium-63k` uses that smaller tube with a
63000 duration target. Every far candidate uses the same beta=22000, Dv=120000,
global actuator error 300, sensing floors 0.03 m/6.5 m per rad, input limits,
installed hardware and geometry checks. Actual sensing budgets also cover the
supplied current initial-set widths. If the budget gives epsilon_v+200 epsilon_p>=30
m per rad on any axis, the planner refuses before it tries a far candidate. The
duration target determines a candidate C2 polynomial; exact polynomial bounds and all
nonlinear/input/force/fuel inequalities still decide admission. It is not a physical
thrust rating.

The coordinated construction prevents shared approach speed from setting the
time available for inter-chaser closing. For local clock offset tau, its
braking primitive has derivative (1-tau/T)^3 until T and remains constant
afterwards. Consequently, each peer reference difference depends only on the
relative duration. The exact same-time Bernstein peer bounds and the
full independent Omega sum still apply. No nominal-only clearance or
correlation between different chasers' errors is assumed.

One replay outside the repository tested the coordinated candidate. It started from
the exact archived fallback endpoint immediately after the first recorded
non-priming successor refusal of a central adaptive/dynamic run. All three
independent alternatives again refused chaser_2/chaser_3 separation. Their
instantaneous whole-box distances were already below the 1.30 m requirement, so
time-window refinement alone cannot fix this case. The coordinated candidate, with
the same 0.15 m position and 30 m per rad sliding bounds, passed entry and all 97
nonlinear feedback segments, 11252 target-component/peer geometry records,
installed force, actuator, sensing and fuel constraints. Its least squared peer
margin was 0.3750 m squared and its largest complete fuel bound was 2.142 kg per
chaser. This is an adjacent-state component qualification: the original refused
performance projection was not archived, and neither full mission completion nor a
real-time deadline follows from this replay.

Each candidate requires its own complete fleet certificate and whole initial-set
entry before selection. If the search has a fuel budget, the complete fuel bound
of the candidate must fit it as well. Compact records preserve every attempted
profile, reference identity and refusal. Full candidate witnesses also retain
failed reference sources and any completed refused fleet certificate. If every
choice refuses, no new installation or successor is acknowledged.

Near-patch candidates have their own search with `construct_patch_refuge_candidates`.
Each candidate moves every chaser 2 m outward along its docking normal and adds one
tangent offset that is common to the fleet. The move takes 480, 642, 800 or 1024
base feedback holds, and the chasers then stay at the refuge for 96 more. The search
combines these durations with 13 tangent offsets and seven tracking profiles. If it
refuses every candidate, it runs once more with the durations of the study option
`near_refuge_extra_holds`, if that option is set. For these candidates, the study
option `near_feedback_subdivisions` divides each base hold into shorter executed
holds.

A bounded study with `feedback_substeps` set to 32 covered 300 m and 150 m releases,
common inward velocities 1500/2500/3125 m per rad, and initial velocity uncertainty
5/6.5 m per rad: twelve cases per alternative. The smaller tube with the 60000 route
passed ten cases; both 150 m/3125 cases refused target geometry. The 63000 route
passed all twelve and one saved navigation case. Every passing case also completed
six moving feedback blackout holds with a fixed nonzero bounded actuator realization
and independent DOP853 containment checks. These are finite qualification cases;
every actual current or prospective endpoint still needs its complete proof. The same
alternatives with 8 and 16 substeps failed their broader eligibility cases, so this
evidence does not authorize changing the control sampling schedule.

## Physical resources and sensor blackout

`StudyPropulsionBounds` declares the propulsion limits. Its class defaults are 130 kg
of mass, 100 N of installed force, 300 s of specific impulse (Isp), a 10 kg fallback
fuel budget and no attitude reserve. The nonlinear mission passes the values of its
vehicle design and the study option `fallback_fuel_reserve_kg` instead. It also
reserves six times the exact declared nozzle force for attitude fuel/force, because
all six signed channels can fire concurrently. This is 18 N for the default 3 N
nozzles. For arbitrary proper body rotation C,
|C u|_1 <= sqrt(3)|u|_2 <= 3 max|u_i|. The code takes each |u_i| at its largest value
in the applied-input box and uses the smaller of the last two bounds, with the square
root rounded upward. Actual nu_ref squared converts anomaly command to physical
acceleration, where nu_ref is the rate of the reference clock; fuel per q includes
dt/dq=1/nu_ref. Force authority and finite fuel are bounded with outward clock-rate
intervals. These are declared study hardware bounds, not thruster acceptance evidence.

Arbitrary performance inputs need their own `CommandResourceBound`, supplied
by `performance_resource_bound(id,input_box,q,h)`. Without it, the proposal
must fit the installed feedback command envelope. This prevents charging a
high-thrust performance action at the smaller fallback fuel rate.

`BlackoutObservationPropagator` advances a valid enclosure using known applied
commands and the globally proved actual-drift envelope. It needs no fresh
flow proof or optimizer. The midpoint of the enclosure is a virtual measurement
while both the installed sensing budget and the explicit finite blackout horizon
hold. Recovered observations must intersect the propagated enclosure. Performance
navigation uses its actual flow certificate, since performance can leave the
tracking tube of the installed fallback.

In the mission, a blackout starts when the flow of the target or of a chaser cannot be
proved for a fallback hold. Navigation needs these flows before it can use new sensor
packets. The mission runner limits a blackout to 0.0005 q. It restores navigation only
after the last hold of a planning update, which is 0.001 q long in the shipped
configuration. A blackout that starts in the first half of an update therefore exceeds
the limit and ends the run as an assumption failure.

Exhausting sensing, fuel, model or clock assumptions is recorded as an
assumption failure. The end of the finite window is reported explicitly, with the
status `FINITE_SAFE_WINDOW_ENDED`; it does not authorize an infinite safe physical
pause. Extend a complete successor proof before the window ends. The calling runner
owns scheduling, physical propagation, drivers, source provenance, final capture,
and the response to assumption failure.

## Independent preparation and finite execution

`mission/online/worker.py` bounds one spawned preparation job and its
serialized request/result. `mission/online/execution.py` owns execution of
the installed feedback; it does not wait for that job. Late, stale, malformed
or failed products cannot acquire command authority. Proof source, physical
context, uncertainty supports, future segments and complete fuel reservation
must remain valid at activation. The mission runner does not use these two modules.
It is an offline simulation that prepares each plan between two holds.

`control/fallback/replacement.py` replaces the installed plan by a prepared one.
The replacement preserves the relation between position error $e$ and
sliding error $s$. If $\delta p=\bar p_{old}-\bar p_{new}$ and
$\delta v=\bar v_{old}-\bar v_{new}$ shift the nominal reference, then

$$
e_{new}=e_{old}+\delta p,\qquad
s_{new}=s_{old}+(\Lambda_{new}-\Lambda_{old})e_{old}
       +\delta v+\Lambda_{new}\delta p.
$$

Activation checks this correlated entry relation rather than reconstructing
an unrelated velocity rectangle. Precomputation moves nonlinear proof work
out of that activation path; activation independently recomputes entry,
physical-support and full remaining-fuel checks. An unchanged admitted suffix
retains its original expiry. It is not an extended refuge or an arrival proof.
Clock-to-wall-time synchronization and bounded dispatch jitter remain adapter
obligations; numerical concurrency alone does not establish flight timing.

## Evidence boundary

The studies in this guide ran outside the repository, and their records are not part
of it. The initial study qualification used all Envisat components, eight 130 kg
finite bodies at 300 m, real nonlinear interval drift, exact C2 reference bounds,
30 mm/6 m per rad sensing budgets and 300 m per rad squared actuator error. (The
planner itself declares at least 30 mm/6.5 m per rad for every candidate.) The study
distinguishes the continuous conditional certificate from sampled numerical
propagation and from full mission or physical hardware completion. Near-patch refusal
remains a refusal until a complete same-context route, holding interval and geometry
certificate are actually admitted.

A separate bounded eight-patch study prepared a 0.015 q retreat by 2 m outward
plus a common 0.5 m positive patch-tangent offset, followed by 0.003 q holding.
All eight COMs began 0.85 m above distinct upper-bus patch points with nominal
velocities following 2.4 deg/s body spin. The validated observed pose used
Rxyz(0,0.2,-0.1), 0.001 operator error and 0.0001 rad/s body-rate uncertainty.
The joint proof included every one of the eleven declared solid components,
0.55 m finite vehicle radii and peer separation. With 5 mm/1.75 m per rad
declared sensing, 300 m per rad squared actuator error and maximum hold 1/32000 q,
the higher-gain candidate used lambda=300, omega=0.05 m, phi=12 m per rad,
beta=35000 and Dv=120000 m per rad squared. Its least sliding margin was 6845.9,
and maximum finite route/hold fuel bound was 0.24857 kg per vehicle.
Three injected-failure blackout holds used 4 mm/1.5 m per rad initial enclosures
to retain spare sensing budget. They produced moving numerical states and
nonzero feedback commands without a flow service; independent DOP853 endpoints
remained in the propagated boxes. This finite case does not establish admission
at arbitrary future target attitudes, navigation widths, or a complete mission.

The same joint entry also qualified beta=10000 and Dv=80000 with hold-aligned
0.0001875 q proof windows. Its least sliding margin was 1494.51, least squared
geometry margin was 0.19777 m squared, and maximum complete fuel bound was
0.18638 kg per vehicle. All three moving blackout commits again contained
the independent numerical endpoints. Gains remain declared candidate inputs;
every new observation, reference and finite horizon needs its own admission.
