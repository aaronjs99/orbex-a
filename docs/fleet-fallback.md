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

$$
 p'=v,\qquad v'=F(q,p,v,\theta)+u+\epsilon_u.
$$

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

$$
 T(q)=\{|e|\le\omega,\ |s|\le\phi\},\qquad
 V_e=\phi+\Lambda\omega.
$$

At the actual sample, with bounded measured p_m,v_m, evaluate and hold

$$
 u_k=r''_k-\widehat F(q_k,p_m,v_m)
       -\Lambda(v_m-r'_k)
       -\beta\,\operatorname{sat}((v_m-r'_k+\Lambda(p_m-r_k))/\phi).
$$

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

$$
 E=W+\epsilon_F+\eta+\tau L_q
   +L_p(\epsilon_p+\tau(V_r+V_e))
   +L_v(\epsilon_v+\tau D_v),
$$

$$
 D_w=\min\{D_v+A_r,\ E+\delta_a+\tau J
                   +\Lambda(V_e+\epsilon_v+\delta_v)+\beta\},\quad
 D_s=D_w+\Lambda V_e,\quad
 \epsilon_s=\epsilon_v+\delta_v+\Lambda(\epsilon_p+\delta_p).
$$

It verifies, using exact rational comparisons,

$$
 \Lambda\omega-\phi\ge0,
$$

$$
 D_v-[A_r+\delta_a+\Lambda(V_e+\epsilon_v+\delta_v)+\beta+E]\ge0,
$$

$$
 \beta-[E+\delta_a+\tau J
       +\Lambda(\epsilon_v+\delta_v+\tau D_w)
       +(\beta/\phi)(\epsilon_s+\tau D_s)]\ge0.
$$

The complete evaluated command range, including all error budgets, must lie
inside the hardware input interval. The full true and sensor-expanded tubes
must lie inside the supplied nonlinear model domains.

The second bound on relative acceleration retains the cancellation of the
held reference acceleration. In
$e_v'=F-\hat F+\epsilon_u+(\hat r''_k-r''(q))
-\Lambda(\hat v_k-\hat r'_k)-\beta\operatorname{sat}(\hat s_k/\phi)$,
the four terms are bounded respectively by $E$,
$\delta_a+\tau J$, $\Lambda(V_e+\epsilon_v+\delta_v)$, and
$\beta$. Both relative-acceleration bounds hold before the hypothetical
first exit, so their componentwise minimum is valid. The first bound,
$D_v+A_r$, applies where it is the tighter one. The separate absolute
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

$$
 \operatorname{distance}^2\ge g^2/(n^T n).
$$

The checker first compares the exact AABB distance with the required separation,
which is the physical radius plus clearance. It uses the projections of a
component only when the AABB distance is not enough. It keeps the largest bound
and stops at the first one that proves strict separation. The projections retain
free space next to a tilted component face that an AABB fills.
`CompositeOccupiedBoundsProvider` projects every exact expanded vertex, so
declared component uncertainty is already included once.

The pose source is injectable. `AnyProperTargetPose` analytically encloses
arbitrary proper target rotations for distant refuges. For use near the target,
`AttitudePoseBoundsProvider` takes a proved attitude flow (`proofs/attitude.py`). That
flow holds a polynomial nominal attitude and a proved angle that bounds the turn from it
to the physical attitude. Each rotation entry is the cosine of an angle between two
axes, so the entry of the nominal matrix is widened by that angle and limited to
[-1, 1]. The provider checks that the flow is proved, covers the queried window and
belongs to the same target, clock and frame.
Future numerical attitude previews never supply occupied admission bounds.

Repeated interval queries cache only continuous proof payloads. A plan, controller,
oracle or reference route is written once: an assignment after its constructor raises
an error (`common/immutability.py`). A certificate is a frozen dataclass, which refuses
an assignment too. The identity of each is therefore computed once, and no lookup hashes
it again. The nested model and request dictionaries of a flow certificate must not
change after construction, because its identity covers them. Cache entries and retained
query windows are bounded.

`RefugeSearch` (`mission/safety/search.py`) proves a finite list of routes one after the
other and returns the first one with a complete proof. Success requires initial-box
entry as well as every invariant, component, peer, force and fuel check. The search never
runs at the failure boundary: a plan is installed before it is needed.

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

Each fallback command must fit one installed feedback segment. It must not last longer
than the maximum hold of any controller in that segment. The executor ends such a hold at
`plan.segment_at(q).end` at the latest. This preserves the maximum-hold inequalities.
A performance hold has its own proof over its complete width. It lasts one feedback
substep and is not limited by the segments of the stored plan.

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

`ProspectiveFleetEndpoint.from_flows` in `orbexa.mission.safety.endpoint` describes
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

- If every chaser starts inside the near radius, the planner searches the near routes.
  Otherwise it searches the far routes. Both are described below.
- If no route under test comes closer than the near radius, the geometry uses the
  all-proper-attitude component enclosure.
- Otherwise the geometry of the whole fleet uses the observed target attitude. The
  planner continues the current observed pose and rate from their real observation clock
  across the proposed hold and the complete route. The witness retains the target flow
  from the projected endpoint and the one that the attitude flow uses.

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

## Same-time peer geometry

Fallback polynomial references retain their common exact clock. For each pair,
the geometry proof subtracts the position polynomials before applying an exact
Bernstein convex hull on every shared piece/window. With p_i=r_i+e_i and
|e_i|<=omega_i, the resulting relative-position enclosure is

$$
 [r_i(q)-r_j(q)]+[-(\omega_i+\omega_j),\omega_i+\omega_j].
$$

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

### Order of the routes

A route has up to three parts: the planned path, a retreat and a final hold at a fixed
point (`mission/safety/{path,routes}.py`).

1. **Planned path.** A plan prepared for the end of a performance hold first follows the
   states that the optimizer has just planned. One exact quintic per chaser joins the
   proved endpoint to a planned node with continuous position, velocity and
   acceleration. The planner tries the last planned node, then the middle one, and then a
   retreat that starts at once. Ordinary flight stays inside the tube of such a route, so
   one proof serves several updates. A plan prepared from a navigation estimate has no
   planned path and retreats at once.
2. **Retreat.** The near and the far family differ here.
3. **Final hold.** It lasts 96 base holds near the target and 320 far from it.

The planned states are a proposal. Tracking, force, fuel, geometry and entry are proved
for the complete route.

**Near routes.** Parts of a tumbling target sweep past a point near it that is fixed in
space. A near retreat therefore turns with the target while it moves away
(`mission/safety/turning.py`):

1. Every chaser moves 1.5 m outward along its docking normal in the target's body frame,
   and the fleet shares one tangent offset of 0 or 1 m. The fleet also fans out by a
   tenth of each chaser's distance to its middle. A chaser that is still coming in gets
   the additional way that it needs to stop gradually, but no closer than 1.5 m above the
   lowest chaser. The move takes 480, 642, 800 or 1024 base holds. Quintics of 48 base
   holds follow it in the reference frame.
2. Every chaser stops turning within 336 base holds. The final hold follows at the point
   reached.

The turning comes from a torque-free prediction that starts at the estimated attitude and
body rate. It only shapes the proposal. The proof checks the exact quintics against the
proved attitude of the target.

**One law per chaser.** The tube of a law is a box on the fixed reference axes. Two
stations 1.5 m apart must keep more than 1.3 m between their boxes. A half-width of 0.06 m
leaves less than that when the turning target brings their direction close to a diagonal
of the axes. A half-width of 0.05 m always suffices, but its law tracks only about
27000 m per rad squared, which cannot stop a chaser that is still coming in. Every chaser
therefore gets the narrowest law that can track its own route. The search repeats the
routes without the narrowest law, then without the two narrowest, and so on.

The search combines the durations with 5 offsets and these choices of laws. If a departure
gives no plan with them, it adds the durations of the study option
`near_refuge_extra_holds`. The study option `near_feedback_subdivisions` divides each base
hold into shorter executed holds.

**Screening.** Two sampled values exclude a route before any proof: a reference
acceleration above the limit of the law, and a distance between two tubes that is not
above the required one. The proof of a window covers all its samples, so it would refuse
these routes as well.

**Far routes.** The order is:

1. Coordinated braking with $\lambda=200$, $\omega=0.15$ m and $\phi=30$ m per rad. It
   brakes the shared motion and the relative motion of the fleet separately. The common
   duration is also tried at 9/10, 4/5 and 2/3 of its first value, because a slow common
   stop can run into a target component that a shorter stop avoids.
2. Independent braking of every chaser with the same tube and a target of 60000 m per rad
   squared.
3. Independent braking with $\omega=0.12$ m and $\phi=24$ m per rad, with targets of
   60000 and then 63000 m per rad squared.

`mission/safety/braking.py` separates each initial velocity into the fleet mean and the
difference from that mean. The shared velocity is eased to zero over the common duration
and the differences over a shorter or equal relative duration. A shared outward
displacement of 2 m cancels in every peer difference. Targets of 50000 for the common and
10000 for the relative braking, in m per rad squared, choose the durations. Durations
are whole multiples of 64 base holds, and the common one is at least 1600 holds. After a
planned path the braking starts from the acceleration reached there. These targets choose
a proposal. They are never thrust ratings or force certificates.

Every law uses the global actuator error of 300 m per rad squared and a sensing budget of
at least 30 mm and 6.5 m per rad, or 1.1 times the present estimate if that is wider. The
laws are listed in `mission/safety/tracking.py`.

### What a refusal costs

Before any proof, the planner drops a law that cannot hold even a resting reference and a
route whose sampled acceleration its laws cannot track. The exact proof would refuse both.
`RefugePlanBuilder` then proves a route window by window. It proves the final hold first,
because most refused routes end too close to the turning target. A window starts wide (48
base holds near the target, 64 far from it). A refused window is halved down to 6 or 16
base holds before the route is given up. If the planned path itself is refused, no other
route with the same path and laws is tried. A route that ends outside the clock domain is
left out.

The record keeps every refused law, route and forecast with its reason. If every route is
refused, the planner raises `RefugeSearchRefusal` and nothing is installed.

### Bounded studies of earlier versions

The study below and the replays under [Evidence boundary](#evidence-boundary) used the
planner before it followed the planned path. Their tubes and braking formulas are
unchanged.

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

## Evidence boundary

The studies in this guide ran outside the repository, and their records are not part
of it. The initial study qualification used all Envisat components, eight 130 kg
finite bodies at 300 m, real nonlinear interval drift, exact C2 reference bounds,
30 mm/6 m per rad sensing budgets and 300 m per rad squared actuator error. (The
planner itself declares at least 30 mm/6.5 m per rad for every law.) The study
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
