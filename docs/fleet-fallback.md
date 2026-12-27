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
declared component uncertainty is already included once. It projects on the normals of
the faces. When these are not enough, it also projects on the line from the nearest
point of the component to the center of the chaser (`toward`). A chaser that passes an
edge diagonally is farther from the component along this line than along any face normal.

The pose source is injectable. `AnyProperTargetPose` analytically encloses
arbitrary proper target rotations for distant refuges. For use near the target,
`AttitudePoseBoundsProvider` takes a proved attitude flow (`proofs/attitude.py`). That
flow holds a polynomial nominal attitude $N$ and a proved angle $a$ that bounds the turn
from it to the physical attitude $R$. The product of a direction $n$ and a turned vertex
$Rv$ is $\lVert n\rVert\lVert v\rVert$ times the cosine $c$ of the angle between them. This
angle differs by at most $a$ from the one between $n$ and $Nv$, so

$$
 |n^\top Rv-n^\top Nv|\le \lVert n\rVert\lVert v\rVert
 \left(a\sqrt{1-c^2}+\tfrac12a^2\right).
$$

The projection of every vertex is widened by this amount. Widening the nine entries of the
matrix one by one also gives a bound, but it adds up errors that no single turn can have at
the same time. With an angle of 0.03 rad and random attitudes of Envisat, the bounds of the
projections exceed the farthest turned vertex by 2.3 cm in the median. Entry by entry it
would be 11.8 cm. The provider checks that the flow is proved, covers the queried window
and belongs to the same target, clock and frame.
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
the full global input uncertainty: every applied-input box must be at least as wide
on every axis as the actuator error that the fallback plans cover. The narrower, command-dependent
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

## Planning ahead of the motion

In the default mode the simulation waits while a plan is computed. With the study option
`planning_ahead_updates` = n, a plan gets the flight time of n updates instead, and the
fleet flies its stored plan meanwhile. `AheadPlanner` (`mission/ahead.py`) runs one job at
a time:

1. **Forecast.** The job uses the observations of the current update. The stored plan
   gives the reference state of each chaser n updates later.
   `FleetInitialSet.ahead` puts a box around it that is as wide as the box of the current
   estimate. The motion of the target until then is proved. Its rotation is proved
   until after the next job, because the navigation needs this in every hold.
2. **Plan and proof.** The optimizer plans from the centers of these boxes. The planner
   then proves a new fallback plan that starts there, follows the optimized path and ends
   in a retreat. The retreat may leave the path only n updates after the start or later,
   so the next plan can take over before it begins. The fuel left for the new plan is the
   current fuel minus the proved need of the stored plan until the start.
3. **Exchange.** When the fleet reaches the start,
   `FleetAdmissionRuntime.exchange` changes to the new plan if every check passes: the
   job was ready in time, the real observations lie in the entry region of the new plan,
   the bodies, clearances and error bounds are the same, and the fuel covers the plan.
   Otherwise the fleet stays on the stored plan.

The forecast is not a proof about the later state. Safety does not need one: the stored
plan is proved to its own end, and the check with the real observations decides whether
the new plan may start. A late or refused plan costs progress only. A refused job frees
the planner after the updates that it took, and the next update starts a new job. A late
job blocks the planner until its start.

A job starts inside the stored plan, so it must not run out. If the optimizer or the
proof refuses and the stored plan ends less than n updates after the start of the new one,
the same job proves a retreat that begins at once. If the stored plan ends even before a
usual job could finish, the job leaves out the optimizer and proves a retreat that starts
one update before that end. Only if that fails too does the stored plan end without a
successor. The runner then installs a plan from the current observations, as in the default
mode. The time of that proof counts as feedback, so the record then shows late commands.

All holds of this mode fly a stored plan. No performance hold is proposed. The optimized
path is part of each stored plan, so the fleet still follows the optimizer as long as
the next plan arrives before the retreat begins. The path covers one update less than the
horizon, so the horizon must be longer than n. The updates beyond n are the time that is
left for a second job after a refusal.

The laws of the stored plan track a smaller acceleration than a performance hold: 27,000
to 57,000 m/rad² per axis on the Envisat near its patches. The default deployment
reference allows 50,000 m/rad² for a scheduled move and as much again for the return
after a retreat. A mission in this mode therefore needs a slower deployment, set by
`reference_acceleration_m_per_rad2` in the `deployment` section of the study
([configuration](configuration.md)).

The simulation computes the job while the simulated clock stands still, and compares the
measured wall time with the proved lower bound of the flight time until the start. A
mission in this mode therefore depends on the speed of the computer, and its record
holds the time of every job (`planning_schedule.ahead_jobs`). The time of a job includes
the drag identification before it, because only the next plan uses its result. The
computing time of the holds does not delay them, but the record says which commands would
have been late ([timing](mission-readiness.md#computing-time-of-every-command)).

### Limits of a path that a stored plan will follow

The optimizer works with its own tubes and its own feedback. The stored plan that follows
its path puts a wider tube around it, 5 to 10 cm per axis near the target, and its law can
track only part of the acceleration of the thrusters. A path that the optimizer finds good
can therefore be one for which no stored plan has a proof. The fleet then flies its stored
retreat. A plan made ahead respects three limits (`PathLimits`, `mission/safety/limits.py`).
Near the target they are those of the narrowest law, which has a half-width of 5.3 cm.

**Room between two paths.** Two boxes with the half-width $w$ around the positions $p_i$ and
$p_j$ are at least $D$ apart if some unit vector $n$ satisfies

$$
n^\top(p_i-p_j)\ge D+2w\lVert n\rVert_1 .
$$

All chasers are planned at the same time, each against the expected positions $\bar p$ of
the others, so no chaser knows what the others will plan. For each pair and each node after
the first, $n$ is the direction in which the boxes around $\bar p_i$ and $\bar p_j$ are
farthest apart. Each chaser then gets half of the distance:

$$
n^\top p_i\ge n^\top\frac{\bar p_i+\bar p_j}{2}+\frac{D+2w\lVert n\rVert_1}{2},
\qquad
-n^\top p_j\ge -n^\top\frac{\bar p_i+\bar p_j}{2}+\frac{D+2w\lVert n\rVert_1}{2}.
$$

The sum of the two is the condition above, wherever each chaser is planned to be. These
half-spaces are linear, and the nonlinear distance constraint of the optimizer stays. $D$ is
the minimum distance plus 1 cm, because the proof of a window sees every pair a little
closer than it is. The distance asked for along $n$ is never larger than the one between
the expected positions or, less 5 mm, the one between the docking points at that node.
The stations of the Envisat patch are 1.50 m apart in one direction. Two tubes of 6 cm
leave too little room there when that direction lies diagonal to their axes. Two tubes of
5.3 cm always leave enough.

**Room to the target.** For each component and each node after the first, $n$ points from
the nearest point $s$ of the component to the expected position. The component lies behind
the plane through $s$, so

$$
n^\top p\ge n^\top s+D_t+w\lVert n\rVert_1+\gamma r
$$

keeps the tube $D_t$ away from it. $D_t$ is the distance that the proof requires plus 1 cm,
$\gamma$ the bound of the rotation error at the node and $r$ the distance of the farthest
vertex of the component from the center of mass. The right side never asks for more than
the expected position has.

**Acceleration.** The nominal input per axis stays below 85% of what the law can track, about
25,000 of 100,000 m/rad² near the target. The rest covers the polynomials through the planned
nodes, whose acceleration exceeded the planned one by up to 15%.

The limits only shape the plan. The proof still decides whether it is flown. Plans that start
at once have no such limits, because their retreat may leave the path at any node.

The limits come from the second mission of study `nonlinear-envisat-ahead-2026-12-26-v2`,
which [did not arrive](claims.md#two-earlier-missions-that-did-not-arrive). From its saved state at
update 1,014 the approach was flown again. These are development trials in which the
computing time counted as free. The first ones had no limit against the target, a
half-width of 6 cm and 1 cm instead of 5 mm between docking points:

| Approach from update 1,014 | Plans | Refused |
|---|---|---|
| As flown, without the limits, to update 1,077 | 5 | 1,029 and 1,077: two chasers too close |
| With room only, to update 1,183 | 13 | 1,085 and 1,183: acceleration above the limit of the law. 1,127: the optimizer diverged. 1,169: chaser 2 too close to the reflector of an antenna |
| With room and the limit of the acceleration, to update 1,155 | 11 | none |

Later trials went on from there. The docking point of chaser 2 lies beside the reflector of
the Ka-band antenna. At update 1,067 the proof found no separation between the two, and at
update 1,081 the optimizer found no plan. Four changes followed: the limits to the target,
a reserve for the rotation error [of each component](composite-approach.md), the
[projection on the nearest line](#whole-fleet-geometry) with the bound by one angle, and
the retreat of 3 m. From update 1,080 the outcomes were:

| Approach from update 1,080 | Plans | Refused |
|---|---|---|
| With the limits to the target, a half-width of 6 cm and 1 cm between docking points, to update 1,161 | 7 | 1,123: two chasers too close. 1,161: chaser 2 too close to the reflector, after 38 s |
| With a half-width of 5.3 cm and 5 mm | 12 | none. All eight chasers arrived at update 1,246, with a bound of 4.3 mm/s on the contact speed (limit 10 mm/s) |

The second trial needed no retreat of 3 m. This one and the screening against the target were
tried from a repetition of the first trial: its last plan was refused after 28 s without
them and accepted after 15 s with them. The trials flew with up to four other programs on
the same computer, so their computing times say little about the deadline.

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
   states that the optimizer has just planned. Exact quintics of at most three planning
   steps join the proved endpoint to a planned node with continuous position, velocity
   and acceleration. The planner tries the last planned node, then the middle one, and
   then a retreat that starts at once. Ordinary flight stays inside the tube of such a
   route, so one proof serves several updates. A plan prepared from a navigation estimate
   has no planned path and retreats at once. A plan that starts
   [after its observations](#planning-ahead-of-the-motion) has later departure nodes.
2. **Retreat.** The near and the far family differ here.
3. **Final hold.** It lasts 96 base holds near the target and 320 far from it.

The planned states are a proposal. Tracking, force, fuel, geometry and entry are proved
for the complete route.

**Near routes.** Parts of a tumbling target sweep past a point near it that is fixed in
space. A near retreat therefore turns with the target while it moves away
(`mission/safety/turning.py`):

1. Every chaser moves outward along its docking normal in the target's body frame, first
   by 1.5 m and in later routes by 3 m, and the fleet shares one tangent offset of 0 or 1 m. The fleet also fans out by a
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
of the axes. A half-width up to 0.057 m always suffices for this distance; the narrowest
law uses 0.053 m and keeps the rest for the motion of the stations. It tracks only about
29,000 m per rad squared, which cannot stop a chaser that is still coming in. Its gains
are chosen so that its inequalities also hold with 64 holds per update instead of 128.
Every chaser therefore gets the narrowest law that can track its own route. The search
repeats the routes without the narrowest law, then without the two narrowest, and so on.

The search combines the durations with 5 offsets and these choices of laws. If a departure
gives no plan with them, it repeats them with the longer way outward. An antenna beside a
station can sweep through the place where the shorter way ends. Then it adds the durations
of the study option `near_refuge_extra_holds` with the shorter way. The study option `near_feedback_subdivisions` divides each base
hold into shorter executed holds.

**Screening.** Three sampled values exclude a route before any proof: a reference
acceleration above the limit of the law, a distance between two tubes that is not above
the required one, and near the target the same for a tube and a component. The last one
uses the predicted attitude of the target. The proof of a window covers all its samples and
the predicted attitude, so it would refuse these routes as well.

**Far routes.** The order is:

1. Coordinated braking with $\Lambda=200$, $\omega=0.15$ m and $\phi=30$ m per rad. It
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
planned path the braking starts from the acceleration reached there. A law can track less
when the input limits are small. The targets are then reduced to 95% of what the law can
track, and the braking takes longer. These targets choose a proposal. They are never
thrust ratings or force certificates.

On every far route the fleet also spreads out. Each chaser moves away from the middle of
the fleet by 1.5 times its distance to it, along the same quintic as the shared
displacement. The chasers fly 1.8 m apart, so they end 4.5 m apart. This gives their tubes
[room to grow](#tubes-that-grow). The usual tubes need no more room than that. The fleet
therefore spreads less if its closest pair has more than 1.8 m, and not at all from 4.5 m
on. Laws that [start g times as wide](#tubes-that-grow) need g times this distance. No
chaser moves outward by more than 10 m in this way, because the laws could not track it.

Every law uses the global actuator error of the study, 300 m per rad squared by default,
and a sensing budget of at least 6.5 m per rad and a position error that depends on its
tube: 80 and 50 mm for the two laws far from the target and 30 mm near it. If 1.1 times the
present estimate is wider, that counts. The wide tubes accept these errors without
giving up any acceleration. If the estimate is too wide for every law, the plan
[starts with wider tubes](#tubes-that-grow). The budget may change from plan to plan, because
every observation is checked against the budget of the plan that uses it. The laws are listed in
`mission/safety/tracking.py`.

### Tubes that grow

Without measurements the navigation error grows. A tube of constant size has to accept the
largest error of the whole retreat, and near other chasers there is no room for such a
tube. The tubes of a plan therefore start narrow and grow along the retreat, while the
fleet spreads out.

**Scaling a law.** `TrackingLaw.scaled(g)` makes a tube $g$ times as wide:

$$
\omega\to g\,\omega,\quad \epsilon_p\to g\,\epsilon_p,\quad
\phi\to\sqrt g\,\phi,\quad \epsilon_v\to\sqrt g\,\epsilon_v,\quad
\Lambda\to\Lambda/\sqrt g,\quad \beta\to\beta .
$$

This is a change of the units of length and time that keeps every acceleration. In the
[inequalities](#exact-sufficient-inequalities) the terms $\Lambda\omega/\phi$,
$\Lambda(V_e+\epsilon_v)$ and $(\beta/\phi)\epsilon_s$ stay the same. The terms with the hold
width $\tau$ become smaller by $\sqrt g$. So a law that holds a reference still holds it after
the scaling, with a position error that is $g$ times as large. Only the bound $E$ of the
drift depends on the size of the tube, and each window computes it for its own tube.

**Changing the tube in flight.** A plan may change its law between two windows if the new
region contains the old one. For $\phi=\Lambda\omega$ this requires
$\phi+(\Lambda-\Lambda/\sqrt g)\,\omega\le\sqrt g\,\phi$, which is $2\sqrt g\le 1+g$ and always true.
`FleetFallbackPlan` checks the inclusion with exact numbers.

**Choosing the size.** `RefugeSearch` samples the route. From each time on, all tubes take
the largest factor of 1.25, 1.5, 1.75, 2, 2.5, 3, 3.5, 4, 5 and 6 that leaves 5 cm more than
the required distances for the rest of the route. If the proof of a window refuses its
tube, the window keeps the tube of the one before it. If the route is still refused, it is
tried once more without growth. The record lists the growth as `tube_growth`.

How long such a plan lasts without sensors is measured
[below](#how-long-a-stored-plan-lasts-without-measurements).

**Starting with a large error.** A plan that starts after a long time without measurements
has to accept a large error at once. The laws above accept at most 95 mm far from the target
and 65 mm near it. If none of them accepts the present error, `RouteFamily.laws` scales all of
them by the smallest factor with which one does. A factor of 1.5 is enough for 100 mm near
the target, with a tube of 150 mm, and a factor of 2 for 135 mm. The factors are those above
and six times each of them, so the largest is 36. Such a plan needs room between the
chasers, and the retreat before it has made that room. With a small error nothing changes.

### What a refusal costs

Before any proof, the planner drops a law that cannot hold even a resting reference and a
route that the screening excludes. The exact proof would refuse both.
`RefugePlanBuilder` then proves a route window by window. It proves the final hold first,
because most refused routes end too close to the turning target. A window starts wide (48
base holds near the target, 64 far from it). A refused window is halved down to 6 or 16
base holds before the route is given up. If the planned path itself is refused, no other
route with the same path and laws is tried. A route that ends outside the clock domain is
left out.

The record keeps every refused law, route and forecast with its reason. If every route is
refused, the planner raises `RefugeSearchRefusal` and nothing is installed.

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

### How long a stored plan lasts without measurements

When all sensors fail, navigation goes on with the commands alone, and the position error of
every chaser grows. The stored plan stays valid until this error exceeds the sensing budget of
its laws. At the start of a plan the budget is 30 mm near the target and 50 or 80 mm far from
it, and it grows with the [tubes](#tubes-that-grow).

Without measurements, every command follows from the last navigation boxes. The blind flight
can therefore be computed before it happens. `BlindRehearsal` in
`mission/execution/rehearsal.py` does this hold by hold:

1. The feedback of the stored plan gives the command $u$ at the midpoint of the box of each
   chaser.
2. The declared thruster errors give a box $U$ of the acceleration that this command can cause.
3. The nonlinear drift is bounded on the box $B$ of the chaser, not on the whole tube of the
   plan. This gives a narrow range $F(B)$.
4. The box moves through the hold of width $h$. With $a \in U + F(B)$ its ends are

$$
p^+ = p + h v + \tfrac{1}{2} h^2 a, \qquad v^+ = v + h a .
$$

The rehearsal ends before the first hold whose final box exceeds the sensing budget, or
whose command exceeds the input limits. Until then the proofs of the stored plan hold: each
chaser stays in its tube, and the tubes keep their clearance. This is a proof under the
declared bounds, not an estimate. It covers the retreat of the stored plan, and it needs no
measurement after the start.

The first table is from two runs of 61 updates with the usual sensors, one with constant and
one with growing tubes. The fleet is released 300 m from the target.

| Update | Largest velocity error at the start | Proved with constant tubes | Proved with growing tubes | Largest position error at the end |
| --- | --- | --- | --- | --- |
| 0 | 4.9 m/rad (5 mm/s) | 13.8 of 56.7 s | 56.7 of 56.7 s | 333 mm |
| 5 | 3.9 m/rad | 10.1 of 57.3 s | 57.3 of 57.3 s | 267 mm |
| 10 | 1.7 m/rad | 22.6 of 63.4 s | 62.5 of 62.5 s | 154 mm |
| 15 | 1.2 m/rad | 32.3 of 58.6 s | 57.7 of 57.7 s | 105 mm |
| 35 | 0.7 m/rad | 42.8 of 60.6 s | 58.6 of 58.6 s | 86 mm |
| 60 | 0.8 m/rad | 33.0 of 55.8 s | 63.4 of 63.4 s | 124 mm |

With growing tubes, all 13 rehearsals of the run reach the end of the plan. The fleet leaves
the carrier with a velocity known only to 5 mm/s, and this error becomes a position error of
0.3 m within a minute. A constant tube that accepts it would not fit between the chasers.

The second table is from saved states of complete flights. The first column of times belongs
to the stored plan of the saved state, the second one to the next plan with growing tubes. The
first state is 170 m from the target, and its stored plan is older: it allows for only 30 mm.
The other states are near the target.

| Saved state | Largest position error at the start | Constant tubes | Growing tubes |
| --- | --- | --- | --- |
| 18 times the range errors, update 302 | 16 mm | 6.5 of 55.8 s | 62.2 of 63.5 s |
| Reference mission, update 819 | 0.7 mm | 28.4 of 32.3 s | 36.1 of 36.1 s |
| Narrow camera, four chasers without a view of the target, update 841 | 14 mm | 16.5 of 30.3 s | 30.5 of 31.3 s |
| 18 times the range errors, update 828 | 10 mm | 13.1 of 35.2 s | 24.4 of 31.3 s |

So with the usual sensors the fleet can lose every sensor at any of the tested times and
still fly its complete retreat inside the proof. With much worse sensors the last seconds are
not proved.

The plan at update 61 was compared with the simulated truth for its whole length of 2,112
holds. The motion used at most 72% of the predicted boxes. With constant thruster errors at a
corner of their bounds, and a start at a corner of the box, it stayed inside them as well.

The study option `blind_rehearsal_updates` records the proved time in flight: after every so
many updates the mission rehearses the loss of all sensors, and `blind_rehearsals` in the
metadata of the approach keeps the results. A rehearsal took 2 to 8 s of computing far from
the target and about 20 s near it.

### New plans during an outage

The optimizer goes on during an outage, and each hold it flies must leave a stored plan
behind. That is the present plan as long as the fleet stays in its tubes. Otherwise the
planner proves a new one. A new plan starts with narrow tubes again. With measurements this
is enough, because the next measurements make the error small. Without them a new plan can be
much worse than the old one: 4 updates into an outage after the release, the newest plan was
proved for only 5.6 of its 57.5 s.

`OutageRehearsal` therefore asks before every new plan which chasers have no measured
position from the last 0.001 rad, which is one update. The plan is accepted only if it is
proved to its end for each of them without measurements. If it is not, the refusal names the
chaser whose error became too large, and the search goes on. Without measurements the error
grows with the thrust. The next routes are therefore those that ask for the smallest
acceleration of this chaser. A route is left out if its laws allow for no larger error of
the chaser at that point and it asks for no less acceleration.

This rule saves time but proves nothing. An earlier version left out every route that
allowed for no larger error, and in one of the states below it lost a retreat that the
complete search finds. The states follow from retreats that start 3.1 m from the center of
the target, and the time counts from the failure of all sensors:

| State | Complete search, processor time | This rule, processor time |
|---|---|---|
| 48.1 s | none found, 283 s | none found, 16 s |
| 50.0 s | retreat found, 39 s | the same retreat found, 8 s |
| 80.8 s | none found, 53 s | none found, 6 s |
| 100.0 s | none found, 55 s | none found, 5 s |

A position that follows from
[peers](nonlinear-navigation.md#a-chaser-that-loses-the-target-is-located-by-its-peers)
counts as measured. The rehearsal starts from boxes that are 5% wider than the
present ones, because the thruster errors of the next optimizer commands are not known yet.
If a plan is refused, the fleet flies the plan that it already has, and the optimizer tries
again in the next update.

A trial shows the difference. The fleet is released as in the reference case, and no chaser
gets any measurement from 5 to 55 s after the release.

| Version | Result |
| --- | --- |
| New plans accepted without a rehearsal | Stops 13.6 s after the release: the position error exceeds the budget of the newest plan |
| New plans rehearsed, without the 5% and with a first-order bound of the position | Stops after 22.4 s |
| New plans rehearsed as above | Flies on |

The second version stopped because navigation in flight lost 5.4 mm per update, while the
rehearsal expected 4.6 mm. Both now use the same
[bound of the position](nonlinear-navigation.md#interval-propagation-and-regional-residuals).

In the last version the largest position error grew to 0.28 m until the sensors came back,
and the first measurements reduced it to 10 mm. During the outage the optimizer flew 40% of
the holds and the stored plan flew the others. This carried the fleet 3.6 m further out.
After the outage the optimizer flew every hold. The smallest sampled spacing in the 80
updates of the trial was 1.79 m, and 1.3 m are required. This trial covers the outage only.
`config/outage-study.json` declares the complete mission as case `release-outage`.

Near the target the check changes when the fleet gives up. In the
[trials near the arrival](arrival-policy.md#further-attempts) it accepts the new plans of the
first 32 s of an outage. After that the fleet flies its stored retreat, and it comes back when
the sensors do. An arrival that is due within that time is not affected.

#### A retreat that lasts

The plan in use when the sensors fail was accepted with measurements, so it may itself end
early without them. `OutageRetreat` (`mission/outage.py`) therefore rehearses it as soon as a
chaser has had no measured position for one update. If the plan is not proved to its end, or
has less than two updates left, the fleet changes at once to a retreat that starts now and
lasts. The check is repeated after every update in which the optimizer flew. If no retreat of
any kind is proved to its end, the fleet takes the one with the longest proof, provided that
this is at least one update longer than that of its plan. Otherwise it keeps its plan and looks
again in the next update.

It matters that this happens early. All sensors of the two-chaser satellite fail 5 s after the
release. The table compares its stored plan with a new retreat from the same saved states.

| Time after the failure | Stored plan is proved for | A retreat that starts now is proved for |
|---|---|---|
| 0.8 s | 19.4 s | 58 of 58 s |
| 1.7 s | 18.4 s | 58 of 58 s |
| 3.7 s | 16.5 s | 58 of 58 s |
| 11.3 s | 8.8 s | 58 of 58 s |
| 17.1 s | 3.0 s | none found |

The same holds in four saved states of the eight-chaser fleet, if all sensors fail there. The
last column is the processor time of the search with its rehearsals.

| Saved state | Stored plan is proved for | A retreat that starts now is proved for | Search |
|---|---|---|---|
| Reference mission, 787.5 s | 28.9 of 33.2 s | 32 of 32 s | 27 s |
| 1.5 times the sensor errors, 808.7 s | 25.7 of 31.3 s | 27 of 27 s | 22 s |
| Narrow camera, 808.7 s | 17.5 of 31.3 s | 32 of 32 s | 48 s |
| 18 times the range errors, 290.3 s | 6.5 of 55.8 s | 67 of 67 s | 15 s |

A retreat can also be followed by another one, because it has spread the fleet out and the
next one can [start with wider tubes](#tubes-that-grow). In a computation without flight,
from the first state of the first table and with a new retreat every 40 s, the satellite
stayed proved for 376.7 s without any measurement. The position error grew to 2.8 m, and the
spacing from 1.8 to more than 109 m.

A trial on 2026-12-27 flew the satellite through such an outage, with a new plan in every
update and without any sensor from 5 to 155 s after the release. It covers 330 updates, and
each update could take as long as it needed. The optimizer flew a third of the holds in the
outage, the last of them after 79 s. Then the fleet flew its retreats. The position error grew
to 0.92 m, and the first measurements reduced it to 13 mm. From then on the optimizer flew
every hold. The spacing had grown to 12 m, reached 18.5 m after 179 s and was back at 1.80 m
after 242 s. At the end of the trial, after 317 s, the fleet was 126 m from the target. No
two chasers came closer than 1.798 m.

#### Leaving the target

A [near retreat](#order-of-the-routes) turns with the target, so that no part of the target
sweeps past a chaser. This needs more thrust the farther away the chaser is, and without
measurements the thrust error adds to the position error. After a few such retreats the error
is too large for the next one.

A fleet without measurements therefore first tries to leave a near target
(`LeavingRoutes`, `mission/safety/routes.py`). These are the far routes: the chasers brake,
move 2 m away from the target and drift apart until their tubes have room. They do not turn.
The [screening](#order-of-the-routes) with the predicted attitude of the target leaves out
the routes on which the target could sweep past a chaser, and the proof checks the rest as
always. If no such route is proved, the search goes on with the near retreats.

The table is a computation without flight. All sensors fail in a saved state near the target
and do not come back. A new retreat is [made ahead](#plans-made-ahead-of-the-motion) whenever
the timing rules ask for one, and each job counts as ready in time. The times say how long
the fleet stays proved. The first column is the earlier rule: only near retreats, and only
those that are proved to their end.

| Saved state | Near retreats only | Leaving first |
|---|---|---|
| Two chasers, 694.2 s, 3.1 m from the center of the target | 70 s | 348 s |
| Eight chasers, reference mission, 787.5 s | 89 s | 267 s |
| Eight chasers, narrow camera, 808.7 s | 41 s | 236 s |

At the end the position error is 1.4 to 2.3 m and the spacing 20 to 77 m. The fleet is then
40 to 60 m from the target.

#### Plans made ahead of the motion

When plans are [made ahead of the motion](#planning-ahead-of-the-motion), there is no time
for a rehearsal at the moment of the exchange. The job that makes the plan does it instead.
For the chasers without measurements it first flies the stored plan in advance to the start
of the new plan. The boxes at that point belong to the initial set of the new plan, and the
new plan is then rehearsed to its end. The 5% are not needed, because every hold flies a
stored plan. The time of the rehearsal belongs to the time of the job, so a plan that is not
ready in time is dropped as always. A plan whose job began before a chaser lost its
measurements has not been rehearsed for it. That job is dropped at once, the fleet stays on
the plan that it has, and a new job starts.

Each job also checks how long the stored plan is proved without the missing measurements. If
that is not until its end, or the end is less than 2n + m updates away, the job leaves out the
optimizer. It then proves [a retreat that lasts](#a-retreat-that-lasts), which is much
quicker. The retreat starts m updates later, or earlier if the proof of the stored plan ends
before. m is n, or a quarter more than the last retreat took if that is longer. A proof for
n + m updates after the start of the retreat is enough, because the next job follows.

On a slow computer a job with the optimizer can be late again and again, and little time may
be left for the retreat. After such a late job the planner therefore waits until less than
2n + m updates are left, and proves the retreat then.

If the proof of the stored plan ends and no retreat was ready in time, the runner proves one
from the present boxes, as in the default mode. The fleet would need this plan at once, so a
mission that uses it was not flown in real time.

Trials on 2026-12-27 flew the two-chaser satellite of `config/observer-ahead-study.json` with
plans made 12 updates, or 11.5 s, ahead. The first two cover 80 updates after the release,
or 76.9 s.

| Sensors that failed | Without this rule | With this rule |
|---|---|---|
| All, 5 to 55 s | Mission lost after 28.8 s | All 80 updates flown, position error up to 214 mm and back to 9 mm |
| Target sensor of one chaser, 5 to 55 s | Mission lost after 28.8 s | All 80 updates flown, position error up to 214 mm and back to 9 mm |

In the second row, the comparison flight rehearsed new plans only while no chaser was
measured. Its computing time counted as zero in both flights. With plans made in each update
the satellite also flew all 80 updates while one chaser had no target sensor.

A third trial of the same day covers 500 updates, with all sensors out from 5 to 155 s. It also
used the jobs without the optimizer, the wider first tubes and the straight return.

| Time after the release | Position error | Spacing | Distance to the target |
|---|---|---|---|
| Release | 5 mm | 1.80 m | 300 m |
| 58 s | 215 mm | 4.5 m | 302 m |
| 115 s | 484 mm | 11.3 m | 304 m |
| 155 s, the sensors return | 706 mm | 26 m | 306 m |
| 173 s | 3 mm | 27.0 m | 306 m |
| 231 s | 3 mm | 10.1 m | 286 m |
| 269 s | 5 mm | 1.82 m | 243 m |
| 481 s, the end of the trial | 1 mm | 2.58 m | 19.8 m |

No two chasers came closer than 1.799 m. During the outage no plan with an optimized path was
ready in time on the busy computer of this trial. The fleet flew its first stored plan to the
end and then two retreats. The first of them had been made ahead. The jobs for the second were
1.3 and 7.5 s late, so the runner installed it from the current boxes, as in the default mode.
Since then the planner waits after a late job, and rehearsals are quicker. The first 185
updates were flown again with both changes. Three retreats after each other were then made
ahead, in 8.3 to 8.8 s of the 21 s that each of them had.

The errors that a plan allows for are small near the target, and a rehearsal is long there.
Before these additions, two trials lost the mission near the arrival, which is due after
694 s. With them, a complete mission survived the longer of the two outages.

| All sensors failed | Before | Now |
|---|---|---|
| 655 to 700 s | Mission lost 40 s after the failure | Not flown |
| 674 to 760 s | Mission lost 65 s after the failure | Mission completed, arrival after 924 s |

During this outage the fleet entered two retreats, 31 and 57 s after the failure. The position
error grew to about 0.2 m, and the fleet moved from 2.8 to 7 m from the center of the target.
No later job found a further retreat. When the stored plan ended, 84 s after the failure, the
fleet entered a plan that was not proved without measurements, and the sensors returned 2 s
later. This trial still used the earlier rule for the routes that are left out, so it does
not show whether a retreat existed. The fleet then came back and arrived 17 mm or less from
its goals. No two chasers came closer than 1.559 m, and none came closer than 0.289 m to the
target.

The fleet now [leaves the target first](#leaving-the-target). Two trials of the same day flew the
approach again with this change, from the saved state of 694.2 s, 20 s after the failure:

| All sensors failed | Flown without measurements | Largest position error | Retreats in time | Result |
|---|---|---|---|---|
| 674 to 760 s | 86 s | 0.15 m | 2 of 2 | Arrival after 930.9 s |
| 674 s to the end | 274 s | 1.15 m | 7 of 7 | Flight ended, because the rotation of the target was no longer proved |

In the first trial the fleet moved up to 8.8 m from the center of the target. All 15 jobs after
the outage were in time as well, and no two chasers came closer than 1.59 m. In the second trial
it was 30 m from the target at the end, and its last plan was still proved for 23 s. Navigation
also needs a proved prediction of the target's rotation, and its uncertainty grows without
measurements. After 274 s the angular acceleration in this prediction exceeded the declared
bound. Without the routes that leave the target, the same endless outage ended the flight
87.5 s after the failure.

`config/observer-outage-study.json` declares the two long outages of this section as complete
missions. The one near the arrival
[completed](claims.md#the-same-satellite-without-any-sensor-near-the-arrival) before the fleet
learned to leave the target first.

## Evidence boundary

The recorded central mission used this planner ([claims and records](claims.md)). The bounded
studies of its earlier versions are in the [history](history.md#fallback-studies-of-october-2026).
Near-patch refusal remains a refusal until a complete same-context route, holding interval
and geometry certificate are actually admitted.
