# Carrier deployment and compact free flight

The current 300 m Envisat mission uses `NonlinearMissionRunner`. Eight chasers start
in one separated payload-sized cluster and follow component-aware routes to assigned
attachment patches. Before each motion they need a nonlinear admission of the whole
fleet and a finite fuel-backed backup. See the
[sensed mission](nonlinear-mission.md).

`CarrierTransferReference` blends their common centre in the commanded
reference-orbit frame before the proximity routes begin. In this composition
the historical `center_lvlh_m` field names reference-frame coordinates, not the
physical local-vertical local-horizontal (LVLH) frame of the perturbed target. The
distant centre is never multiplied
by target rotation. At release only the small local dispenser offsets rotate; the
close-route centre joins the rotation as the transfer progresses. So release does
not acquire a spurious velocity of the spin rate times 300 m.

Let $C$ denote the distant reference-frame centre, $c$ the close-route
body-frame centre, $\delta_i$ a fixed dispenser offset, $R(q)$ the observed
target preview's body-to-reference rotation, and $s(q)$ a quintic progress
function over the declared transfer duration. The parallel reference is

$$p_i=(1-s)C+R(q)(sc+\delta_i).$$

Both derivatives of $s$ vanish at each end. Position, anomaly velocity and
acceleration therefore join the delayed body-frame proximity routes
continuously. Pair differences are $R(q)(\delta_i-\delta_j)$, preserving the
release rings' reference spacing. This does not prove target clearance or
control feasibility: all eleven components, actual controls and continuous
swept admission remain binding for every executed hold. The displayed carrier
is initial release context; launch and mechanical ejection are not simulated.

## Component-aware release

`CompositePatchDeployment` (`mission/approach/deployment/component.py`) turns the
payload cluster into per-chaser start states and staged routes to the assigned
attachment patches. It uses `CarrierTransferReference` for the carrier transfer and
the same quintic progress for each route segment. It keeps every pair of reference
points beyond the configured minimum spacing. The release pitch is that spacing
plus twice the reference tube radius plus a buffer, and the buffer must be
positive. The study derives the buffer from `release_pitch_m`, so it refuses a
pitch that is too small. The deployment refuses a carrier cluster that touches an
inflated component and a route that its search cannot find. It never expands the
launch radius or reduces the minimum spacing to repair a requested packing. The
reference geometry is a proposal: input bounds, ancillary reserves, tubes, pair
constraints and target exclusion remain with the planner and the admission layer,
and no deployment geometry certifies them.

The cluster is a staggered ring around the release direction. Even chasers stand
on one ring and odd chasers on a second ring above it, turned by half a step.
Every chaser is one release pitch from its neighbours and all have the same
distance from the axis: 1.273 m for eight chasers at 1.8 m pitch. The release
direction is `release_direction_body` when it is declared. Otherwise it is the
target's initial spin axis, on the side that faces the carrier. A target without
spin uses the normal of its first attachment patch.

A reference that turns with the target needs an acceleration of the squared turn
rate times its distance from the spin axis. On that axis the distance is small
and equal, so the transfer and the wait before a route cost every chaser nearly
the same. A chaser that stops at its waiting point also stays clear of the
turning target.

Reference input from release to the staging points of the Envisat study, computed
on 23 December 2026 from the reference kinematics and the controller's orbital
model. These values are not flown.

| Release | Smallest / largest effort, first 9 updates | Largest effort ((m/rad^2)^2 rad) | Jain index | Largest delta-v (m/s) | Total delta-v (m/s) | Staging (rad) |
|---|---|---|---|---|---|---|
| Square grid beside the spin axis (study v11 and older) | 0.02 | 2.67e8 | 0.958 | 13.6 | 85.7 | 0.936 |
| Staggered ring on the spin axis | 0.83 | 5.65e7 | 0.997 | 4.3 | 32.0 | 0.760 |

## Patch matching

`CompositeAttachmentPlanner` matches chasers to patches by the smallest summed
route length. These lengths ignore the other chasers. The sequential plan then routes
one chaser at a time around its stationary peers. So final lengths can exceed the matched
ones.

A route that passes close to a standing chaser leaves no room for the tubes of a
[fallback plan](fleet-fallback.md). The planner therefore first tries two simple routes:
the straight line, and a flight at constant height above the patch followed by the descent
along its normal. It takes the first that stays clear of the target and passes every
standing chaser at more than the minimum spacing plus twice `fallback_tube_radius_m`
(0.11 m by default, 1.52 m in total). A chaser without such a route takes the shortest
one that keeps the normal reference spacing. Chasers with room go first, then the shorter
route.

## Return after a fallback

A fallback moves the fleet away from its reference. The performance controller follows a
nearby reference well, but it closes a remaining distance with a time constant of about
1 rad (16 minutes), because its position and velocity weights are equal in these units.
With a fixed schedule one interruption could therefore stop the approach.

At the start of every update before docking, the mission compares the nominal position
of each chaser with its reference. If one is further away than `return_distance_m`
(0.04 m by default), `CompositePatchDeployment.rejoin` starts a new reference at the
present states:

- During the carrier transfer, the schedule stays. The offset of each chaser in position
  and velocity fades to zero as a quintic, so the fleet catches up with the schedule. The
  mean offset keeps the axes of the orbit frame. The rest turns with the target, as the
  cluster does. In fixed axes the chasers would cut across the turning cluster: two
  chasers released 1.8 m apart would come within 1.56 m of each other.
- After a long time without measurements the chasers can be far apart. An offset of length
  $r$ that turns with the target at the rate $\omega$ needs the acceleration $\omega^2r$ for
  the turn alone. If this is more than half of the acceleration limit during the transfer,
  each chaser flies straight to the place that it has in the cluster at the arrival. It gets
  there with the velocity and acceleration of that place. The arrival is the earliest of
  17 within one turn of the target for which all pairs stay clear on the way. The mean
  offset fades on its own, because the fleet can be far behind its schedule by then.
- After the transfer, a small offset fades to zero in the same way and turns with the
  target. The schedule stays. If a chaser is further away than `rejoin_distance_m` (0.1 m
  by default), all chasers return together. They can return to the schedule as it is now,
  or as it was when a chaser started one of its segments. In the second case the rest of
  the schedule starts later. The mission checks 65 samples of each return. Every chaser
  must stay outside the enlarged components of the target. A pair needs the room for two
  fallback tubes. Where it has less at the start of the return or on the schedule, it may
  come 2.5 cm closer than there, but never closer than the normal reference spacing. Of
  the returns that pass, the fleet takes the one after which it is staged first.
- If no joint return passes, chasers away from their staging points get new routes from
  where they are, one after the other. The velocity that they still have fades to zero. If
  the search finds no routes, the fleet returns to the present schedule instead.
- Docking starts only after the return has ended.

The speed and acceleration limits of the reference also limit the return, on top of the
schedule. The record keeps every change under `deployment.rejoins`. Like the routes, the
return is a proposal: every hold still needs its own admission.

In the recorded approaches without a fallback, the largest distance from the reference
was 0.024 m, so nothing changes there. Development runs show the difference that a return
makes. The last row is about the joint return, the others are about new routes:

| Run | Before | With the return |
|---|---|---|
| Upper stage with patches 1.8 m apart, from update 1055 | The fleet closed 1.8 m by about 2 mm per update | All chasers at their staging points after 38 updates, docking started, 17 mm from the docked state after 145 updates; no fallback hold |
| Two-chaser satellite with input limits of 64,000 m/rad², from update 248 | 68.8 m behind the schedule, with fallback holds in every update since 124; the stored plan ran out at update 261 | Back on the schedule at update 420, 3 mm away; no fallback hold. The far braking limited to its law was part of this change |
| Envisat with eight chasers, retreats near the stations | The recorded mission changed its schedule seven times, with routes one after the other. Together they moved the time at which the fleet was due at its staging points by 405 updates | In a trial from update 1,014, a return from 1.4 m took 61 updates and moved this time by 6 updates. A return from 3.3 m took 69 and moved it by 50 |

The straight return was compared with the turning one for the two-chaser satellite, at rest
28 m apart after 150 s without sensors. It turns at 2.4 deg/s, and the acceleration limit is
20,000 m/rad². The turning return would take 166 s, let the chasers drift to 44 m from each
other first, and need 40,100 m/rad². The straight one takes 119 s, never exceeds the 28 m, and
needs 9,400 m/rad². In a trial with [plans made ahead](fleet-fallback.md#plans-made-ahead-of-the-motion) after such
an outage the straight return brought the spacing from 27 m back to 1.8 m in 93 s.

The satellite run also shows a limit. From update 424, 24 m from the target, its renewals
were refused again. With 64,000 m/rad² the tracking laws for the near region can hardly
brake ([what the input limits must cover](configuration.md#current-evidence)). A return
cannot replace that authority.
