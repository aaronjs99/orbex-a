# Carrier deployment and compact free flight

The current 300 m Envisat mission uses `NonlinearMissionRunner`: eight buses
start in one separated payload-sized cluster, follow component-aware routes to
assigned attachment patches, and require global nonlinear fleet admission and
a finite fuel-backed backup before motion. See the [sensed mission](nonlinear-mission.md).

`CarrierTransferReference` blends their common centre in the commanded
reference-orbit frame before the proximity routes begin. In this composition
the historical `center_lvlh_m` field names reference-frame coordinates, not
the perturbed target's physical LVLH. The distant centre is never multiplied
by target rotation. Only the small local dispenser offsets rotate, so release
does not acquire a spurious angular-rate times 300 m velocity.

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
attachment patches. It blends the cluster with the same quintic progress used by
`CarrierTransferReference`, keeps every pair at or beyond the configured minimum
spacing, and refuses a cluster or route that cannot satisfy it. It never expands
the launch radius or reduces the minimum spacing to repair a requested packing.
The reference geometry is a proposal: input bounds, ancillary reserves, tubes,
pair constraints and target exclusion remain with the planner and the admission
layer, and no deployment geometry certifies them.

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

## Patch matching and route equity

`CompositeAttachmentPlanner` matches chasers to patches with a `PatchMatching`
policy (`mission/rendezvous/matching.py`), selected by
`CompositeDeploymentOptions.attachment_matching`.

- `total` (default) minimizes the summed route length.
- `equitable` first minimizes the longest route any chaser flies, then the
  summed length among those matchings.

Both use the same pre-matching lengths, which ignore the other chasers. The
sequential plan then routes each chaser around its stationary peers, so final
lengths can exceed the matched ones.

Reference-route lengths for the Envisat study release, computed on
29 November 2026 from the planner alone. These are geometric reference
lengths, not flown trajectories or fuel.

| Policy | Total (m) | Longest (m) | Spread (m) | Jain index |
|---|---|---|---|---|
| `total` | 91.90 | 14.01 | 4.95 | 0.962 |
| `equitable` | 90.21 | 12.97 | 3.53 | 0.985 |

Here the equitable matching is also shorter in total after sequential routing,
because the pre-matching lengths that `total` minimizes do not include the
detours around peers. That is one geometry; it is not a general result. The
default stays `total`, so existing runs keep their assignment.
