# Continuous safety for a composite spacecraft

The occupied target is the union of every component in the explicit
`SpacecraftGeometry`. For Envisat these are the main bus, the solar array and its
yoke, the radar antenna (ASAR) and its mount, the Ka-band mast and reflector, three
payload envelopes and the interface ring enclosure. All of them participate in
exclusion. The target also has a bounding sphere. Its radius sets the camera scale of
the Studio and the standoff distance of the default reference policy
(`MissionReferencePolicy`), which the Envisat deployment replaces. The sphere never
replaces that union. Unsupported geometry refuses admission.

The Envisat asset in `config/spacecraft/envisat.json` combines published
dimensions and mass properties with separately identified layout, articulation
and modeling assumptions. Its provenance and uncertainty are part of the
geometry identity. The uncertainty of each component is a declared radius of this
study, not a measured flight interval. It does not establish the unknown articulation,
deformation and damage of the real spacecraft. The certificates are conditional on the
complete occupied geometry actually satisfying the declaration.

## Whole-hold separation

For component `k`, let `V_k` be its exact expanded body-frame vertices and
`C_k=conv(V_k)` their convex hull. The geometry class already includes the declared
dimension/placement uncertainty of the component in those vertices, equally in every
direction, and a correction for the finite precision of the component frame. The
proof layer does not add that uncertainty a second time.

Let `R(q)` be the true common rotation from the body frame to the orbital LVLH frame
(local vertical, local horizontal) and `c(q)` the target-frame origin. Let `M` be the
evaluated rotation at the exact hold start, with operator error at most `epsilon_R`.
Let `L_R` and `L_c` bound relative angular speed and origin translation speed per
anomaly throughout the hold. A segment ends at anomaly offset `tau`. Its rotation
discrepancy is bounded by

```
delta_R = min(2, L_R*tau) + epsilon_R.
```

The component radius `rho_k` is an outward bound on
`max(v in V_k) ||v||`. It includes an appendage's offset from the target's center of
mass (COM); an offset solar array is not treated as rotating only about its own
center.

Let `B_p` enclose the chaser COM over the complete continuous flow segment,
`B_c` enclose `c` at the hold start, `r` be the physical bounding radius of the
chaser body, and `d` the requested clearance. For any nonzero separating normal `n`,
the following strict inequality proves exclusion of the entire chaser body from
this component over that complete segment:

```
inf n·(B_p - B_c) - max(v in V_k) n·M*v
    - ||n||*(r + d + rho_k*delta_R + L_c*tau) > 0.
```

The support maximum and box projection are exact rational calculations.
Arb interval arithmetic encloses the normal/component norms and the final margin;
only a strictly positive interval grants admission. Candidate normals can come from
numerical closest points, from component or world axes, or from the caller, because
their final support and margin are independently proved. An unsuccessful search means
`UNRESOLVED`; it does not establish a collision or physical infeasibility.

Every segment of every flow must pass for every component. Peer exclusion
separately checks every overlapping pair of continuous flow partitions with
their finite body radii, clearance and prescribed minimum center separation.
Flow coverage, exact common clocks and the frame are checked before geometry, and
the certificate records the fingerprint of every flow. Missing segments or
missing/unproved flows cannot pass.

`RotatingCompositeBounds` carries the complete geometry, evaluated matrix,
matrix-error budget, rates, center box and frame/scope. Its geometry identity
is serialized in the collision certificate. `CompositeSweptCollisionGuard` rejects
any target bounds that are not `RotatingCompositeBounds` and binds every certificate
to the geometry fingerprint. The proof of a geometry with a changed or removed
appendage therefore has a different identity. The matrix belongs to the exact hold
start. If the pose is evaluated at a slightly different clock value, the caller must
include the rotation over that difference in `orientation_matrix_error`.

### Rotation rate

`RotatingCompositeBounds` takes the whole-hold relative angular rate as a
declared input. `PhysicalTerminalRunner` supplies the largest rotation-rate
bound of its terminal controllers and a declared matrix error. The terminal bounds
builder derives that rate from the spin bound in the next section. The nonlinear
mission does not build `RotatingCompositeBounds`. Its
`CompositeOccupiedBoundsProvider` encloses every component vertex with
rotation-entry boxes from the Arb attitude flow (`AttitudePoseBoundsProvider`)
or, for distant refuges, over all proper rotations (`AnyProperTargetPose`).
A declared rate is an assumption of the caller, and a derived rate does not
certify the accuracy of a numerical attitude integrator.

## Reference clearance and terminal tracking

`CompositeTerminalGeometry.point_separation(point_body)` proves distance from
a body-fixed reference point to every component using the same exact supports.
For each part, a positive normalized support gap lower-bounds the Euclidean
distance. The minimum of those part bounds lower-bounds distance to the entire
union. A common true rigid rotation preserves these distances over the whole
terminal interval. The caller's solid-position error is then reserved, and the
terminal inequalities erode the remaining distance by the complete position
tube, the chaser body radius and the clearance.

`CompositePhysicalTerminalBoundsBuilder` in `orbexa.control.terminal.composite` uses
that service. It records its own method name, the geometry fingerprint and the distance
evidence of every component. It replaces only the target distance and the spin bound of
the cylinder builder `PhysicalTerminalBoundsBuilder`. It keeps the held controller, the
orbital interval derivatives, the uncertainty prior, the sensing and evaluation error
bounds, and the inequalities for inward motion, input limits and whole-set tolerances.
The inherited cylinder dimension fields are inactive compatibility data in this
subclass; no composite proof uses them. The guide `physical-terminal.md` describes these
bounds and the related builder for midpoint feedforward.

The composite spin comparison uses the fixed physical inertia tensor `J`.
Let `j_min` lower-bound its smallest eigenvalue, `E=omega^T J omega/2` be its
rotational energy and `V=sqrt(2E/j_min)`. Let `tau_max` bound the gravity-gradient
torque throughout the analytical orbit interval, and `T` bound physical time
from the entry event, including the expanded reference-query interval. Then

```
||omega|| <= V,
|dV/dt| <= tau_max/j_min,
||omega(t)|| <= sqrt(Q_entry_upper/j_min) + (tau_max/j_min)*T.
```

Here `Q_entry_upper` is an Arb upper enclosure of `omega^T J omega` over the
explicit entry-spin box, including off-diagonal inertia. The absolute comparison
also covers backward query displacement; positive regularization establishes
the zero-energy limit without dividing by zero. The torque bound is
`tau_max <= 3*mu*(j_max-j_min)/(2*r_min^3)`. Additional environmental/control
torques require their own valid bounds; they are not silently included.

The builder also computes the scalar first-exit spin bound of the cylinder builder.
That bound comes from a quadratic inequality. For a spacecraft whose principal moments
of inertia differ strongly, the inequality can have no valid solution; the energy
bound still exists. If the scalar bound is proved and is smaller, for example on a
short window, the builder uses it. The record contains both results and the selected
one. The spin bound does not ensure feasibility of the subsequent input or
held-feedback inequalities; those can still refuse.

## Runtime and source binding

Run this example in the root folder of the repository. It proves the distance of one
body-fixed point from the whole target, and then checks one complete hold of a chaser.

```python
from orbexa.common.intervals import IntervalBox
from orbexa.models.geometry.composite import SpacecraftGeometry
from orbexa.proofs.geometry import (
    CompositeSweptCollisionGuard,
    CompositeTerminalGeometry,
    RotatingCompositeBounds,
)
from orbexa.proofs.reachability import (
    HeldInputRequest,
    OrbitalModelBounds,
    ValidatedFlowEncloser,
)

geometry = SpacecraftGeometry.from_json("config/spacecraft/envisat.json")

# A point 0.85 m above one attachment patch, in the target body frame.
patch = geometry.attachment_patch("bus_upper_01")
point = [p + 0.85 * n for p, n in zip(patch.point_body_m, patch.normal_body)]
clearance = CompositeTerminalGeometry(geometry).point_separation(point)
print(clearance.status, float(clearance.distance_lower))

# One hold without input, 30 m radially above the target (state in m and m/rad).
request = HeldInputRequest(
    initial_state=IntervalBox.from_center_radius((0, 30, 0, 0, 0, 0), ("0.01",) * 6),
    held_input=IntervalBox.point((0, 0, 0)),
    start_anomaly=(0, 0),
    hold_width=("0.0001", "0.0001"),
)
flow = ValidatedFlowEncloser().enclose_orbital(request, OrbitalModelBounds())

# The pose at the hold start, its error, and a bound on the relative rotation rate
# (rad of rotation per rad of anomaly).
target = RotatingCompositeBounds(
    geometry=geometry,
    orientation_matrix_at_start=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
    orientation_matrix_error="1e-8",
    angular_rate_per_anomaly=50,
)
result = CompositeSweptCollisionGuard().check(
    [flow], ["0.55"], target=target, clearance="0.2"
)
print(flow.status.value, result.status.value)
```

The first line of output is `PROVEN_OUTSIDE_EVERY_COMPONENT 0.83`. The lower bound is
0.83 m, not 0.85 m, because the main bus has a declared uncertainty of 0.02 m. The
second line is `PROVEN PROVEN_SAFE`. It covers only this hold, for the declared pose,
rate, chaser radius of 0.55 m and clearance of 0.2 m.

`PhysicalTerminalRunner` requires a composite physical target and composite
builders to share the identical full geometry. Its per-hold journal links the
actual held command, uncertain flow and each-part swept certificate. No command of
the package starts this runner; a caller constructs it in Python.

Two other parts bind the shape of the target. `physical_target_from_snapshot` in
`orbexa.models.targets.snapshot` rebuilds a target from its record. It reads the
recorded shape and refuses an unknown one. `PhysicalTerminalHandoff` in
`orbexa.mission.approach.terminal.handoff` checks a recorded terminal execution before
capture. It rebuilds the target and the builders with their complete geometry, and it
refuses the record if the target differs from the target of the approach. A composite
target therefore cannot use the certificates of a cylinder target. The handoff also
proves every recorded flow and separation again. The guide `terminal-handoff.md`
describes these checks and their present limits.

Records of cylinder studies are valid only for their own declared cylinder. Checks of
the composite service alone, Envisat terminal inequalities evaluated in advance,
terminal replays from a prepared state and handoffs from an actual approach are
different evidence scopes. None establishes a universal recursive feasibility,
failure-continuation, hardware sensing or flight collision theorem.
