# Component-aware spacecraft approach

The Envisat study uses the union of all eleven declared components: the bus,
solar wing and yoke, the radar antenna (ASAR) and its mount, communications mast
and reflector, three payload envelopes and the launch interface. The same immutable
geometry fingerprint binds the target, assignment, nonlinear node constraints and
continuous safety guard. An enclosing sphere sets the camera scale of the Studio
view and limits the inertia that the target may declare. The general rendezvous
policy also takes its standoff shell from this sphere, but the Envisat deployment
replaces that policy. The sphere is not the collision model, and it does not set
the release point. Dimensions, inferred placements, uncertainty and source scope
remain in `config/spacecraft/envisat.json`. These are study geometry declarations,
not flight CAD, current pose measurements or qualified structural interfaces.

## Nonlinear node constraints

All vectors are in the relative frame of the mission. For the Envisat study this is
the commanded reference-orbit frame, whose axes follow a fixed reference orbit. It
is not the local-vertical local-horizontal (LVLH) frame of the perturbed target. Let
$p$ be the nominal chaser center, $c_0$ the target center, and $R$ the declared
target-body-to-frame matrix at a prediction node. A component has body center $c$,
component-to-body matrix $C$, positive half extents $h$, and an isotropic
geometry/placement uncertainty radius $u$. Its occupied set is
$c_0+R(c+C[-h,h]+B(u))$, where $B(u)$ is a Euclidean ball. The chaser's position
error box has nonnegative half widths $\Omega$; its finite body is enclosed by a
world-frame ball of radius $r$. Let $d$ be the sum of requested physical clearance and
declared pose reserves. For each component and node, a unit normal $n$ in the same
frame must satisfy

$$
\lVert n\rVert_2^2=1,\qquad
n^\mathsf{T}(p-c_0-Rc)\geq
h^\mathsf{T}|C^\mathsf{T}R^\mathsf{T}n|
+u\lVert R^\mathsf{T}n\rVert_2
+\Omega^\mathsf{T}|n|+r+d.
$$

The right side contains the support of the complete component and the complete
chaser position box. Geometry uncertainty is included once. Using a unit world
normal also preserves the finite-body distance meaning when a supplied
rotation matrix has a small permitted numerical departure from orthogonality.
The component is treated as its declared affine image. A rotation error with the
operator norm $\gamma_k$ at node $k$ moves a vertex by at most $\gamma_k$ times its distance
from the center of mass. The reserve for it is therefore $\gamma_k$ times the maximum norm
of the nominal body-frame vertices of the component plus `u`. Translation uncertainty is
added separately.

The mission takes $\gamma_k$ from the proved attitude flow of the target. Each component and
each node has its own reserve. The solar array of Envisat reaches 20.5 m from the center of
mass and the reflector of its Ka-band antenna 5.6 m. With an error of 0.0064 rad at the
first node and 0.0133 rad at the last one, the reserve of the reflector is 4 to 7 cm. Until
2026-12-26 every component had the reserve of the farthest vertex and the last node, 27 cm.
A chaser whose docking point lies beside the reflector then had no plan with room to its
neighbor.

Each component gets its own normal. This represents exclusion of every member
of the union and remains a nonconvex nonlinear GEKKO/IPOPT problem. Each
absolute value is replaced by an epigraph, a nonnegative auxiliary variable that
bounds it from above. No complementarity or binary switch is needed.
A declared attachment face can add a fixed outward support plane during
docking. It supplements all union constraints. Normalization, original solver
residuals and component support margins are rechecked numerically after solving.
These are node checks; continuous execution still requires the independent
composite swept-flow admission.

## Optional reference support corridor

The solver setting `composite_geometry_mode` defaults to `free`. Explicitly
selecting `reference_corridor` prescribes a unit normal $\bar n$ for each
component and node from the native initial nominal iterate. This fixed normal is
called the support witness of the component at the node. The iterate is an RK4
rollout of the guessed held controls from the prescribed current state. With these
normals fixed, the node inequality becomes

$$
\bar n^\mathsf{T}(p-c_0-Rc)\geq
h^\mathsf{T}|C^\mathsf{T}R^\mathsf{T}\bar n|
+u\lVert R^\mathsf{T}\bar n\rVert_2
+\Omega^\mathsf{T}|\bar n|+r+d.
$$

The component and pose support terms are numerical constants; the position-box
support still depends on the optimized tube. Every component remains active,
including solar-wing and antenna envelopes. The six absolute-value epigraph
objective terms per component/node retain their fixed constant contributions.
Nominal dynamics, adaptive bandwidth, tube comparison, input reserves, pairwise
separation, state and terminal constraints retain their original formulation.
This remains a nonlinear GEKKO/IPOPT problem. The original normalized numerical
component-margin gate and independent whole-hold safety admission both remain.

This option **restricts** the feasible set. Take a component box with 1 m half
extents centered at the origin, a chaser radius of 0.1 m and position-box half
widths of 0.2 m. An initial iterate at $(2,0,0)$ selects a positive-$x$ witness. The
safe alternative $(0,2,0)$ has a positive-$y$ margin of 0.7 m but a fixed
positive-$x$ margin of $-1.3$ m. The corridor therefore excludes that detour. When
the witness changes to another face, the allowed halfspace can also change abruptly
while the dynamics are bounded. Neither recursive feasibility nor whole-route
completion follows from selecting this option. There is no automatic fallback
between modes.

Construction refuses invalid modes, poses, seeds, or an initial iterate that is not
outside every component. Such a refusal is not a proof of physical infeasibility. The
initial iterate may lie inside the reserved distance: the constraints still require
every reserve, so the optimizer has to move the path out. Solver diagnostics
record the mode, the restriction, the witness policy/count/fingerprint and the
original component-margin check. Witness fingerprints bind the complete
geometry, node poses, initial-iterate points, tube seeds and numerical support data.
They identify numerical inputs; they are not interval arithmetic certificates.

The current-state rollout also avoids treating an unexecuted warm state plan as
the next initial condition. The independent admission guard can reject the plan of a
successful nonlinear program (NLP). It then executes a stored continuation. The
solver checks an old state hint and records its distance from the rollout, but it
starts from the control guess rolled out from the actual current nominal state. This
prevents a discontinuous state initialization. It does not prove that the rolled-out
seed satisfies input, tube or terminal constraints; those remain part of the
nonlinear program and its independent acceptance checks.

An offline replay of the saved Envisat problem of the second chaser used 132 fixed
witnesses for all 11 components at 12 nodes. It reduced explicit decisions from 1551
to 363 and solved in 2.36 s versus 44.87 s for the qualified free-normal
representation on the same machine. Projecting the result back to all 2526 original
free-normal residuals gave a maximum violation of $8.48\times10^{-11}$, below the
unchanged $10^{-8}$ numerical gate, and retained the original restricted objective.
This is one recorded optimization problem, not an end-to-end mission or a general
runtime guarantee. The shipped Envisat study selects
`solver.composite_geometry_mode: reference_corridor` in `config/envisat.yaml`. The
generic solver default is `free`; select it explicitly to reproduce the unrestricted
formulation. This choice changes the declared planning policy and must stay in saved
configuration.

## Finite cluster, patch assignment and staged routes

`CompositeAttachmentPlanner` assigns the supplied structural-face patches by
finite-graph route length. A patch is eligible only when the straight segment of
the chaser's center of mass (COM) from the staging point to the final point excludes
every component after finite-body inflation. The final COM point is the patch point
plus the explicit normal standoff. This does not assert that a panel supports
attachment loads or supplies a docking fixture.

For numerical route screening, each component is transformed by `C⁻¹`. A
Euclidean padding radius contributes its value times each row norm of `C⁻¹`
to the corresponding local half extent. The padding includes bus radius,
reference tube, clearance and that component's geometry uncertainty. Slab
intersection then conservatively screens each straight segment against every
inflated component. Corners of the inflated components, of an outer box and of
boxes around the stationary chasers provide route-search candidates. The outer
box never replaces the component collision checks.

The release rings have finite center separation. After the carrier transfer, one
reference moves at a time, in order of the shortest available route. The others remain
at their release or staging body-frame points. Each
segment is also screened against all stationary fleet points with the declared
pair distance plus both reference-tube radii. A common rigid rotation preserves
the theoretical pair distances. A failed matching or exhausted visibility graph
means this bounded search did not find a route; it is not an unreachability
proof. The controller and whole-fleet safety guard evaluate actual motion.

Each route segment uses a quintic interpolation with zero first and second
derivatives at both endpoints. Segment durations enforce the declared
body-frame reference speed and acceleration bounds. Full reference derivatives
include `R`, `R'`, `R''` and the Coriolis term `2 R' p_body'`. These scheduling
bounds do not establish actuator feasibility: a rapidly tumbling target can
require much more acceleration in the reference frame than in its body frame. The
recorded planning attempts of each update show whether the solver could follow it.

Docking begins only after all references are staged and the current fleet
passes whole-tube position and velocity, component-clearance and pair-distance
gates. After the last route ends, the fleet holds its staging points until these
gates pass. The nonlinear docking controller then tracks the assigned COM goals.
Terminal completion, attachment, detumbling and deorbit retain their separate
admission and resource conditions.

## Prospective Envisat profile

`config/envisat.yaml` and `config/nonlinear-study.json` declare a study with eight
chasers and a 1.3 m minimum pair-center distance. `config/spacecraft/envisat.json`
declares the target's geometry, mass and inertia. It declares no chaser hardware, so
every chaser uses the defaults of `SpacecraftMissionDesign`: a 0.55 m radius and a
0.85 m COM standoff. The YAML also contains `docking_standoff: 0.85`, but the study
always uses the standoff of the design instead. The 2.4 degree/s nominal spin about
the body z axis is a study input; the lower and upper truth cases use 2.2 and
2.6 degree/s. It is not present telemetry. The small-eccentricity orbit, drag values,
independent prior, navigation/pose assumptions and actuator bounds are explicit study
inputs. Slow-spin reference studies and earlier cylinder results cannot establish
completion of this full-spin composite mission.
