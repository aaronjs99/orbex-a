# Finite terminal bounds for the physical uncontrolled target

## 1. Verdict

**Pass with stated conditions.** The terminal stage keeps each chaser close to a
docking reference that moves with the rotating target. The terminal set is a
small region around that reference. Under the stated conditions, a chaser that
starts inside the set stays inside it until the certified window ends.

`PhysicalTerminalBoundsBuilder` derives global bounds for a finite window of the
maintained eccentric-orbit and rigid-body model. A window is a finite interval of
orbital anomaly. A global bound holds at every point of the window, not only at
samples. The builder then checks the held terminal controller, complete
terminal-set accuracy, actuator reserve, target separation and peer separation.
The derivation uses Arb interval arithmetic and exact rational inequalities. It
does not use extrema fitted to a recorded target history.

The [terminal tracking controller](terminal-tracking.md) takes such bounds as
inputs. This module supplies them for the physical target. It does not establish
that an arbitrary approach endpoint belongs to the terminal set.
`PhysicalTerminalFleet.admit` checks the supplied endpoint enclosures and
refuses endpoints outside that set. It never resets a spacecraft state.

The result remains conditional on the initial spin enclosure and the declared
instrumentation, numerical-reference, occupied-geometry and process-error
bounds. A certificate label on the samples of a numerical attitude integration
does not make them a validated attitude trajectory.

Three builders are available. They differ in the target solid and in the time at
which the controller evaluates its feedforward input.

| Builder | Module in `orbexa.control.terminal` | Target solid | Feedforward sample | Method name |
|---|---|---|---|---|
| `PhysicalTerminalBoundsBuilder` | `physical` | Cylinder | Start of the hold | `arb-orbit-rigid-body-terminal-v1` |
| `CompositePhysicalTerminalBoundsBuilder` | `composite` | Complete composite geometry | Start of the hold | `arb-composite-orbit-rigid-body-terminal-v1` |
| `ComponentwiseCompositePhysicalTerminalBoundsBuilder` | `componentwise` | Complete composite geometry | Midpoint of the hold | `arb-componentwise-composite-midpoint-terminal-v1` |

The third builder also uses the full-inertia componentwise first-exit and
port-derivative bounds described below. An accepted certificate does not
establish a controlled Envisat arrival or a completed mission.

The terminal stage is optional. No command in this package starts it. The mission
completion stages accept its saved result only through `PhysicalTerminalHandoff`.
The sensed nonlinear mission does not use it.

## 2. Conventions and Assumptions

The independent variable is unwrapped anomaly $q$ in radians. Physical time is
$t$ in seconds; a prime means differentiation in $q$ and a dot means
differentiation in $t$. The true reference state is
$x_g=[p_g^T,p_g'^T]^T$ in physical local-vertical/local-horizontal (LVLH)
coordinates. Its acceleration is $a_g=p_g''$. The body port $b$ is a point fixed in
the target body. The chaser's center of mass must follow it. The exact physical
reference is $p_g(q)=R(q)b$, where $R$ maps target body coordinates into LVLH. All
admitted body ports share this actual rigid rotation.

The orbital radius and clock use the analytical inverse-radius quadratic
drag model of the [mathematical foundations](theory.md). The plant parameter box
covers the retained eccentricity and both drag constants. The nominal controller
context is one fixed parameter point. The target clock has its own parameter box.
All three must share one gravitational parameter and one fixed semi-major axis.
These are bounds for that analytical small-separation model. They are not a proof
for an unspecified atmosphere or for full nonlinear two-spacecraft dynamics. The
sensed nonlinear mission uses a different plant with central gravity, J2 and
co-rotating vector drag. These bounds do not cover that plant.

The target has fixed, exactly symmetric, physically realizable inertia $J$.
The entry box encloses its true body angular velocity at the start of the
window. Environmental torque is either zero or central spherical-field gravity
gradient torque. The Boolean `gravity_gradient` selects the second one and is true by
default. Magnetic, aerodynamic, solar-radiation, contact and flexible body torques
require additional bounds and are outside this target model.

`PhysicalTerminalErrorBounds` separates physical sensing error, reference
state and acceleration evaluation error, nominal matrix and affine evaluation
error, evaluation-clock error, actuator error, process acceleration and a
target-solid position error radius. Every error defaults to zero, so the caller
must supply each nonzero budget. The required text field `declaration` names the
source of these assumptions. None is inferred from plotting resolution or solver
tolerance. Evaluation-clock error concerns a reference query; the actual command
schedule must still satisfy the certified maximum hold.

## 3. Symbol, Shape, Unit, and Frame Table

| Symbol | Meaning and role | Shape | Unit and frame |
|---|---|---|---|
| $J,j_-,j_+,\Delta$ | Body inertia, spectral lower/upper bounds and spread | $3\times3$, scalars | kg m²; body |
| $r,\nu$ | Orbital radius and $dq/dt$ | Scalars | m, rad/s |
| $W_0,W$ | Entry and global physical spin-norm bounds | Scalars | rad/s |
| $D_1,D_2$ | Bounds on $\|\dot\omega\|$ and $\|\ddot\omega\|$ | Scalars | rad/s², rad/s³ |
| $K_0,K_1,K_2$ | Bounds on $\omega/\nu$ and its first two anomaly derivatives | Scalars | Consistent anomaly units |
| $P_0,P_1,P_2,P_3$ | Reference position, velocity, acceleration and jerk norm bounds | Scalars | m, m/rad, m/rad², m/rad³ |
| $\bar A,\delta_A,A_{\rm var}$ | Nominal magnitude, plant mismatch and held nominal change bounds | $3\times6$ | Acceleration/state units |
| $E_g,E_a,E_A,E_d$ | Reference and nominal evaluation error bounds | 6, 3, $3\times6$, 3 | Corresponding state/model units |
| $N,\epsilon_u$ | Physical sensor and applied-command error bounds | 6, 3 | State, m/rad² |
| $\Omega_*,\Phi_*$ | Position and sliding half-widths | 3 | m, m/rad; physical LVLH |
| $\Lambda,\kappa$ | Position gain in the sliding error and tracking bandwidth | 3 | 1/rad |
| $\tau,\delta_q$ | Certified maximum hold and reference query-clock error bound | Scalars | rad |

## 4. Line-by-Line Audit

| Location | Claimed step | Status | Issue or required condition | Correction |
|---|---|---|---|---|
| A1 | Orbital samples bound the whole window | Incorrect | Samples can miss extrema | Arb interval jets evaluate the complete anomaly and parameter box |
| A2 | Symmetric positive definite inertia is physically realizable | Incorrect | Principal-moment triangles are also necessary | Check positive definiteness and positive semidefiniteness of $\operatorname{tr}(J)I-2J$ exactly |
| A3 | Entry spin is a global spin bound | Incorrect | Gravity gradient and rigid-body coupling change spin | Use the selected scalar first-exit, energy comparison or strict componentwise first-exit proof |
| A4 | Physical angular acceleration directly gives $R''$ | Incorrect | The clock and rotating LVLH frame contribute derivatives | Include $\nu'$, $\nu''$ and all rotating-frame product terms |
| A5 | Numerical reference values meet an exact-reference API | Incorrect without conditions | Evaluation error also affects admission and commanded input | Use robust reference-box membership and the derived evaluation forcing budget |
| A6 | Rotation preserves the separation of the assigned ports | Valid under condition | The references share the same actual proper rotation | Preserve exact body-point distances; include all terminal body/tube radii |
| A7 | Passing a terminal certificate admits an approach endpoint | Incorrect | Initial containment is a separate hypothesis | Check the actual supplied endpoint enclosure without projection or reset |
| A8 | A finite-window result applies indefinitely | Incorrect | Bounds and holds have a finite declared domain | Renew the bounds or admit the next mission phase before expiry |

## 5. First Consequential Error

A `proof_reference` is only a text label for the source of a bound. The label
cannot establish global bounds for an eccentric gravity-gradient target. The
generic terminal algebra checker correctly treats such bounds as assumptions.
This module supplies their derivation for the specified physical target family:
interval orbital derivatives, an exact spin comparison, derivative norm bounds
and rigid geometry. Initial spin and evaluation-error validity remain declared
inputs.

A related error is to compare an observed state only
with an approximate reference and call that exact terminal membership.
`robust_contains` instead subtracts every reference in the declared evaluation
box. A slightly uncertain numerical reference therefore shrinks admissible
entry, even though the true invariant set keeps its original widths.

## 6. Corrected Derivation

### Global orbital coefficients and clock

Let $Q$ be the complete finite anomaly interval, enlarged by the reference
query-clock error. Let $\Theta$ be the complete plant parameter box. The
nominal point context is $\widehat\theta$. The acceleration matrix is $A_a$
and the affine acceleration is $d_a$. Arb is a library for rigorous interval
arithmetic, used here through python-flint. It evaluates the maintained analytical
expressions with a jet, which is a power series in $z$ around a base point. Here the
base point is the whole interval: $q=Q+z$. The coefficient of $z^k$ therefore encloses
$f^{(k)}(q)/k!$ for every $q\in Q$ and retained parameter. The coefficients are
derivative enclosures; no truncated polynomial is used as an approximation of a
trajectory. The derived global quantities are

$$
\bar A\ge|A_a(Q,\widehat\theta)|,\quad
\delta_A\ge|A_a(Q,\Theta)-A_a(Q,\widehat\theta)|,\quad
A_{\rm var}=\tau\sup_Q|A_a'(q,\widehat\theta)|,
\quad
\delta_d\ge|d_a(Q,\Theta)-d_a(Q,\widehat\theta)|.
\tag{P1}
$$

Here $\tau$ is the certified maximum hold in radians, the builder option
`maximum_hold`. Interval arithmetic can overestimate an expression that uses the
same variable more than once. This enlarges the intervals but cannot invalidate
the enclosure.

The same calculation bounds the positive orbital radius and rate, and the
first two anomaly derivatives of the rate. If $\nu_-$ is the proved positive
rate lower bound and $\delta_q$ is the query-clock bound, the elapsed-time
upper bound from entry to any query in the window is

$$
T=\frac{q_b-q_a+\delta_q}{\nu_-}.
\tag{P2}
$$

`bound_orbital_clock(q_a,q_b,parameters)` exposes the radius/rate boxes and
$(q_b-q_a)/\nu_-$ independently of terminal tracking. This supports a global
translation force/fuel budget without sampling the orbit.
`CompleteMissionRunner.translation_budget` uses it for that purpose. Its endpoints
and duration are exact rationals. `IntervalBox.float_bounds()` exports outward
floating-point bounds.

Arb's real balls, which are intervals stored as a midpoint and a radius, and its
power series are documented by
[FLINT](https://flintlib.org/doc/arb.html) and
[python-flint](https://python-flint.readthedocs.io/en/latest/arb_series.html).
The recorded exercise in section 8 used python-flint 0.8.0. The package allows
versions from 0.8 up to, but not including, 0.10. Each result records its version
as `backend_version`. No proof decision relies on a binary64 transcendental value.

### Physical inertia and spin

The spectral bounds satisfy $0<j_-\le\lambda_{\min}(J)$ and
$\lambda_{\max}(J)\le j_+$. Their difference is $\Delta=j_+-j_-$.
Exact principal-minor checks prove physical realizability through
$\operatorname{tr}(J)I-2J\succeq0$. Diagonal inertias have exact spectral
bounds. A general symmetric inertia starts from two brackets. The smallest
eigenvalue lies between zero and the smallest diagonal entry. The largest
eigenvalue lies between the largest diagonal entry and the Gershgorin row bound.
Exact rational Sylvester tests then halve both brackets 96 times. No
floating-point eigenvalue is treated as proof.

Let $C=3\mu/r_-^3$ for gravity-gradient mode, or $C=0$ for torque-free mode.
For any unit radial body vector $n$, centering $J$ by a scalar multiple of the
identity gives $\|n\times Jn\|\le\Delta/2$. The standard Euler equation and
gravity-gradient torque are

$$
J\dot\omega=-\omega\times J\omega+\tau_B,
\qquad \tau_B=\frac{3\mu}{r^3}\,n\times Jn.
\tag{P3}
$$

These are established rigid-body mechanics; see the
[MIT rigid-body dynamics notes](https://ocw.mit.edu/courses/8-09-classical-mechanics-iii-fall-2014/6fe39e8d5ce4ce746ca256dfea665eda_MIT8_09F14_Chapter_2.pdf)
and the [ESA GODOT gravity-gradient torque interface](https://godot.io.esa.int/docs/api_reference/generated/generated/generated/godot.core.astro.gravityGradientTorque.html).

The entry spin box gives the norm bound $W_0$. Define the nonnegative
comparison coefficients $a=\Delta/j_-$ and $b=C\Delta/(2j_-)$. The cylinder
builder accepts a candidate global spin bound $W$ only if the following exact
rational inequality is strict:

$$
W>W_0+(aW^2+b)T.
\tag{P4}
$$

Suppose that the spin norm reaches $W$ in the window. Until it first does so, Euler's
equation gives $\|\dot\omega\|\le aW^2+b$. Integration to that first exit contradicts
P4, so the spin norm stays below $W$.
The smaller quadratic root provides a candidate; its rounded value is never
accepted without the exact P4 check. A nonpositive discriminant or inadequate
margin refuses the window. Shorter windows or tighter entry bounds may help;
the code does not enlarge accuracy tolerances to force acceptance.

The two composite builders also compare rotational energy. Let $E_0$ be an upper
bound on the rotational kinetic energy at entry. Then $\sqrt{2E_0/j_-}+bT$ bounds
the spin norm for the whole window. These builders use the smaller of this bound
and the first-exit bound. If P4 is not satisfied, they use the energy bound and
record the reason.

Let $H$ bound $|r'/r|$, and let $\nu_+$ bound the rate. The torque-factor
derivative has bound $C_t=3CH\nu_+$. The radial-vector body derivative has
norm at most $W+\nu_+$. The physical spin derivative bounds are therefore

$$
D_1=\frac{\Delta}{2j_-}(W^2+C),\qquad
T_1=\frac{\Delta}{2}C_t+C\Delta(W+\nu_+),\qquad
D_2=\frac{T_1+\Delta W D_1}{j_-}.
\tag{P5}
$$

The anisotropic inertia part bounds the derivative of
$\omega\times J\omega$ by $\Delta W D_1$. These bounds cover all target
attitudes and every spin admitted by the entry box.

### Reference derivatives and feedforward

Let $N_1$ and $N_2$ bound $|\nu'|$ and $|\nu''|$. Define $K=\omega/\nu$.
The following bounds account for both the physical-time dynamics and their
conversion into anomaly derivatives:

$$
K_0=\frac W{\nu_-},\quad
K_1=\frac{D_1+WN_1}{\nu_-^2},\quad
K_2=\frac{D_2+3D_1N_1+2WN_1^2}{\nu_-^3}
       +\frac{WN_2}{\nu_-^2}.
\tag{P6}
$$

The LVLH frame rotates by positive anomaly about the orbit normal. With its
skew matrix $Z$ and $[K]_\times$ for the body anomaly rate,
$R'=-ZR+R[K]_\times$. Repeated product differentiation and the spectral norm
give global bounds $B_1,B_2,B_3$ for the first three rotation derivatives:

$$
B_1=1+K_0,\qquad B_2=(1+K_0)^2+K_1,\qquad
B_3=(1+K_0)^3+3(1+K_0)K_1+K_2.
\tag{P7}
$$

If $P_0$ encloses $\|b\|$, then $P_j=P_0B_j$ bounds
$\|p_g^{(j)}\|$ for $j=1,2,3$. The componentwise reference state bound is
$Z_g=[P_0,P_0,P_0,P_1,P_1,P_1]^T$, and its derivative has bound
$Z_g'=[P_1,P_1,P_1,P_2,P_2,P_2]^T$. For
$u_g=a_g-\widehat A_a x_g-\widehat d_a$, a global feedforward Lipschitz
bound follows directly:

$$
L_u=P_3\mathbf1+
\sup_Q|\widehat A_a'|Z_g+
\bar A Z_g'+\sup_Q|\widehat d_a'|.
\tag{P8}
$$

The feedforward range is obtained by interval evaluation using these reference
state and acceleration boxes. It need not be tight to be valid. With feedforward
from the start of the hold, the terminal algebra includes $\tau L_u$ in its
forcing. With midpoint feedforward it includes $\tau L_u/2$. It tries the declared
candidate bandwidths in order and accepts the first that satisfies every
inequality. It does not change the requested tube widths or tolerances.

### Numerical evaluation and robust admission

Let $E_g$ bound the reference state evaluation error after adding the query
clock contribution $\delta_q Z_g'$. Analogous derivative bounds enlarge
$E_a,E_A,E_d$. Let $n$ be the actual sensor error and $e_g$ the actual reference
error, with $|n|\le N$ and $|e_g|\le E_g$. The measured tracking error contains
$n-e_g$, so the effective sensing budget is $N+E_g$.

Let $E$ be the true terminal state-error magnitude bound. Comparing the
command evaluated with approximate reference/model values to the exact
reference held law leaves the following sufficient extra input-error budget:

$$
\epsilon_{\rm eval}=E_a+E_d+E_A(Z_g+E+N)+\bar A E_g.
\tag{P9}
$$

The physical actuator budget and P9 are added in the terminal forcing and
reserve calculation. Actual binary64 command conversion is checked against
the physical actuator budget alone. The larger reference-evaluation allowance
does not excuse a command-rounding error.

For admission, let $\widetilde x_g$ be the evaluated reference and let $X$ be
an independently valid current-state box. `robust_contains` checks the
position and sliding inequalities for every $x\in X$ and every
$x_g\in[\widetilde x_g-E_g,\widetilde x_g+E_g]$. The physical sensing
budget is checked separately against the actual measured state. Evaluated
reference/model values that contradict the derived global magnitude bounds
are refused. The declared pointwise evaluation-error bounds still require a
trustworthy source; a broad global magnitude check cannot prove them.

`builder.build()` returns a `PhysicalTerminalResult`. Its status is
`CONDITIONAL_PROVEN` when every inequality holds, `REFUSED` when one of them fails,
and `UNAVAILABLE` when python-flint is not installed.

`PhysicalTerminalController(builder)` reruns the global derivation and exact
terminal algebra once, when it is constructed. It does not authorize execution
from a saved result flag. `PhysicalTerminalFleet` additionally checks common target,
plant, port, peer geometry and clock contexts. It requires one member for every shared
port, a unique reference identity for each member, and one held policy for all members.

### Anisotropic endpoint admission

A Euclidean 2 mm endpoint condition does not imply membership in the default
terminal set, whose position half-width is 1.15 mm on each axis. A caller may
therefore try anisotropic widths, which differ between the axes. The builder
options `omega` and `phi` set them. No code in this package searches such a
family. Trying other widths does not change any endpoint state.
Useful shapes include every axis permutation of
$(1.6,0.8,0.8)$ mm and $(1.8,0.6,0.6)$ mm, together with the default
isotropic shape. Their Euclidean radii remain below 2 mm.

For each candidate, retain positive $\Lambda$ and choose
$\Phi_*=0.8\Lambda\Omega_*$ componentwise. With $\Lambda=20$/rad, both
example shapes also meet the 0.08 m/rad complete-set velocity tolerance.
The builder must still prove every sliding inward, actuator, geometry and
accuracy inequality. The fleet must still prove robust entry containment. The
option `bandwidth_candidates` is $(80,120,160,240)$/rad by default. A caller may
declare another list, such as $(80,120,160,240,300)$/rad. Acceptance never changes
the original accuracy tolerance. A small finite family need not cover every
point of the 2 mm sphere, and some accurate endpoints lack a proved invariant
set under the chosen uncertainty and actuation bounds.

Different chasers may use different component widths. In that case set
`peer_position_radius_squared_upper` to a shared conservative upper bound,
for example $4\times10^{-6}$ m², the exact square of 2 mm. By default each builder
assumes that its peers have its own radius. `PhysicalTerminalFleet` verifies that
each member's assumed peer radius covers every other member's actual radius, and it
refuses a smaller one.
This permits anisotropic choices while retaining the rigid common-rotation
pair-distance proof.

### Executing the actual endpoint

`orbexa.mission.approach.terminal.execution.PhysicalTerminalRunner` runs the
stage offline, one hold at a time. Its constructor takes these arguments.

| Argument | Meaning |
|---|---|
| `builders` | One builder for each chaser |
| `target` | The actual physical target |
| `truth` | One fixed parameter point for numerical propagation |
| `observation_source` | Function that returns the observation after each hold |
| `orientation_matrix_error` | Operator-norm bound on the error of the target rotation matrix at the start of a hold |
| `minimum_pair_center_distance` | Required distance between two chaser centers; 0.35 m by default |
| `reachability_config` | Optional settings of the Arb flow proof |
| `record_sink` | Optional function that receives each hold record |
| `acceleration_source` | Optional process acceleration; a value above the declared budget is refused |
| `source_context` | Optional description of the data sources; required for midpoint feedforward |

Controller and Arb flow calculations retain the builders' parameter prior;
propagation truth never replaces that prior.

The runner compares the target with the builders. Gravitational parameter,
semi-major axis, inertia and torque mode must be exactly equal. A cylinder must
also have exactly equal radius, half-length and tolerance. A composite target must
have the same geometry fingerprint. The text `"0.8"` and the binary number `0.8` are
different exact values, so give the builder the target's own numbers.

The matrix-error allowance must cover pose estimation and numerical matrix
evaluation, plus $B_1$ times the complete sample-query displacement. This
includes conversion of the exact rational sample anomaly to binary64. A
matrix error bound at the rounded query alone is insufficient for a geometry
certificate at the exact scheduled sample.

The `run` call requires the real `initial_anomaly`, `initial_states` and
`initial_observation`. The initial anomaly must equal the certified start of the
window. The optional `end_anomaly` can stop the run before the certified end. Such a
shortened run cannot become a handoff.
A `TerminalObservation` contains the measured values
and independently valid state enclosures. It is supplied separately at entry,
so a saved approach endpoint cannot be replaced by an observation generated
at the docking reference. After each hold the runner calls
`observation_source(anomaly, states, flow_boxes)` at the actual scheduled anomaly.
The runner intersects the returned enclosures with the flow boxes of the preceding
hold. This refines knowledge and never changes a state.

This example runs one chaser at a cylinder target for three holds and prints
`COMPLETED_FINITE_WINDOW 3`. It needs python-flint. Its numbers are illustrative
declarations, not measurements. A real use takes the first states and observation
from the actual approach.

```python
import numpy as np

from orbexa.common.intervals import IntervalBox
from orbexa.control.terminal.physical import (
    PhysicalTerminalBoundsBuilder,
    PhysicalTerminalErrorBounds,
)
from orbexa.mission.approach.terminal.execution import (
    PhysicalTerminalRunner,
    TerminalObservation,
)
from orbexa.models.targets.cylinder import RigidBodyCylinderTarget
from orbexa.proofs.reachability import OrbitalModelBounds

AXIS = 8144068.658536585  # semi-major axis, m
SENSOR = ("1e-6",) * 3 + ("1e-4",) * 3  # position in m, velocity in m/rad


def orbit(eccentricity, alpha, beta):
    """Return parameter bounds; each argument is a (lower, upper) pair."""
    return OrbitalModelBounds(eccentricity, alpha, beta, semi_major_axis=AXIS)


def observe(anomaly, states, flow_boxes):
    """Return the exact states with their declared sensor boxes."""
    return TerminalObservation(
        measurements=states,
        state_enclosures=[IntervalBox.from_center_radius(x, SENSOR) for x in states],
    )


target = RigidBodyCylinderTarget(
    radius=0.8,
    half_length=0.3,
    initial_quaternion=[0.0, 0.0, 0.0, 1.0],
    initial_body_angular_velocity=[2e-4, 3e-4, 1.5e-4],  # rad/s
    inertia=np.diag([190.0, 190.0, 320.0]),  # kg m^2
    eccentricity=0.18,
    alpha=2e-7,
    mu=3.986004418e14,
    semi_major_axis=AXIS,
    anomaly_domain=(0.0, 4.1),
    tolerance=0.001,
    gravity_gradient=True,
)
truth = orbit((0.18, 0.18), (2e-7, 2e-7), (4.5e-7, 4.5e-7))
port = (0.965, 0.0, 0.0)  # body-fixed position of the chaser's center of mass, m
builder = PhysicalTerminalBoundsBuilder(
    start_anomaly=4,
    end_anomaly="4.001",
    target_orbit=truth,
    plant_parameters=orbit((0.14, 0.19), (1.5e-7, 2.5e-7), (3.5e-7, 5.5e-7)),
    nominal_parameters=orbit((0.17, 0.17), (1.8e-7, 1.8e-7), (4.2e-7, 4.2e-7)),
    inertia=target.inertia,
    entry_spin=IntervalBox.from_center_radius(
        target.body_angular_velocity_at(4.0), ("1e-8",) * 3
    ),
    body_ports=(port,),
    errors=PhysicalTerminalErrorBounds(
        sensing_error_abs=SENSOR,
        reference_state_error_abs=("1e-9",) * 6,
        reference_acceleration_error_abs=("1e-9",) * 3,
        anomaly_evaluation_error_abs="1e-12",
        actuator_error_abs=("1e-9",) * 3,
        acceleration_disturbance_abs=("1e-5",) * 3,
        declaration="illustrative budgets, not measured",
    ),
    reference_id="chaser-0",
    target_radius=target.radius,
    target_half_length=target.half_length,
    target_tolerance=target.tolerance,
)
records = []
runner = PhysicalTerminalRunner(
    builders=[builder],
    target=target,
    truth=truth,
    observation_source=observe,
    orientation_matrix_error="1e-8",
    record_sink=records.append,
)
start = [target.docking_state(np.array(port), 4.0)]
result = runner.run(
    initial_anomaly=4,
    initial_states=start,
    initial_observation=observe(4, start, ()),
)
print(result.status, len(records))
```

Admission failure returns a refused result with the supplied endpoint intact
and zero executed holds. During execution, each proposed held command is
checked against the fixed terminal bounds. Then an Arb flow and a whole-fleet
swept collision proof are constructed before numerical propagation. Numerical
endpoints must lie in their flow boxes. The field `result.status` names the outcome.

| Status | Meaning |
|---|---|
| `COMPLETED_FINITE_WINDOW` | Every hold was proved and executed, and the final enclosures lie in the terminal set |
| `REFUSED_INITIAL`, `REFUSED_FINAL_MEMBERSHIP` | A state enclosure is outside the robust terminal set at entry or at the end |
| `REFUSED_MEMBERSHIP` | Before a hold, a state enclosure is outside that set or a command is refused |
| `REFUSED_REFERENCE`, `REFUSED_OBSERVATION` | A reference or an observation raised an error or failed its check |
| `REFUSED_CLOCK_EVALUATION` | The binary64 anomaly differs from the exact one by more than the declared bound, or the hold is too short to advance it |
| `REFUSED_FLOW`, `REFUSED_GEOMETRY` | The continuous flow or the swept separation is not proved |
| `REFUSED_COMMAND_CONVERSION` | Rounding the command to binary64 exceeds the actuator budget |
| `NUMERICAL_PROPAGATION_REFUSED`, `NUMERICAL_PROPAGATION_FAILED` | The process acceleration is refused, or the integration fails |
| `NUMERICAL_ENDPOINT_MISMATCH` | A numerical endpoint lies outside its proved flow box |

Each hold that reaches the flow proof is stored in `result.hold_records` and sent to
`record_sink`, also when that hold is then refused. A refusal before the flow proof
appears only in the returned status and reason. A record contains the exact rational
start and hold clocks, the observation, the applied-input boxes, the complete flow
certificates and the geometry. Flow fingerprints bind the geometry to the actual
proved flows. The linkage of command, flow and geometry has its own SHA-256 digest.

The field `final_observation_anomaly` keeps the anomaly of the last accepted
observation. It is earlier than the last state's anomaly when execution ends on an
observation failure. An ordinary exception raised by an external observation or
process source also returns a refused result. That result keeps the completed holds.

The numerical truth must match the actual physical target clock and remain
inside the retained prior. The declared entry spin must enclose the actual
numerical target entry. These are useful correspondence checks; they do not
prove that a hardware sensor satisfies the assumed error budget. A successful
result means the requested finite terminal window completed. It is not a
claim of real-time scheduling or indefinite tracking after that window.

### Global occupied geometry

Write $b_\perp$ for the selected body's first two port coordinates. The target
cylinder radius is $r_c$ and its relative geometry inflation is $\epsilon_c$.
If $\epsilon_p$ bounds additional solid-position error, the global
reference-to-solid distance has the conservative lower bound

$$
d_g\ge\|b_\perp\|-r_c(1+\epsilon_c)-\epsilon_p.
\tag{P10}
$$

The lower square-root endpoint is obtained by Arb. Axial cylinder extent
cannot reduce this radial lower bound. The cylinder builder uses P10. The composite
builders instead use a proved lower bound on the distance from the port to the union
of all occupied parts, minus $\epsilon_p$. They refuse a distance that is not
strictly positive.

For peers, proper rotation preserves
$\|R(b_i-b_j)\|=\|b_i-b_j\|$. The checker uses distance bounds that Arb rounds down,
complete tube radii, physical enclosing body radii and required
clearance. All chasers use the same target pose.

### Componentwise full-inertia port jets

Only `ComponentwiseCompositePhysicalTerminalBoundsBuilder` uses this derivation. It
calls `orbexa.control.terminal.body_jets.bound_componentwise_terminal_jets`, which
retains the full fixed inertia $J$. Its reference bounds replace those of P7. Let
$M=J^{-1}$, let $F$ be the physical-time spin derivative, and let $\tau_g$ be central
gravity-gradient torque. Exact
rational expansion combines coefficients of
$F=M[-\omega\times(J\omega)+\tau_g]$ before interval evaluation.

The entry box has center $c$ and half-widths $r_0$. A proposed spin box
$\mathcal W=c+[-b,b]$ for all queries is accepted only if the absolute time bound $T$
and the complete torque enclosure $\mathcal U_g$ give the strict componentwise
inequalities

$$
r_{0i}+T\sup_{\omega\in\mathcal W,\ \tau_g\in\mathcal U_g}|F_i|<b_i.
\tag{P11}
$$

This is a first-exit comparison in both time directions, including backward
evaluation queries. It does not assert contraction. Its elapsed time is
measured from the actual entry to the furthest query. Centered-inertia
bounds enclose gravity-gradient torque and its derivative, including body
and radial-direction motion. Then
$\dot F=D_\omega F_{\rm gyro}F+M\dot\tau_g$.

For the fixed body port $b_p$, define the inertial physical-time velocity,
acceleration and jerk in body coordinates before taking any norm:

$$
\begin{aligned}
v_b&=\omega\times b_p,\\
a_b&=F\times b_p+\omega\times(\omega\times b_p),\\
j_b&=\dot F\times b_p+F\times(\omega\times b_p)
 +2\omega\times(F\times b_p)
 +\omega\times(\omega\times(\omega\times b_p)).
\end{aligned}
\tag{P12}
$$

Exact expanded polynomials in spin, torque and torque derivative preserve
the cancellations associated with each actual port and full off-diagonal
inertia. Arb evaluates them over the entire first-exit enclosure. Physical
rotation preserves their Euclidean norms; the positive orbital clock and
all anomaly/LVLH product terms then give global reference state,
acceleration and jerk bounds. No target-history maximum is used.

### Two-clock numerical evaluation and execution

With midpoint feedforward, a hold uses reference values at two clocks: its start and
its midpoint. The method name and the proof reference of the scope are both
`arb-componentwise-composite-midpoint-terminal-v1`. The separate geometry
provenance remains the complete-component geometry proof. The method name of the
terminal algebra is `exact-held-midpoint-reference-terminal-v1`. The builder,
controller, execution record and handoff verifier must agree on this policy. A
certificate for the start of the hold cannot be relabeled as a midpoint certificate.

The midpoint and start matrices are evaluated separately. Let $G$ bound the
true six-state reference, $E$ the tracking error, $N$ physical sensing error,
$E_g$ reference evaluation, $E_A$ matrix evaluation, $E_a$ acceleration
evaluation and $E_d$ affine evaluation. All are componentwise uniform bounds
covering both queries. The numerical input reserve is

$$
E_u=E_a+E_d+E_A(G+E_g)
       +E_A(E+N+E_g)+|\widehat A|E_g.
\tag{P13}
$$

The two matrix-error terms cannot use the same-clock cancellation in P9.
Effective feedback sensing is $N+E_g$; physical actuator error remains
separate. The true global feedforward Lipschitz constant is preserved, and
only its held variation uses the half-width residual proved in
[T9](terminal-tracking.md#explicit-midpoint-feedforward-policy).

Let $q_j$ be the exact start of a hold and $h$ its actual width.
`PhysicalTerminalRunner` first determines $h$. Its method
`hold_references_at(start_anomaly, hold_width)` then evaluates the reference for the
two exact clocks $q_j$ and $q_j+h/2$.
Each corresponding binary64 query displacement is independently checked
against the original anomaly-error declaration. The complete hold endpoint
is checked separately. Every midpoint hold record and its linkage contain both
reference samples, exact/query clocks, error contracts, policy, target/source
identity, physical input interval, continuous-flow fingerprints and swept geometry.
The source observation and continuous flow still start at $q_j$.

Midpoint execution requires an explicit `source_context`. It names the files behind
the run by their SHA-256 digests. For an actual approach, prepare it as follows.

```python
from orbexa.common.serialization import file_digest
from orbexa.mission.approach.terminal.execution import terminal_source_lineage


def midpoint_source_context(approach, approach_path, snapshot_path, errors_path):
    """Describe the sources of a midpoint stage that follows a saved approach.

    approach is the result loaded from approach_path. snapshot_path is a frozen
    copy of the source code. errors_path is the file that declares the error budgets.
    """
    return {
        "origin": "actual_approach_endpoint",
        "approach_result_sha256": file_digest(approach_path),
        "source_snapshot_sha256": file_digest(snapshot_path),
        "error_source_sha256": file_digest(errors_path),
        "source_approach_lineage": terminal_source_lineage(approach.to_dict()),
    }
```

Pass this context to `PhysicalTerminalRunner`. The runner checks that each digest has
64 lowercase hexadecimal digits. It does not open the files. The execution method is
`physical-terminal-midpoint-execution-v1`, with schema
`orbexa.physical_terminal_execution.midpoint.v1`. The lineage is the digest of the
recorded arrival state of the original approach. It adds no fictitious
MPC or adaptation records.
A run that starts from a constructed state must instead declare
`origin="initialized_terminal_fixture"`. It still needs the source and error digests.
It cannot become an actual-approach handoff.

`PhysicalTerminalHandoff.from_files` selects the supported policy and
geometry together. It rebuilds the complete global certificate, both samples
and commands, every applied-input flow, all component/peer swept separation,
observation refinements and linkage. It compares them with the full saved proof
records. Only a complete successful reproof can provide the exact final
state and clock to the capture stage. A record with a missing policy, clock,
sample or source field is refused. Start-of-hold records have no `held_policy` or
`schema` field. They follow the same proof steps and also need
`approach_result_sha256` in their context. A partial terminal execution cannot be
resumed. An approach checkpoint is not terminal execution evidence.

The verifier also needs the exact endpoint box of each chaser from the original
approach. It reads these boxes from the field
`metadata.continuous_execution_certificate.endpoint_boxes` of the approach record. No
recorder in this package writes them there. The verifier therefore refuses every
approach that this version records.

A recorded family of midpoint certificates for Envisat uses a maximum hold of
$1152921504606847/36893488147419103232$ rad, approximately
$3.125\times10^{-5}$ rad. Each proof window is exactly 32 such holds,
approximately $0.001$ rad or $0.96$ s. The family has 128 certificates for the eight
ports and their start events. They are finite conditional mathematics. When they were
recorded, their limits, full prior, error declarations and Lipschitz constants matched
this derivation. A real endpoint must still pass a separate admission of all eight
chasers. The approach endpoint recorded at $q=0.16$ rad lies outside this entry region.
No run name is recorded for these certificates, and the repository does not contain
their files.

## 7. Domain-Specific Checks

For the body ports of the exercise in section 8, the radial center-of-mass standoff
is 0.165 m, the chaser body radius is 0.15 m, the cylinder radius is 0.8 m, and
the declared relative target geometry inflation is 0.001. A 1 mm required clearance
still leaves more than 13 mm before the terminal position-radius allowance. The
builder's default inflation is 0.0001, which leaves slightly more.
The complete position radius for 1.15 mm component widths is approximately
1.99186 mm, below the 2 mm tolerance. With $\Phi_*=0.020$ m/rad and
$\Lambda=20$/rad, the complete anomaly-velocity radius is approximately
0.07448 m/rad, below 0.08 m/rad. The componentwise position inward margin is
0.003 m/rad.

The isotropic inertia limit has zero gravity-gradient and Euler coupling
torque. Zero inertial spin then retains the expected LVLH counterrotation.
Physical inertia triangles, clock positivity, the spin bound, all terminal
inward/input inequalities and strict geometry separation are checked before
admission. Missing Arb support, failed bounds or invalid inputs cannot produce
an execution certificate.

Terminal sets and backup-based safety policies for model predictive control (MPC) are
established ideas. This implementation does not claim novelty for them.
See [Wabersich and Zeilinger (2021)](https://doi.org/10.1016/j.automatica.2021.109597).

## 8. Sanity and Numerical Checks

No run name is recorded for the exercise in this section, and the repository does not
contain its files. It uses an eccentric orbit: semi-major axis
8,144,068.6585 m, eccentricity 0.18, target drag $2\times10^{-7}$ and chaser
drag $4.5\times10^{-7}$. This is not the orbit of `config/envisat.yaml`, which has a
semi-major axis of 7,178,137 m and eccentricity 0.001. The target clock is the exact
orbit point. The independent retained plant prior is
$e\in[0.14,0.19]$, $\alpha\in[1.5,2.5]\times10^{-7}$ and
$\beta\in[3.5,5.5]\times10^{-7}$. The nominal point is
$(0.17,1.8\times10^{-7},4.2\times10^{-7})$. The gravity-gradient target
has principal inertia $(190,190,320)$ kg m² and initial body spin
$(0.0002,0.0003,0.00015)$ rad/s at anomaly zero.

At entry anomaly 4, the entry spin is the numerical model value with a
declared $10^{-8}$ rad/s component enclosure. The derived global norm bound
over $[4,4.1]$ is below $0.00094023$ rad/s. The $\kappa=80$/rad candidate
is refused; $\kappa=120$/rad passes. The requested position and sliding
widths are unchanged. The minimum sliding inward margin remains above
0.0574 m/rad² with 1 micrometre position sensing, $10^{-4}$ m/rad velocity
sensing and $10^{-5}$ m/rad² process forcing. These are declared synthetic
budgets, not measured capabilities. An independent $[7,7.1]$ window also
passes at $\kappa=120$/rad with its own entry spin enclosure.

The actual eight-port held-input replay spans anomaly $[4,4.1]$, about
140.095 physical seconds, in 204 held intervals. All 1,632 uncertain orbital
continuous-flow enclosures are proved by Arb. All 204 whole-fleet swept
collision checks pass, including finite 0.15 m bodies. Every numerical
endpoint lies inside its corresponding proved flow endpoint. Independent
observations intersect the preceding flow boxes at all 1,624 later chaser
updates, which are eight chasers at the 203 boundaries between holds. An occupancy is
the largest ratio of an error component to its half-width; 1 is the edge of the
terminal set. The numerical maximum position/sliding occupancies decrease from
0.348/0.200 to below 0.086/0.046. The largest absolute command is below
3.112 m/rad² against the 100 m/rad² component limit.

The replay begins inside the terminal set by construction. It checks that the
implemented terminal stage agrees with its proof over this window. It is not an
approach handoff. The source hashes, exact certificates, numerical
states, plots and animation are kept outside the repository.

`PhysicalTerminalRunner` was separately exercised on the same
eight-port finite window with unchanged source hashes. Its 204 holds,
1,632 flows, geometry fingerprints and all command/flow/geometry SHA-256 links
passed a complete check of the saved record. Its initial input array and first
recorded state were identical. The runner was also given the state of an unfinished
approach from a compact deployment. It returned `REFUSED_INITIAL`, executed zero
holds and preserved every supplied state. That refusal is the expected
behavior before the actual approach enters an admitted terminal set.

## 9. Unresolved Ambiguities

The error budgets and entry spin enclosure are declared assumptions. This
module derives their consequences. It does not certify an attitude sensor or supply a
flight clock. The target object integrates its attitude with DOP853, an explicit
Runge-Kutta method of order 8. This module does not bound the integration and
interpolation error of that attitude.
The global derivative bounds cover uncertainty in entry spin, while the
reference-evaluation assumptions must separately cover the actual target
preview used by the controller.

An actual approach endpoint must pass robust admission with its own state
enclosure and exact assigned body ports. The finite-window certificate must
be renewed or handed to an admitted capture phase before it expires. A
refused bound or endpoint is an unresolved sufficient proof, not a proof of
physical impossibility. Recursive feasibility of the adaptive dynamic-tube MPC
approach (ADTMPC), real-time hardware execution and contact/capture are separate
obligations.
