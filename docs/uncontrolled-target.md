# Uncontrolled rigid-body target

`RigidBodyCylinderTarget` (`orbexa.models.targets.cylinder`) models a target that
rotates freely. It has no attitude control. Its physical body spin follows Euler's
rigid-body equation. By default no torque acts on it. `gravity_gradient=True` adds the
gravity-gradient torque of a central gravity field, computed from the instantaneous
orbital radius and attitude. A target without control is therefore not always free of
torque.

`TumblingCylinderTarget` is a different model. Its Euler angles are a prescribed linear
function of the orbital anomaly.

The collision shape is a finite cylinder. The inertia is a separate body-frame
parameter. The cylinder does not imply a particular mass distribution, spacecraft
structure or flight asset. The capture stage refuses a mass and inertia that such a
cylinder cannot contain. A spacecraft drawn inside the cylinder is
a representative concept unless a specific asset and its dimensions are supplied.

`RigidBodySpacecraftTarget` (`orbexa.models.targets.spacecraft`) uses the same equations
of motion for a target made of explicit component solids. Its gravity-gradient torque is
on by default. The sensed nonlinear mission takes the geometry, inertia and initial
attitude of its target from that class. It then propagates the target's orbit and
attitude itself, in `NonlinearTargetTruth`.

`MissionScenario(target=...)` and the physical terminal stage accept the cylinder target.
The capture stage accepts an approach record that contains one. No command in this
package selects a cylinder target, and no runner in this package executes an approach
to one.

## Frames and units

The independent variable is unwrapped orbital anomaly, named `q`, in radians.
Unwrapped means that `q` continues to grow after a full revolution.
Physical time is `t`, in seconds measured from the first anomaly in the declared
domain. A prime denotes differentiation with respect to `q`; a dot denotes
differentiation with respect to `t`. The anomaly rate is `nu = dq/dt`, in rad/s.
The orbital radius is `r_o`, and its anomaly derivative is `r_o_prime`. The orbit's
drag parameter is `alpha`, which has no unit. The reference angular-momentum constant
is `h_o`, in m²/s, computed from the supplied gravitational parameter,
semi-major axis and eccentricity. The clock uses the same analytical inverse-radius
quadratic-drag orbit as the translational model:

$$
\frac{dt}{dq}=\frac{1}{\nu},\qquad
\nu(q)=\frac{h_o\exp(-\alpha q)}{r_o(q)^2},\qquad
\nu'(q)=\nu(q)\left(-\alpha-2\frac{r_o'(q)}{r_o(q)}\right).
$$

The orbital phase is zero. Without drag, perigee is then at `q=0`. For this target,
`MissionScenario` requires the same phase of its plant and refuses a nonzero
`orbit.time_periapsis`.
See [the orbital model](theory.md) for the radius formula and its approximation.
The target attitude preview uses the supplied clock as known. The mission's
orbital parameter belief is the set of eccentricity and drag values that the controller
considers possible. It affects translational prediction and tubes. It does
not enclose error in that attitude preview or its time conversion.

The initial anomaly is `q_a`. The local-vertical/local-horizontal (LVLH) frame moves with
the target. Its axes point opposite the transverse direction, radially outward and along
the orbit normal. An inertial basis is fixed. It coincides with LVLH
at `q_a`. In the planar model LVLH rotates positively by `q-q_a`
about the orbit normal. The inertial attitude matrix is `R_I`, mapping body
coordinates into the fixed inertial basis. The mission attitude is `R`, mapping
body coordinates into LVLH. The orbit-normal unit vector is `e_3=[0,0,1]^T`,
and `Z=[e_3]_cross` is its cross-product matrix. Thus:

$$
R(q)=\exp[-(q-q_a)Z]R_I(q).
$$

This frame transformation is necessary for physical torque-free motion. A target
with zero inertial spin counterrotates in LVLH as it moves around its orbit.

The scalar-last unit quaternion is `eta=[v_eta,s_eta]`, where `v_eta` contains
three vector components and `s_eta` is the scalar component. Internally it maps
body coordinates into the fixed inertial basis. `initial_quaternion` specifies
body-to-LVLH orientation at `q_a`, when those two bases coincide. Public
`quaternion_at` reports body-to-LVLH orientation; `inertial_quaternion_at` reports
body-to-inertial orientation. Both keep the propagated sign. They do not force the
scalar part to be positive.

The body-frame inertia matrix is `J`, in kg m². It must be finite, symmetric,
positive definite and physically realizable. Its sorted principal moments are
`lambda_1`, `lambda_2` and `lambda_3`. A physical mass distribution obeys the
following triangle condition because every principal moment is a sum of two
nonnegative coordinate second moments:

$$
0<\lambda_1\le\lambda_2\le\lambda_3,\qquad
\lambda_3\le\lambda_1+\lambda_2.
$$

The implementation allows relative eigensolver roundoff of `64*eps`, where
`eps` is floating-point machine epsilon, at that
boundary. A symmetric positive definite matrix alone does not satisfy this requirement.
For example, principal moments `[1,1,3]` are rejected, whereas the planar boundary
`[1,1,2]` is allowed.

The vector `omega` is angular velocity relative to inertial space, expressed in
body coordinates, in rad/s. The environmental body-frame torque is `tau_B`,
in N m. There is no target attitude-control actuation. The integrated equations
are:

$$
\dot\omega=J^{-1}(\tau_B-\omega\times J\omega),\qquad
\dot\eta=\frac12
\begin{bmatrix}s_\eta\omega+v_\eta\times\omega\\-v_\eta^T\omega\end{bmatrix}.
$$

The standard torque-free equation and conservation of inertial angular momentum
are recovered when `tau_B=0`. They follow from rigid-body angular-momentum balance. See the
[MIT rigid-body dynamics notes](https://ocw.mit.edu/courses/8-09-classical-mechanics-iii-fall-2014/d9bac33f6c60b304dc0398e99b327102_MIT8_09F14_full.pdf).
The quaternion order follows
[SciPy's quaternion convention](https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.transform.Rotation.from_quat.html).
The Euler angles use the intrinsic sequence that
[SciPy's Euler convention](https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.transform.Rotation.from_euler.html)
writes as uppercase `XYZ`.

For gravity-gradient mode, the central-body gravitational parameter is `mu`,
in m³/s². The radial unit vector in the fixed inertial basis is `rhat_I`, and
`rhat_B` is that vector expressed in body coordinates. The unit vector
`e_2=[0,1,0]^T` is the positive radial axis at the initial anomaly. The orbital
position vector is `r_I`, in meters. The torque of a spherical central field is:

$$
\hat r_I=\exp[(q-q_a)Z]e_2,\qquad
r_I=r_o(q)\hat r_I,\qquad
\hat r_B=R_I^T\hat r_I=R^T e_2,
$$

$$
\tau_B=\frac{3\mu}{r_o(q)^3}
  \left[\hat r_B\times(J\hat r_B)\right].
$$

The radial direction and the instantaneous radius come from the same analytical
orbit and clock as the attitude propagation. The code does not replace the changing rate
of an eccentric orbit by the constant mean motion of a circular one. The fixed
orbital-plane inertial basis equals an Earth-centered inertial basis up to a constant
rotation. The absolute node and inclination do not change the torque of a spherical
field. This is the leading gravity-gradient approximation for a small rigid body in
a spherical central field. The formula and required radius, inertia and attitude
inputs follow [NASA SP-8024, sections 2.5 and 4.1.6](https://ntrs.nasa.gov/api/citations/19700014113/downloads/19700014113.pdf).
ESA's [GODOT gravity-gradient torque interface](https://godot.io.esa.int/docs/api_reference/generated/generated/generated/godot.core.astro.gravityGradientTorque.html)
likewise uses the central-body-relative position and inertia in the same frame.

The inertial spin angular momentum about the target center of mass is `H_I`,
in kg m²/s. The rotational kinetic energy is `E_rot`, in joules; inertial torque
is `tau_I`, in N m, and rotational power is `P_rot`, in watts. The correct
balances for either mode are:

$$
H_I=R_IJ\omega,\quad E_{\rm rot}=\tfrac12\omega^TJ\omega,\quad
\tau_I=R_I\tau_B,\quad P_{\rm rot}=\omega^T\tau_B,
$$

$$
\dot H_I=\tau_I,\qquad \dot E_{\rm rot}=P_{\rm rot}.
$$

Gravity-gradient mode generally changes both inertial spin momentum and
rotational kinetic energy. To check such a trajectory, compare those changes with the
time integrals of `tau_I` and `P_rot`, which are the torque impulse and the torque work.
Do not expect the conservation of torque-free motion.

The implementation integrates `[t,eta,omega]` in anomaly. It divides the physical
attitude derivatives by `nu`. Each instance constructs one dense trajectory with DOP853,
an explicit Runge-Kutta method of order 8. The defaults are relative tolerance `1e-11`,
absolute tolerance `1e-13` and maximum anomaly step `0.05` rad. The initial quaternion is
normalized. Each returned quaternion sample is normalized again. Queries do not
restart, extend or mutate the trajectory. Arrays supplied at construction
are copied, and stored initial arrays are read-only.

## Docking-point derivatives

The normalized inertial body rate is `b=omega/nu`, in radians per anomaly
radian. Its cross-product matrix is `K=[b]_cross`; `K_prime` is its anomaly
derivative. The following expressions account for rigid-body acceleration,
orbital clock variation and the rotating LVLH frame:

$$
b'=\frac{\dot\omega-\omega\nu'}{\nu^2},\qquad
K'=[b']_\times,
$$

$$
R'=-ZR+RK,\qquad
R''=Z^2R-2ZRK+R(K^2+K').
$$

The desired body-fixed standoff point is `g_B`, in meters. Its LVLH position is
`p_g`; `v_g` is anomaly velocity in m/rad, and `a_g` is anomaly acceleration in
m/rad². The public state and acceleration are:

$$
p_g=Rg_B,\qquad v_g=R'g_B,\qquad a_g=R''g_B.
$$

`docking_state(g_B, q)` returns `[p_g, v_g]`, and `docking_acceleration(g_B, q)` returns
`a_g`. These methods use no finite differences of Euler angles and no formula that assumes
constant Euler rates. The reference policy `MissionReferencePolicy` and the terminal
runner call them directly.

`orientation_at(q)` returns Euler angles with
`R = Rx(roll) Ry(pitch) Rz(yaw)`. `angular_velocity_at(q)` returns derivatives
of those Euler angles **per anomaly radian**, because the target protocol
`TargetGeometry` requires them. It never returns physical body spin. The relative body
rate used for these angles is `b-R^T e_3`, which accounts for LVLH rotation.
`angular_velocity_at` raises a `ValueError` when `abs(cos(pitch)) <= 1e-8`, because the
Euler angles are singular there. A caller that needs Euler rates must handle this
exception. No other module in this package asks this target for them. The quaternion,
rotation-matrix, docking and collision queries remain valid at such an attitude.

## API

```python
from dataclasses import replace

import numpy as np

from orbexa.estimation.adaptation.belief import ParameterBelief
from orbexa.mission.approach.scenario import MissionScenario
from orbexa.models.configuration.model import SimulationConfig
from orbexa.models.targets.cylinder import RigidBodyCylinderTarget

config = SimulationConfig.load()
# The shipped target is a composite spacecraft. Declare a cylinder instead, in m.
config.target = replace(
    config.target,
    shape="cylinder",
    assignment_strategy="cylinder_side_approach_hungarian",
    limits={"target_radius": 2.5, "target_half_length": 4.0},
)
target = RigidBodyCylinderTarget.from_config(
    config,
    initial_body_angular_velocity=np.array([0.0002, 0.0003, 0.00015]),
    gravity_gradient=True,  # Optional; the default is torque-free.
)
# Illustrative prior. It is declared here, not read from the plant's truth object.
belief = ParameterBelief(
    feasible_sets={
        "eccentricity": (0.0003, 0.0017),
        "alpha": (0.8e-9, 4e-9),
        "beta": (1.8e-9, 9e-9),
    },
    estimates={"eccentricity": 0.0012, "alpha": 2.5e-9, "beta": 5e-9},
)
scenario = MissionScenario(config=config, target=target, initial_belief=belief)
print(target.attitude_model, target.anomaly_domain)
```

The example prints `gravity_gradient_rigid_body (0.0, 1.212)`. The cylinder dimensions
are illustrative. `from_config` refuses the unchanged shipped configuration, because its
target is a composite spacecraft. The prior contains the orbit values of the shipped
configuration. `MissionScenario` does not check this.

The scenario object only combines the parts of an approach: plant truth, target, fleet,
reference, safety limits, prior and controller factory. The sensed nonlinear mission does
not use the object built here. `NonlinearMissionRunner` (`orbexa.mission.runner`) runs that
mission and builds its own scenario from a composite spacecraft design. See
[the nonlinear mission](nonlinear-mission.md).

Without a `fleet` or `reference` argument, `MissionScenario` builds the generic
`FleetInitializer` and `MissionReferencePolicy`. That policy first aims every chaser at
a sphere around the target, called the shell. The shell radius is the target's
`rendezvous_radius` plus `mission.rendezvous_standoff` (m), or plus 0.2 m if that option
is smaller. For the cylinder, `rendezvous_radius` is the radius of its enclosing sphere,
enlarged by `tolerance`.

Docking starts once every chaser meets three limits. Its distance from the target center
is at least `rendezvous_radius`. The distance is also at most an outer radius plus
`mission.rendezvous_position_tolerance` (m). The outer radius is the larger of
`mission.rendezvous_capture_radius` (m) and `rendezvous_radius` plus the standoff option.
The chaser's speed is at most `mission.rendezvous_velocity_tolerance` (m/rad). Nothing
else reads these four options. The composite missions that `NonlinearMissionRunner` runs
use their deployment's `staging_position_tolerance_m` and
`staging_velocity_tolerance_m_per_rad` instead.

The spin above is an illustrative slow-debris input, not an observed or
representative population measurement. `from_config` requires this explicit
rad/s input. It deliberately ignores `target.initial_angular_velocity`, because that
option holds Euler-angle derivatives per anomaly radian. `from_config` takes geometry,
initial orientation, inertia and the analytical orbital clock from the configuration.
The optional arguments `initial_quaternion` and `inertia` replace the configured
orientation and inertia.

The target and the plant must use the same orbital clock. `MissionScenario` raises a
`ValueError` when the target's `eccentricity`, `alpha`, `mu` or `semi_major_axis` differs
from the plant truth. If a scenario injects another orbital truth, construct
the target with the matching clock parameters explicitly.

The direct constructor takes these arguments.

| Argument | Meaning | Default |
| --- | --- | --- |
| `radius`, `half_length` | Cylinder radius and half length, m | required |
| `initial_quaternion` | Scalar-last body-to-LVLH attitude at `q_a` | required |
| `initial_body_angular_velocity` | Inertial body spin in body components, rad/s | required |
| `inertia` | Body-frame inertia matrix, kg m² | required |
| `eccentricity`, `alpha`, `mu`, `semi_major_axis` | Orbital clock; `mu` in m³/s², `semi_major_axis` in m | required |
| `anomaly_domain` | First and last anomaly, rad | `(0, 2*pi)` |
| `tolerance` | Relative enlargement of the collision cylinder | `0` |
| `docking_standoff` | Distance from the cylinder side to a docking point, m | `0.12` |
| `integration_rtol`, `integration_atol` | DOP853 tolerances | `1e-11`, `1e-13` |
| `integration_max_step` | Largest anomaly step, rad | `0.05` |
| `gravity_gradient` | Whether gravity-gradient torque acts | `False` |

`from_config` also accepts `anomaly_domain`, `gravity_gradient` and the three integration
options.

`anomaly_domain=(q_a,q_b)` has finite, strictly increasing bounds. Every query
must be a finite scalar within this closed domain. The model never extrapolates.
The direct constructor defaults to `[0,2*pi]`. `from_config` defaults to zero
through `max(total_anom, num_update_steps*anom_step)` plus the longest configured
prediction horizon. For a longer mission, explicitly supply a domain that
includes every update and every preview node.

These methods give access to the motion:

| Method | Return |
| --- | --- |
| `physical_time_at(q)` | Elapsed physical seconds from `q_a` |
| `anomaly_clock(q)` | `(nu, nu_prime)` |
| `quaternion_at(q)` | Scalar-last body-to-LVLH unit quaternion |
| `inertial_quaternion_at(q)` | Scalar-last body-to-inertial unit quaternion |
| `body_angular_velocity_at(q)` | Inertial body spin in body components, rad/s |
| `body_torque_at(q)` | Applied environmental torque in body components, N m |
| `orbital_position_inertial_at(q)` | Central-body-to-target position in the fixed inertial basis, m |
| `inertial_angular_momentum_at(q)` | Spin angular momentum about the target's center of mass in inertial components, kg m²/s |
| `rotation_matrix_at(q)` | Body-to-LVLH rotation matrix, computed from the quaternion without Euler angles |
| `rotation_matrices(q)` | `(R, R_prime, R_double_prime)` in LVLH |
| `recorded_kinematics(q_values)` | Independent arrays sampled from this same target |

The recorded arrays keep the caller's order and include `anomaly`, `physical_time`,
`quaternions`, `inertial_quaternions`, `inertial_rotations`,
`body_angular_velocity`, `rotations`, `rotation_primes`,
`rotation_double_primes`, `anomaly_rate` and `anomaly_rate_prime`.
They also include `body_angular_acceleration`, `body_torque`, `inertial_torque`,
`inertial_angular_momentum`, `rotational_kinetic_energy`, `rotational_power`,
`orbital_position_inertial`, `orbital_radius` and `radial_unit_body`. All have one
entry per requested anomaly. The inertia and its principal moments are stored once, in
the target metadata of `as_dict()`.
Use the declared quaternion frame when rendering or checking conservation.
In particular, angular momentum in the rotating LVLH basis is not constant.

`as_dict()` names the attitude model, which is `torque_free_rigid_body` or
`gravity_gradient_rigid_body`. It declares the torque option, physically
realizable inertia and principal moments, initial physical spin,
quaternion ordering, frames, clock, domain, integration settings and assumptions.
It also contains the dimensions of the cylinder and its docking assignment strategy.
`collision_params` supplies the `rotation_matrix` and the matching
Euler orientation. It leaves out the Euler rates. The planner builds its preview of the
target attitude from `rotation_matrix_at`, which has no singular attitude.

## Scope

The attitude model assumes a rigid body with constant physical inertia, known
initial attitude/spin and a planar orbit. The default omits all external torque.
Gravity-gradient mode includes only the spherical central-field tidal torque.
Both omit aerodynamic, magnetic and solar-radiation torques, flexible motion,
fuel slosh and contact. The orbit drives the attitude through the known radius
and radial direction. The model neglects the effect of the attitude on the orbit. It is a
limited environmental model, not a complete prediction of a particular uncontrolled
object in low Earth orbit.

This target module supplies the free attitude motion before contact and the
standoff reference for free flight. Attachment, coupled target/chaser momentum exchange,
active detumbling and orbital disposal require their own physical models and event
conditions. Reaching the standoff is not any of those events. The
[physical mission lifecycle](mission-lifecycle.md) supplies those separate
stages. It keeps the gate and the outcome of each stage.

The arrays of `recorded_kinematics` allow the following checks of the implemented
kinematics. The package does not run them.

- Without torque, the inertial angular momentum and the rotational energy are constant.
- With gravity-gradient torque, their changes equal the torque impulse and the torque
  work.
- Quaternions have unit norm, and rotation matrices are proper.
- The physical time equals an independent integral of `1/nu`.
- The rotation derivatives agree with finite differences.

Such checks do not establish fidelity to any specific debris
object, robustness to attitude-estimation error, hardware behavior or a
continuous-time collision certificate.

This model does not decide mission success. A tube is a region around a chaser's planned
path that bounds the error of its state. In the sensed nonlinear mission, an approach
is complete only after the whole tube of every chaser meets the docking conditions at
`mpc.terminal_dwell_updates` consecutive updates. The fleet must first meet them by a
fixed arrival deadline, and it must not lose them at or after that deadline. The guide
`arrival-policy.md` gives the exact rule. A failed solve or an incomplete run stays in
the record as that outcome.
