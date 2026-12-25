# Free-flying chaser attitude before capture

`orbexa.mission.approach.physical.attitude` propagates the attitude of each finite chaser bus over a saved approach in physical seconds. Translation alone supplies no bus orientation or spin. This module starts the buses from declared attitudes, applies bounded external nozzle couples, retains the complete numerical attitude and actuator histories, and exposes the final physical states to the capture model.

The Envisat mission uses a representative 130 kg initial wet bus of radius 0.55 m, with 30 kg dry mass and 100 kg initial propellant. Its initial wet inertia is 15.73 kg m² about each axis. These are declared vehicle-concept properties. The bus starts with zero inertial angular velocity and a body-frame rotation-vector offset `[0.4, -0.3, 0.2]` rad from its assigned mounting attitude. That offset has magnitude 0.5385 rad; alignment is simulated.

## Reference and frames

Let the rotation matrix `R_T` carry target-body vectors into the Earth-centered inertial (ECI) frame. Let `n` be a recorded assigned outward surface normal, and let `t` be the normalized cross product of a target-body reference axis with `n`. The reference axis is target-body z. If `n` is almost parallel to z, with a z component of magnitude 0.99 or more, the reference axis is target-body y instead. All eight Envisat capture patches point along +z, so they use target-body y. The mounting matrix `M` has columns `n`, `t`, and `n × t`. Chaser x therefore points outward, and a gripper on chaser −x points toward the target. The desired chaser-to-ECI matrix `R_d`, desired chaser-body angular velocity `ω_d`, and desired body angular acceleration `α_d` are

$$
M=[n\quad t\quad n\times t],\qquad
R_d=R_T M,\qquad
\omega_d=M^T\omega_T,\qquad
\alpha_d=M^T\dot\omega_T.
$$

The target record must provide aligned, increasing anomaly and physical-time samples, unit body-to-ECI quaternions in scalar-last `xyzw` order, and physical target body angular velocities. Angular accelerations must also be recorded for a forced target. If a record declares a torque-free rigid body and has no angular accelerations, the module computes them from the declared inertia and Euler's equation. A gravity-gradient record without angular accelerations is rejected.

Between saved target nodes, the module uses spherical linear interpolation (SLERP) along the shortest arc for orientation and componentwise linear interpolation for the independently recorded spin and acceleration. Every saved approach node is retained exactly on the output timeline. The SLERP derivative need not equal the separately interpolated physical spin, and its acceleration need not equal the supplied acceleration. The maximum endpoint spin discrepancy against each SLERP arc rate is recorded. This is a declared numerical tracking reference, not a certified target-truth enclosure or a new target attitude integrator.

## Physical feedback and actuation

Let `R` be the actual chaser-to-ECI matrix, `ω` its inertial angular velocity expressed in the actual chaser frame, and `J` its initial wet inertia, which the controller always assumes. The transport matrix `A = RᵀR_d` maps desired-frame components into the actual chaser frame. The attitude error `e_R` is the axial vector of the skew matrix shown below, and the rate error `e_ω` compares actual spin against transported desired spin. The operator `vee` maps a skew matrix to its axial three-vector. The positive natural frequency `ν_c` and damping ratio `ζ` are controller settings, defaulting to 0.25 rad/s and 0.9.

$$
e_R=\tfrac12\operatorname{vee}(R_d^TR-R^TR_d),\qquad
e_\omega=\omega-A\omega_d,
$$

$$
\tau_{\rm request}
=\omega\times J\omega
+J[-\nu_c^2 e_R-2\zeta\nu_c e_\omega
-\omega\times(A\omega_d)+A\alpha_d].
$$

This is the geometric rigid-body tracking structure of [Lee, Leok and McClamroch](https://arxiv.org/abs/1003.2005), applied to the rotational subsystem with an explicit spacecraft actuator model. The implementation uses held feedback, saturation and a sampled interpolated reference. The paper's continuous ideal-controller stability result is not automatically a theorem for this implementation, and no global saturated tracking guarantee is claimed.

Each of three independent torque axes has a pure couple. For axis `i`, two equal signed nozzle commands act in opposite directions at opposite offsets of length `l`. The Envisat concept uses `l = 0.4 m` and active-nozzle magnitude at most `F_max = 3 N`; signed commands mean that a colocated opposed nozzle is selected when the sign changes. The requested nozzle command is clipped before forces and torque are reconstructed from the actual geometry. The ideal pair cancels net force, and the maximum axis torque is `2lF_max = 2.4 N m`.

Let `f_i` be the signed force at each location of the axis-i couple. Let `I_sp` be the specified impulse, defaulting to 300 s, and let `g_0 = 9.80665 m/s²` be standard gravity. The actual torque and total mass flow are

$$
\tau_i=2lf_i,\qquad |f_i|\le F_{\max},\qquad
\dot m_{\rm fuel}
=\frac{2\sum_i|f_i|}{g_0I_{sp}}
=\frac{\sum_i|\tau_i|}{lg_0I_{sp}}.
$$

No reaction-wheel momentum removal or unbounded virtual torque is used. The six signed commands, actual applied torque, net force, mass flow and saturation status are retained for every hold. Continuous throttling and ideal matched nozzles are explicit assumptions. No plume obstruction, minimum impulse bit, power, thermal, alignment-error or external-disturbance model is included.

By default, the controller receives the saved target attitude and the simulated bus states without sensor error. The optional `observation_callback` of `ChaserAttitudeTracker.track` replaces these inputs with observed target and bus attitudes and rates. The nonlinear completion supplies such observations. The bus motion and the final limits still use the simulated states.

## Propagation, fuel and finite-body scope

Let `q = (v,s)` be the actual body-to-ECI quaternion, with vector part `v` and scalar part `s`. Within a control hold, the applied body torque `τ` is constant. Quaternion kinematics and Euler's rigid-body equation are integrated with the fourth-order Runge–Kutta method (RK4) and quaternion normalization:

$$
\dot q=\tfrac12(s\omega+v\times\omega,\ -v^T\omega),\qquad
J\dot\omega=\tau-\omega\times J\omega.
$$

The controller computes a new torque at every original approach sample and, between these samples, at intervals of at most 0.5 s by default. Internal integration steps are at most 0.25 s by default. No Euler chart is used. The integration also accumulates ECI angular impulse and rotational work, permitting numerical checks of angular momentum and work-energy balance. These checks are numerical evidence, not validated ODE enclosures.

The caller must provide a nonnegative translational propellant debit for every bus. It is reserved before attitude propagation and carried into capture with the attitude fuel debit. The complete runner can derive this allowance from authenticated held-input interval proofs, using the [per-hold bound](mission-lifecycle.md#held-command-propellant-bound). Insufficient installed fuel is rejected; exhaustion during tracking stops before the first unexecutable hold and returns a failed result with the common fleet prefix.

The translation fuel is an upper bound, and the time at which it is burned is not carried into this module. The bus mass during the approach is therefore known only between the initial wet mass and the mass after every fuel debit. The complete timeline is replayed at both ends of that range. In the first replay the bus has the wet inertia. In the second it has already lost the whole translation debit and the attitude fuel of the first replay, while the controller still assumes the wet inertia. Both replays must pass the final limits. The returned histories are those of the second replay, and the audit holds the bus records of the first under `wet_mass_buses`. Each replay uses a constant inertia. Two passing ends are not a proof for a mass that changes between them, and the spherical specific inertia is not a tank model. Capture receives the remaining physical mass and spherical specific inertia.

A study that declares `thrust_pointing` also flies the buses during the approach itself, and the simulated thrust turns with them ([thrust direction](nonlinear-navigation.md#thrust-direction-of-a-turning-bus)). `BusAttitudeFlight` uses the feedback and the initial state of this module and the wet inertia, so the first replay repeats its motion. The audit gives the difference between the end attitude of each replay and the flown one under `difference_from_flight`. Capture starts from the second replay, whose lighter bus ends at a slightly different attitude.

The replay itself remains decoupled from the translation. The saved approach positions remain unchanged. The spherical bus envelope is orientation independent, and nozzles must lie inside it. The gripper is assumed stowed during approach; the attitude replay does not establish safe arm deployment or the swept geometry of extended appendages. Actual center-of-mass (COM) positions must separately satisfy the finite-body approach and capture gates.

## Capture interface

The tracker returns success only when the entire supplied timeline was propagated and every final orientation and inertial spin error passes its configured limit. Defaults are 0.01 rad and 10⁻⁵ rad/s. The nonlinear completion uses 0.01 rad and 10⁻³ rad/s. The spin comparison rotates the actual body rate into ECI, so the returned rate stays in the actual chaser frame even when alignment is imperfect.

```python
from orbexa.mission.approach.physical.attitude import ChaserAttitudeTracker


def align(approach, allowance):
    # allowance: translation fuel of each chaser in kg, from the propulsion study.
    attitudes = ChaserAttitudeTracker().track(
        approach,
        translation_fuel_debit_kg={
            key: allowance[key] for key in approach.actual_trajectories
        },
    )
    if not attitudes.success:
        raise RuntimeError(attitudes.message)
    return attitudes.capture_chasers, attitudes.final_attitudes
```

This example uses the default vehicle: a 12 kg wet chaser of radius 0.15 m. For another vehicle, pass `default_chaser` or `chasers` to the tracker. `complete_nonlinear_mission` passes both results to the capture model. That model also takes `target`, a `TargetPhysicalProperties` object with the mass and inertia. They must equal the recorded values `approach.target["mass_kg"]` and `approach.target["inertia_kg_m2"]`. The shape comes from the approach record and must be made of components.

`final_attitudes` supplies `(body-to-ECI quaternion, actual body angular velocity)` for each bus. `capture_chasers` supplies corresponding physical properties with both fuel debits removed. A failed result also retains its last states for diagnosis; callers must require `success` before handing them to a lifecycle stage. `to_dict()` serializes the time axis, full node and hold histories, controller/actuator settings, numerical balance audits, assumptions and final handoff data.

The capture model independently checks translation qualification, geometry, tube bounds, relative latch speed, attitude and spin. Attitude-tracking success alone does not establish a successful capture.

## External numerical evidence

Qualification artifacts belong outside the repository. The initial bounded study replayed the saved 4,851.9 s physical single-target approach. From 0.5385 rad initial orientation error and zero bus spin, the simulated bus reached 1.75 × 10⁻⁶ rad orientation error and 1.64 × 10⁻⁷ rad/s spin error. Attitude use was 6.62 × 10⁻⁵ kg with an explicit 0.02 kg translation allowance. The largest nozzle force was 0.0129 N. These are attitude-replay results for that specific saved history. Its translation used a point-mass chaser, so it is unsuitable for finite-bus capture. This guide does not name the saved run and the repository does not hold its data, so these numbers cannot be traced from here.

A separate synthetic eight-bus fixture placed COM references at 0.165 m side standoff, simulated all eight misaligned buses, and exercised a physical-attitude handoff through the rigid-latch capture gates. This fixture verifies interfaces and modeled balances. It is not an eight-agent approach result with adaptive dynamic-tube MPC (ADTMPC) or hardware capture evidence. The physical controller-run evidence must be assessed separately.

An independent integration of a non-spherical rigid body under a held torque, with the adaptive Runge–Kutta method DOP853, checked the propagation kernel, angular impulse and work-energy equations. Separate boundary probes covered nozzle saturation, fuel exhaustion without committing an unexecutable hold, invalid inertia, missing forced-target acceleration, malformed timing/quaternions and fuel-allowance scope. Passing these probes does not certify continuous collision avoidance, real thruster performance or contact mechanics.
