# Nonlinear reference motion and bounded navigation

The nonlinear services simulate the spacecraft motion with a synthetic model (the plant). They also prove continuous bounds on that motion over finite intervals. These bounds hold under the declared assumptions. The services do not establish flight qualification, atmosphere/weather coverage, sensor calibration, or a completed closed-loop mission. The nominal plan comes from IPOPT, through GEKKO or CasADi, with the Carter-Humi (CH) dynamics, a simplified model of relative motion with quadratic drag. Mission orchestration must select the nonlinear plant, sensing and admission services explicitly; `orbexa.mission.runner.NonlinearMissionRunner` does so.

## Coordinates, clock and forces

`orbexa.models.dynamics.reference_frame.ReferenceClockFrame` is immutable. Its reference rotation obeys `C'=C Z`, with `Z p=(-p_y,p_x,0)`. Its positive rate `nu_ref(q)` defines physical seconds through `dt/dq=1/nu_ref`. The parameters of the reference ellipse are fixed declarations. Later adaptive estimates of the model coefficients do not change them. These axes are called `reference-orbit-frame-v1`. They are not the local-vertical local-horizontal (LVLH) axes of the perturbed target.

Let `p=C^T(r_c-r_t)` and `w=dp/dq`. Then

    r_c = r_t + C p
    v_c = v_t + nu_ref C(w+Zp)
    r_t' = v_t/nu_ref
    v_t' = a_t/nu_ref
    p' = w
    w' = C^T(a_c-a_t)/nu_ref^2 - 2Zw - Z^2p
         - (nu_ref'/nu_ref)(w+Zp) + u.

Here the force difference excludes the applied command; physical command acceleration is `nu_ref^2 C u`. The six-state `HeldInputRequest` therefore holds the coordinate command, while physical direction/magnitude follow the declared reference schedule. This differs from holding an inertial force or acceleration constant (a zero-order hold). An additional actuator error is declared as an acceleration box in m/rad² in `request.acceleration_disturbance`.

`NonlinearModelBounds` supports central gravity, fixed-axis J2, and full vector isotropic quadratic drag. `ExponentialAtmosphere` declares positive scale height, nonnegative reference density, rigid atmospheric co-rotation and a constant bounded wind. Density, scale height, co-rotation, wind, J2, mu and the drag parameters `sigma_target` and `sigma_chaser` may be finite intervals. The reference radii and the J2 axis are single values. Arbitrary numerical callbacks have no proof interpretation here. `radius_domain_m` applies to the entire target and chaser radius enclosures. Relative position/velocity limits are componentwise absolute bounds in m and m/rad.

Central and J2 differences use canceled inverse-power identities with `S-R=(2r.d+d.d)/(S+R)`. Differential drag similarly uses speed and density differences. This avoids subtracting wide absolute gravity fields. The same algebra functions are used with binary64 and Arb arithmetic. The numerical realization must be point-valued: choosing `model.midpoint_model()` is an explicit synthetic realization, not an implicit use of parameter truth.

Public core operations are:

- `clock.point(q)`: rotation, positive rate in 1/s, and logarithmic q derivative of rate.
- `clock.interval_bounds(q_interval)`: exact outward boxes for the nine rotation entries, the rate and its logarithmic q derivative.
- `clock.elapsed_bounds(q_start,q_end, max_step=..., max_segments=...)`: finite-budget interval quadrature of physical duration.
- `clock.to_inertial(relative_states,q,target_state)`: numerical transform of relative states `[p,w]` to inertial position in m and velocity in m/s.
- `NonlinearRelativeDynamics(model,clock).target_rhs(q,target)` and `.relative_rhs(window,relative,u)`: numerical q derivatives. `window` is `.window(q,target)`, a `RelativeFieldWindow` that evaluates the frame rotation, its rate and the target-dependent factors of the gravity, J2 and drag differences once. Every chaser at the same anomaly shares it. The Arb enclosures use the same class with interval arithmetic. `NonlinearFlowEncloser` keeps its last windows, clock values and model parameters, because the target flow, the flow of every chaser and the replay of a late measurement query the same anomalies.

## Interval propagation and regional residuals

`orbexa.proofs.nonlinear.NonlinearFlowEncloser` takes a `ReachabilityConfig`, which sets its step sizes and its finite work budget. It evaluates the supported nonlinear equations with Arb, the interval arithmetic of the `python-flint` package. On each segment it proves strict interval Picard self-inclusion: the start box plus the integral of the derivative over a candidate box lies strictly inside that candidate box. The exact solution then stays in the candidate box for the whole segment. The certificate retains the state, derivative and Picard boxes as rational numbers. Its status is `PROVEN`, `UNRESOLVED` or `UNAVAILABLE`. Domain escape, incompatible identity, failed inclusion and an exhausted budget give `UNRESOLVED`. A missing `python-flint` gives `UNAVAILABLE`. The result of a numerical integrator (DOP853) is never used as a proof.

The end of a segment of width $h$ starts from the box $[p, w]$, and $A$ is the range of the acceleration over the candidate box. The velocity ends in $w + hA$. In the relative state the derivative of the position is exactly $w$, so the position ends in

$$
p + h w + \int_0^h (h-s)\, a(s)\, ds \subseteq p + h w + \tfrac{1}{2} h^2 A ,
$$

because $A$ is convex. The first-order bound $p + hW$ takes the velocity $W$ from the candidate box. That box also contains the velocity change during the segment and the padding of the Picard search, and neither is an error of the position. In one hold of a trial without measurements, the first-order bound added 162 µm to the half-width of the position, and this one adds 140 µm. The target is integrated in SI units, and its position keeps the first-order bound.

    target = encloser.enclose_target(
        initial_target_box, (q0,q0), (dq,dq), model, clock,
        initial_time_s=(t0_lower,t0_upper))
    relative = encloser.enclose_relative(
        HeldInputRequest(initial_relative_box, command_box,
                         (q0,q0), (dq,dq), extra_acceleration_box),
        target, model, clock)

The target is enclosed once per fleet hold. `TargetEphemerisCertificate` is a six-state inertial SI `FlowCertificate` with additional `physical_time_initial`, `physical_time_endpoint`, `physical_time_swept`, and segment time boxes. Internally its Picard proof includes physical time as a seventh state. Relative certificates retain `[p,w]`, the exact q hold and a target-certificate fingerprint. They identify model `nonlinear-reference-relative-v1` and frame `reference-orbit-frame-v1`.

Identity keys are `plant_fingerprint`, `target_model_fingerprint`, `clock_fingerprint`, and `target_flow_fingerprint`; target certificates use the target/clock keys. Loaded source hashes are included in clock/model/backend declarations. Do not mix cached certificates after any declaration or source change. Use exact endpoint sums from the certificates; a rounded float `q+dq` can be outside the exact target coverage and is intentionally refused. A target certificate with an uncertain start `[s0,s1]` covers an independent absolute anomaly only on `[s1,s0+dq]`; a relative request with the same start interval shares the start event and is covered over its whole hold.

`bound_residual(q_interval,target_flow,regional_state_box,input_box,nominal_parameters,model,clock)` encloses the exact nonlinear-minus-CH acceleration over the complete supplied region. Common input, Coriolis and centrifugal terms cancel algebraically before evaluation. A proven `RegionalResidualCertificate.upper_bounds` gives exact rational componentwise forcing bounds in m/rad². Its fingerprint binds the region and all models. Nominal keys are `eccentricity`, `alpha`, `beta`, optional `semi_major_axis`, `mu`, and `theta0`.

A caller must prove that the prospective true flow and nominal+tube stay in that regional box. A bound from a 20 m domain does not admit a 300 m release. Add the resulting residual, sensing-feedback perturbation, actuator error and nominal numerical defect to their declared tube forcing/reserve contracts. Merely calling this service does not change existing planner or guard behavior.

`swept_physical_velocity` in a relative certificate denotes `nu_ref*w`, the physical derivative of its reference-coordinate relative position. The inertial relative velocity used by contact is `nu_ref*C*(w+Zp)`. Consumers must choose explicitly. Target pose must also be transformed into the identical reference frame using its own physical-time rotation enclosure.

## Sensor products and state estimation

`orbexa.estimation.navigation.sensors.SensorSuite` is the truth-side generator. Its `sample(q=...,physical_time_s=...,relative_states=...,target_rotation=...,target_angular_velocity=...,chaser_inertial_states=...)` produces immutable `SensorPacket`s. A controller receives packets, not this sampler or its truth arguments.

The optional last argument produces satellite-navigation (GNSS) packets for each chaser's own state. The target is not assumed to have a cooperative GNSS receiver. `infer_target_ephemeris(gnss_packet,relative_box,clock)` in `orbexa.estimation.navigation.target_pose` uses Arb to infer target position/velocity from chaser absolute measurements and relative geometry. Callers must wait until the packet's receipt event before relying on this inferred prior. Initial velocity uncertainty comes from a declared release/navigation prior and observations, not truth velocity.

Range/bearing products are processed geometry of the target's center of mass (COM) in the reference frame. Bearing components are perturbed independently and deliberately not renormalized, preserving their deterministic component support. The range support is derived from reported range and the calibration inequality, rather than leaking hidden true range through its metadata. A target-pose packet supplies a processed matrix/rate support; no raw image, point-cloud, natural-feature association or occlusion reconstruction is claimed. Range gates are implemented: by default a chaser closer than 0.01 m or farther than 1000 m gets no range/bearing packet. The study option `sensor_visibility` adds a synthetic occlusion and field-of-view gate (see [Sensor visibility](#sensor-visibility)). Neither gate describes a real device. An application must supply its own visibility, field-of-view and occlusion guarantees before treating these products as a physical sensing qualification.

`StudySensorProfile` defaults are explicit illustrative values: range noise support `0.5 mm + 20 ppm * range`, an additional bounded persistent range bias of `0.5 mm`, bearing component support `30 microrad`, target rotation operator error `1e-3`, target rate component support `1e-4 rad/s`, chaser GNSS supports `1 m` and `0.005 m/s`, latency up to `0.05 s`, no processing delay, no measurements between chasers ([when the target is lost](#a-chaser-that-loses-the-target-is-located-by-its-peers), [when it is in view](#directions-from-several-chasers-replace-the-distance)), and no stochastic dropout by default. `processing_delay_s` is a constant time that every packet waits after its arrival, so that the computation of a command may take that long ([schedule](mission-readiness.md#computing-time-of-every-command)). Finite dropout bursts and stochastic dropout are configurable. These numbers are study assumptions, not device specifications. Sensor packet support includes declared errors; numerical synthetic truth and sensor evaluation still need their own verified numerical-error allowance for a fully rigorous synthetic-sensing claim.

GNSS and target-rate packet supports additionally retain two units in the last place (ULP) of each reported binary64 value. Exact rational arithmetic adds them to the unchanged hardware error. These allowances use the reported measurement rather than hidden truth. They cover endpoint addition rounding without changing the noise draw, bias, seed, or hardware magnitude. Range/bearing and pose-matrix products retain their separate explicit numerical evaluation reserves. The small component allowances do not qualify arbitrary perception or sensing algorithms.

`BoundedNavigationFilter(initial_relative_boxes,target_ephemeris_box,clock,model,...)` is separate from the sampler. Its inputs are authoritative initial priors, `.predict(flows_by_agent,target_flow)` and `.consume(packets)`. A point estimate is the midpoint of the retained box; it is never a truth-centered measurement. The filter verifies flow/prior/model/clock identities, narrows position with packet support, carries delayed observations to the present with the certified motion of the retained holds, and infers/constrains target ephemeris from GNSS/relative geometry. Out-of-history or unresolved inversion/replay retains the prior. Empty intersections mark `INCONSISTENT`. So does a packet from a sensor model outside the allowed set. The optional `sensor_fingerprints` argument declares that set at construction. Without it, the first admitted packet fixes the one allowed model.

Velocity contraction is obtained from two acquired position boxes and the certified acceleration history:

    w(q1) = (p(q1)-p(q0))/(q1-q0)
            + integral((s-q0)*w'(s),s=q0..q1)/(q1-q0).

A part $b$ of the range error stays the same in all ranges of one chaser (`range_bias_m`). It must not count twice in `p(q1)-p(q0)`. With the range $r$ that still holds $b$ and the unit vector $u$ from the target to the chaser, $p = r u - b u$, so

$$
p(q_1) - p(q_0) = r_1 u_1 - r_0 u_0 - b\,(u_1 - u_0).
$$

The direction hardly turns between two measurements, so $b$ nearly cancels. The filter intersects this box with the difference of the two position boxes. The position itself keeps the whole error, because no measurement separates $b$ from the distance. Trials show the effect [on the arrival](arrival-policy.md#larger-range-errors).

All segment acceleration boxes and nonnegative integral weights are exact. The same sums carry a delayed box from its acquisition `q0` to the current event `q1` in one step before the intersection:

    w(q1) = w(q0) + integral(w'(s),s=q0..q1)
    p(q1) = p(q0) + (q1-q0)*w(q0) + integral((q1-s)*w'(s),s=q0..q1).

A delayed target state is carried with the derivative boxes of the retained target flows. A packet that does not narrow the target state of its own event changes nothing, because the current box already follows from that state. This reduces velocity uncertainty without a truth velocity packet. Dropouts lengthen prediction; they never synthesize perfect observations. Receipt timestamps are checked against the retained physical-time enclosure, and observations are never relabeled as acquired now.

The filter's target pose/rate propagation requires explicit whole-window rate and angular-acceleration bounds. Its initial defaults are study priors, not an independently proven rigid-body attitude model. A dedicated attitude inclusion or a separately justified physical bound must supply those hypotheses for occupied-geometry admission.

The pose point advances with the midpoint observed body rate and the prescribed reference-frame motion. Its support adds rate uncertainty, bounded angular acceleration, clock uncertainty, and an Arb enclosure of the floating rotation evaluation error. A delayed packet therefore does not leave its point estimate frozen at acquisition. Body-rate packet components are in target-body axes; its rotation maps that body into the reference axes.

## Sensor visibility

`VisibilityGate` (`estimation/navigation/visibility.py`) decides from truth
whether a chaser can observe the target. The fiducials are the attachment patch
points, lifted off their dilated surface along the patch normal. A fiducial is
in view when:

- the segment from the chaser to it misses every component box, each dilated by
  its geometry uncertainty; and
- it lies inside a cone of `field_of_view_half_angle_rad`, when a cone is declared.

`boresight` sets the cone axis. `target-center`, the default, is the line from the
chaser to the target centre of mass, as for a camera on its own pointing mount.
`docking-axis` is the inward normal of the chaser's pad. A camera fixed to the bus looks
along it when the bus holds its mounting attitude, which is the attitude that the chaser
attitude stage tracks during the whole approach.

The chaser sees the target when at least `minimum_visible_fiducials` are in
view. A hidden sample emits no range/bearing packet, so the filter sees a gap
and propagates, as it does for a dropout. The fleet shares one target-pose
measurement, and it stops while no chaser sees the target. GNSS packets are not
gated. The gate assumes the mounting attitude itself, not the error with which
the bus tracks it.

Declare it with `sensor_visibility` in the study options. Without it every
in-range sample is visible and the run is unchanged. With it, the run metadata
records the declaration, each chaser's outage intervals and those of the target
pose under `sensor_visibility`. `study-metrics.json` gives the number, total and longest
duration of these gaps under `visibility_gaps`.

The central mission of study v14 shows which camera is enough. The gate was evaluated
afterwards at its 871 recorded update times, with occlusion included and one visible
patch required:

| Camera | Half-angle | Result |
|---|---|---|
| Fixed to the bus, along the docking axis | 18 deg or more | No chaser loses the target |
| Fixed to the bus, along the docking axis | 15 deg | All eight lose it, 42 to 47 updates each |
| Pointed at the target centre | 45 deg | No chaser loses the target |
| Pointed at the target centre | 30 deg | Two chasers lose it, near the pads |
| Pointed at the target centre | 20 deg | Four chasers lose it, for 108 to 167 updates |

A camera fixed to the bus is therefore enough on this approach, because the chasers come
in along the spin axis. With the replayed attitude in place of the mounting attitude, a
30 deg camera never loses the target. A 25 deg camera loses it only at 3 updates at the
start, while the bus turns out of its initial 31 deg misalignment.

With a 0.05 rad camera along the docking axis, no chaser sees the target from the start.
The filter then propagates the declared prior. Over four updates the half-width of the
target's body rate grew from (0.0020, 0.0020, 0.0080) to (0.0024, 0.0026, 0.0082) rad/s,
where the declared acceleration bound alone would add about 0.019 rad/s. The run then
stopped, because the uncertainty of the chaser positions exceeded the error budget of the
stored fallback plan. That was a flown run; the table above is only a check at
recorded times.

### A chaser that loses the target is located by its peers

A camera that points at the target sees less of it the closer the chaser is. In the
robustness case `visibility` four of the eight chasers lost it 2.2 to 2.5 m from its center
and the [mission failed](claims.md#the-camera-that-lost-the-target). The other four saw the
target all the time.

With `peer_links` in the sensor profile, a chaser from which the target is hidden measures
the range and the bearing to its nearest peers that see the target. `peer_links` is the
largest number of peers, and `peer_range_error_m` and `peer_bearing_error` bound the errors
of the range and of each bearing component. A peer behind the target is left out. Other
chasers do not block the line. The dropout probability and the latency of the profile apply
as well.

The measured vector $d$ runs from the peer $j$ to the chaser $i$. Both positions belong to
the same event $q_0$, so

$$
p_i(q_0) = p_j(q_0) + d \in P_j(q_0) \oplus D,
$$

where $P_j$ is the box of the peer at that event and $D$ the box of the measurement. The box
of the peer includes its own measurement of the same event if that has arrived. The filter
then uses the sum like a position that the chaser measured itself: it bounds the velocity
with earlier positions and carries the result to the present. The error of the peer is added
in full, so the boxes stay valid although both chasers use the same measurement. With
`peer_links` 0, the default, nothing changes.

With two peers the failed case then
[completed its mission](claims.md#the-camera-mission-with-measurements-between-the-chasers). Its
four blind chasers knew their positions to 3 mm at the arrival, where the failed mission had
reached 29 mm.

This needs a link between the chasers and a sensor that works between them in every
direction. The model of both is a declaration, not a real device.

### Directions from several chasers replace the distance

A tumbling target carries no reflectors, so its distance is hard to measure. Its direction
is easier. With `peer_links_in_view` in the sensor profile, a chaser that sees the target
also measures its nearest peers. The fleet then finds its position from directions, as in
triangulation.

A chaser at $p = r u$ measures $r \in [r^-, r^+]$ and $u \in U$. For any vector $n$ the product
$n \cdot p$ lies in $[r^-, r^+] \cdot (n \cdot U)$, the space between two parallel planes. If $n$ is
perpendicular to the measured direction, this slab contains the line of sight, and its width
is the error of the direction times the distance. The error of the distance hardly matters.
`Sighting.slabs` makes one slab along the line of sight and two that contain it.

Every slab around a peer $p_j$, moved by the box $D$ of the measured vector $d = p_i - p_j$,
also holds $p_i$. Two lines of sight that are not parallel then bound $p_i$ in every
direction. Each measured vector serves both of its chasers.

`slab_enclosure` proves a box around the points that lie in the state box and in all slabs.
For an axis $e$ and any weights $w_k$,

$$
e \cdot p = \sum_k w_k\,(n_k \cdot p) + \Big(e - \sum_k w_k n_k\Big) \cdot p,
$$

where slab $k$ bounds $n_k \cdot p$ and the state box bounds the last term. The bound holds for
every choice of the weights. Floating-point numbers therefore only choose them: three slabs
at a time give $w = N^{-1} e$, and the three with the smallest width are kept. The bounds
themselves are exact rational numbers, rounded outward to floating-point numbers at the end.

The filter does this (`locate`) once for every chaser and event after it has read the new
packets, so the order in which they arrive does not matter. All results are intersections
of valid boxes. [Trials](arrival-policy.md#directions-instead-of-distances) show what this is
worth at the arrival. With `peer_links_in_view` 0, the default, nothing changes.

### Checks at recorded times

On the Envisat geometry all eight patches are on one face. From 3,000 random
directions the target is visible from about half of them at 300 m and from
0.40 at 5 m; a 0.1 rad cone lowers that to 0.06 at 5 m. A capped two-update
central run with a 1 mrad cone hid range/bearing for all eight chasers from the
start and still executed both updates on GNSS and propagation.

The central case completed a whole mission with the 30 deg camera fixed to the bus and
occlusion checked ([record](claims.md#the-same-mission-with-a-declared-camera)). No chaser
lost the target at any sample, so this mission does not show how the filter bridges a gap.

The gate was also applied afterwards to the complete central approach of study v14, at
its 871 update points:

- Occlusion without a cone hides nothing, even when all eight patches must be in view.
- A 0.35 rad cone hides up to 17% of the samples of a chaser, only close to the target.
- A 0.1 rad cone hides 41% to 51%, also only close to the target, and then blinds the
  whole fleet. The cone points at the centre of mass, and the patch beside a docking
  chaser lies outside it. A cone along the real sensor axis needs the chaser attitude.

Neither gives an outage in the middle of the approach, so the filter's response to a
gap was measured with declared blackouts instead (`dropout_bursts_s`). A central run of
40 updates had no measurement of any kind for 1, 2 and 4 s:

| Blackout (s) | Largest position half-width before, at its peak and about 2 s after (mm) | Same times without a blackout (mm) |
|---|---|---|
| 8 to 9 | 7.6, 10.5, 7.6 | 7.6, 7.7, 7.3 |
| 14 to 16 | 7.7, 9.7, 6.0 | 7.6, 6.1, 5.9 |
| 24 to 28 | 5.2, 8.4, 6.6 | 5.2, 5.3, 5.5 |

The values are the largest over the fleet and the axes, taken at the update points. The
true states stayed inside the estimate at every update. All holds after the first update
ran under the optimizer's commands, as in the run without blackouts. This run covers the
transfer near 300 m only. Missions with longer blackouts close to the target are described
with the [arrival attempts](arrival-policy.md#further-attempts).

## Nonlinear target truth, observed preview and occupied pose

`orbexa.models.targets.nonlinear.NonlinearTargetTruth(template,clock,point_model,initial_target_state,...)` propagates executed target ephemeris, physical seconds, scalar-last inertial quaternion and body rate together. `.propose_interval(end_q)` integrates without committing, and `.commit_interval(proposal)` extends executed coverage only. A query beyond the executed coverage raises an error. The template contributes declared geometry, mass/inertia and initial body-to-reference quaternion/rate, not its analytical future trajectory. The inertial axes are the declared initial-reference basis. They are not tied to a standard celestial frame such as GCRF or to an Earth-orientation epoch.

`NonlinearTargetPreview(template,clock,model_bounds,initial_target_box,preview_width_q=...)` is the separate controller proxy. `.update_observation(navestimate)` updates this proxy in place from an observation with the same model and clock. Its numerical prediction uses the midpoint of each declared parameter interval. Each observation replaces the previous prediction, so the proxy answers only from the latest event to `preview_width_q` ahead. This object never receives the physical truth target. It offers the same geometry, rotation, docking-state, docking-acceleration and collision-parameter methods as the other target models. It also carries `reference_frame_id` and `reference_clock`.

Both objects evaluate central spherical gravity-gradient torque using their actual or predicted Cartesian target position. J2 and atmosphere perturb translation; J2-specific, aerodynamic, magnetic, flexible-body and contact torque are not inferred. `recorded_kinematics` retains actual/predicted inertial target r/v and reference-rate histories with an explicit role in target metadata. Numerical preview success does not prove pose accuracy.

`orbexa.proofs.attitude.AttitudeFlowEncloser(config).enclose(rotation_reference,operator_error,body_rate_box,target_flow,inertia,model,clock)` encloses the target attitude along the certified nonlinear ephemeris, with central gravity-gradient torque. It splits the horizon into pieces no wider than `max_step`. The mission uses one piece per planning step.

On each piece the nominal attitude and body rate are Taylor polynomials of the declared motion. The proof does not trust them: it encloses what they leave of the equations of motion and adds it to the error. Let the physical attitude be the nominal one followed by a turn of angle $\varphi$, and let $d$ be the physical minus the nominal body rate. Then

$$
\varphi' \le \nu^{-1}\,\|d\| + \rho,
$$

with the clock rate $\nu$ and the residual $\rho$ of the nominal attitude. The angle grows only as fast as the body rates differ. It does not widen with the turning itself, as a box around the quaternion does. The rate error follows the linearized Euler equation. Its transition matrix is enclosed too, and the quadratic rest and the torque error for the angle $\varphi$ are added. The bounds hold on a piece once a candidate maps strictly inside itself. The assumption is that the physical attitude is a proper rotation inside the observed support.

The returned `AttitudeFlowCertificate` retains the polynomials, the bounds of every piece, the largest angular acceleration and the model/target/clock/source identities. `segment_at(q)` returns the piece at an anomaly and `nominal_box(start,end,arithmetic)` the bounds of the nominal rotation over a window with the largest error angle. `AttitudePoseBoundsProvider` in `orbexa.mission.safety.geometry` uses them for the occupied target geometry. Bounds that do not close give `UNRESOLVED` and supply no occupied-pose certificate. This is a continuous construction, not a maximum over sampled attitudes.

Navigation can accept an explicit `initial_target_rate_box` instead of a zero-centered cube. `verify_angular_acceleration_bound(attitude_certificate)` requires the certificate to start from the retained same-model observed rotation/error and to cover the rate prior, compares its largest angular acceleration, and refuses when its declared acceleration support is insufficient. A refusal stops planning for that update and leaves the retained boxes valid, because the last verified flow still covers the motion. The filter keeps that flow and cuts its predicted rate box to the rates that the flow proves, so a gap in the pose measurements widens the rate only as fast as the proved rotation spreads. Prediction beyond the end of the last verified flow raises an error. A successful short numerical attitude replay is not that gate.

`orbexa.mission.safety.target_bounds.preview_error_bounds(attitude,preview,clock,chasers,query_anomalies)` bounds moving docking goals at the declared planning nodes. The physical attitude differs from the nominal one by at most the proved angle `phi`, which is `2*sin(phi/2)` in the operator norm, or 2 when `phi` reaches 3 rad. The distance between the nominal matrix and the numerical preview matrix is added:

    Gamma(q) = 2*sin(phi/2) + ||Rnominal(q) - Rpreview_float(q)||F.

The accuracy of the numerical preview is therefore never assumed, and no hidden attitude sample or future observation is used.

For a body-fixed docking point `b`, a numerical preview matrix/rate `Rbar,omegabar`, positive exact clock lower bound `nu_min`, and point rate-error norm `delta_omega`, the resulting goal bounds are

    E_position <= Gamma*||b|| + epsilon_position_eval
    E_velocity <= [Gamma+(Gamma*||omegabar||+delta_omega)/nu_min]*||b||
                  + epsilon_velocity_eval.

The evaluation defects enclose the actual numerical `docking_state` output against exact declared matrix/rate/clock arithmetic. In the rate term, `(Ractual-Rbar)*omegabar + Ractual*(omegaactual-omegabar)` uses the physical `||Ractual||op=1`. These pointwise bounds do not narrow whole-window geometry sweeps.

Before a planning context is returned, a supplied certificate sink acknowledges one `kind='moving_goal_forecast'` event containing the complete target and attitude certificates, bounds at every node, numerical preview values and source identities. For docking, the sink also receives one `kind='prospective_contact_forecast'` event with each chaser's contact speed and reach limits and its goal-speed bound at every planning node. The retained streamed context contains the charged scalar bounds and forecast IDs; it drops the full records. Without a sink, the context explicitly retains that full witness in memory. An event given to a sink holds certificate objects; `common/serialization.canonical_json` writes it. A failed archive acknowledgment prevents planning-context return. This is prospective bounded attitude/goal prediction under the declared model, not a docking or full-mission completion claim.

## Sensed dense execution and proof blackout

Delivered position observations also constrain velocity over multiple past
baselines. If $p_0,p_1$ are bounded positions at exact reference anomalies
$q_0<q_1$, and $A(s)$ encloses the admitted acceleration $w'(s)$, then

$$
w(q_1)\in\frac{p_1-p_0}{q_1-q_0}
 +\frac{1}{q_1-q_0}\int_{q_0}^{q_1}(s-q_0)A(s)\,ds.
$$

An earlier observation is supported while the filter still retains every hold
since its acquisition. The filter intersects this constraint for the oldest
supported observation, for the supported one that arrived first, and for the
observations 1, 2, 4, 8, … places before the current one. The filter keeps exact
cumulative moments of the acceleration boxes, so one query of the integral is
cheap. Each prediction adds the moments of its hold and drops those of an evicted
hold. A contradiction latches `INCONSISTENT`; subsequent
measurements cannot silently restart prediction. No position support or
acquisition timestamp is narrowed by this construction.

`orbexa.mission.execution.coordinator.NonlinearDenseExecutor` takes a scenario, navigation filter, separate literal `NonlinearTargetTruth`, private relative truth states, fixed clock, global model bounds, point physical realization, sensor suite, and a pure bounded actuator realization. Its controller-facing `CoupledMissionState.states` contains estimates only. `AffineActuatorRealization` supports a fixed gain/axis matrix and coordinate-acceleration bias; the applied realization must remain inside each decision's declared input support.

Install a complete `FleetAdmissionRuntime` before motion. `.flow_provider(agent,request)` caches the complete nonlinear certificate by exact request and current target identity. Each proposed performance hold checks the [sensed tube](sensed-tube.md), measurement coverage, actual feedback reserve, command box, model/clock context, prospective regional inclusion, and a complete finite successor. Target enclosure starts from navigation, never literal truth. Every agent is selected together by the fallback runtime.

Optional `successor_preparer(projection, *, sensing_prior, certificate_sink)` receives an immutable `ProspectiveFleetEndpoint`. It is built from the exact runtime request of every chaser with the full global input error of `300 m/rad²`, the current target/time hold, observations, controller contexts and physical-model identities. The rest of the installed plan, `runtime.active_fallback.suffix(q+h)`, is tried first. A fresh successor is requested only when that suffix does not contain every hold endpoint, or when its complete fuel reserve exceeds the fuel left after the hold. The callback receives the genuine current navigation estimate, not a synthetic future observation, and returns `(FleetFallbackPlan,compact_record)`. Before it returns, it must pass its full witness to `certificate_sink`. The witness must contain the exact projection and name the returned plan. The runtime independently checks those same cached physical flows, complete endpoint entry, geometry, identities and remaining fuel. It installs the replacement only on commit. Refused, stale, partial, unacknowledged or exceptional preparation leaves the identical stored feedback available. Blackout never requests fresh preparation.

The successor witness is written to the durable sink before the admitted-hold stage. `prospective_successor` records its projection, candidate plan and acknowledged witness IDs together with `selected_for_motion`; a prepared but rejected candidate is never labeled installed. Without a durable sink the complete witness remains in the staged envelope's `successor_witnesses` and is labeled `STAGED_OUTCOME_MEMORY`. The callback must not install a runtime, advance navigation or change the current fuel. The executor compares this state before and after the callback, and a change stops the run with an error. Near-target geometry continues a genuine current attitude inclusion through the intervening hold and complete future refuge; no future sensor receipt is assumed.

Nominal centers advance with the authenticated CH `OrbitalHoldProofService`. Its original strict Picard flow remains the continuous swept witness; a separately identified variation-of-constants certificate refines its endpoint. This analytical CH service has a nominal surrogate role in commanded coordinates; its historical physical/LVLH labels do not grant nonlinear physical/frame admission. The full exact refined endpoint enclosure is transferred to the selected floating center by enlarging Omega and Phi, including sliding-coordinate error; an unbounded RK4 endpoint reset is not used. Journals retain combined, Picard and endpoint identities. Parameter-context services may be reused; each prove operation retains the service's source-byte authenticity check. A transfer exceeding the solved stage peaks refuses the performance action. A fallback action resets the next performance center/envelopes from authoritative navigation and labels `RESET_FROM_CERTIFIED_NAVIGATION`; it does not claim that the old ADTMPC tube continued.

Physical tube membership is relational: `|p-center_p|<=Omega` and `|w-center_w+Lambda*(p-center_p)|<=Phi`. Initial entry or changed tube data requires the complete current navigation box to satisfy both inequalities by exact rational corner bounds. After a successful performance hold the executor retains a private immutable `PhysicalTubeWitness` bound to exact q, center, Phi, Omega, Lambda, physical model and clock. It carries the prior admitted first-exit comparison and certified continuous nominal endpoint transfer. A later navigation rectangle may contain unreachable position/velocity corner combinations; that rectangle need not itself fit the physical relational tube when the prior witness still matches. The current measurement-error bound, hardware/reserve gates, full physical flow and prospective residual region are checked again. A stale or changed witness restores full-box initialization; fallback clears every performance witness and outwardly derives the next reset from authoritative navigation.

The nonnegative sensed v2 sample-hold algebra is independently evaluated over the exact binary input rationals. Effective disturbance and input reserves round upward. Arb exponentials enclose the positive Phi/Omega comparison endpoints, and exact outward sums transfer the CH endpoint uncertainty to the chosen float center. Neither the initial nor the transferred bounds may exceed the declared stage peaks. The comparison is exact and adds no tolerance; a refusal reports the maximum excess. Staged `performance_tube_proofs` retain initialization or prior-witness ID, complete exact forcing, regional residual/box, physical flow, measurement support and nominal transfer. Completion `physical_tube_witnesses` bind those IDs and the parent witness. This is a conditional mathematical induction under the declared model/sensing/implementation-error assumptions, separate from numerical truth diagnostics and hardware timing qualification.

An optional nonzero `DynamicTubeSpec.nominal_endpoint_error_abs` declares six prospective center-transfer allowances. The NLP reserves their positive comparison forcing before solving: `Fnum=alpha*(epsilon_v+Lambda*epsilon_p)/(1-exp(-alpha*H))` and `Gnum=Lambda*epsilon_p/(1-exp(-Lambda*H))`. `H` is the exact dense hold width of the plan, and the zero-gain limits are given by division by `H`. These affect prediction and resulting peaks; physical forcing and ancillary reserves retain their original meanings. A performance hold of width `h` must satisfy `0<h<=H`; a longer hold selects the stored feedback. Every certified endpoint defect must fit `epsilon*h/H` componentwise. The scaled budget keeps both reset allowances valid, because `(1-exp(-a*t))/a` is concave in `t` and zero at `t=0`. An absent or all-zero budget leaves only the stage-peak comparison. Actual transfers, epsilon, both widths and identities are retained in the proof record.

Optional prospective `stage_peak_padding_abs` places positive Phi/Omega margin in all node-to-peak NLP inequalities before optimization. The enlarged peaks enter the same forcing and reserve terms and the recursion of the position tube. In this way they also widen the node tubes that the geometry constraints use. The padding does not change the initial and endpoint peak comparisons made at execution. Source snapshots retain that declared padding. Refused peak comparisons retain structured initial/transferred bounds, peaks, q, h and the maximum excess in the performance attempt; a failed candidate is not repaired after solving.

`orbexa.proofs.nonlinear.bound_nominal_coefficients(q_interval,nominal_parameters,precision_bits=128)` supplies frozen `NominalCoefficientBounds` with exact row-major 18-component acceleration matrix and three-component drift enclosures, row views, absolute and variation upper bounds, and source identity. It uses the same fixed Arb CH expression as the nominal service and residual. The executor independently invokes that expression on the exact outer interval, requires the effective first-stage coefficient/variation and residual bounds to dominate their sources, requires zero `delta_A` for this protocol, and binds residual nominal/model/clock/target/region/input fields. Eta must cover the global admitted actuation error, extra disturbance and declared numerical reserve. Used first-stage arrays, parameters, context and residual records are checked again each hold. Feedback uses a locally regenerated declared CH matrix. Mutating a candidate callback or source cannot relabel a different forcing bound.

The configured feedback numerical reserve is verified for each known held command. A shared point-q Arb nominal matrix and exact rational measurement-minus-center, sliding coordinate, saturation and gain products enclose the ideal executable command. The actual binary64 `u_nom+feedback` must lie within the declared numerical reserve of every point of that enclosure. This covers matrix evaluation, state subtraction, saturation arithmetic and final command addition without observing truth. `performance_feedback_coefficients` and each `feedback_evaluation` retain the complete proof inputs, command/evaluation enclosure and IDs used by the next physical-tube witness. Environmental forcing is still bounded over whole regional sets; this finite command check does not replace that obligation.

Each dense hold ends no later than the current installed feedback segment and lasts no longer than the `maximum_hold` of any controller in it. A segment boundary or a smaller `maximum_hold` splits the configured hold; execution continues until the exact outer endpoint. The study option `near_feedback_subdivisions` divides the configured hold when every chaser is inside the near radius of the target. The shipped study sets it to 4. The near radius is `near_target_radius_m`, 30 m by default, and the planner raises it for a large target or chaser. Journals retain `exact_hold_width`, and control means/effort must be weighted by these widths. No requested hold crosses a bound's scope. Planning contexts must start at the exact outer event; physical admission continues to use the global model even when the nominal regional residual uses a validated contracted physical hull.

The literal target proposes an executed numerical interval without committing; relative numerical holds use that one shared target ephemeris. The complete fleet and target then commit together. Sensor generation and numerical containment/occupied-component/peer-spacing diagnostics happen on this separate truth path. Diagnostic samples do not replace continuous interval admission. Journals retain selected command versus actual applied realization, sensor/profile identities, proof and fallback identities, and the nominal transfer/reset policy.

Relative numerical truth uses adaptive DOP853 with `rtol=1e-11`, `atol=1e-10`, and maximum anomaly step `min(hold_width,.0001)`. Its independent interval admission remains unchanged. Finite far-release/rendezvous/near-patch comparisons against h/8 refinement and continuous Arb enclosures support this numerical policy; they are not a global solver-error theorem or a flight timing guarantee.

Static collision declarations are cached only from the immutable target template and copied for public callers; every query still evaluates its current dynamic rotation. Numerical occupied-union diagnostics can query the same immutable geometry directly without reconstructing exact vertices or serializing geometry hashes. Immutable clock/model fingerprints are cached from explicit declaration fields. These caches do not cache mutable observations or bypass any proof/admission check.

When proof is deliberately unavailable, the already admitted finite feedback plan is selected before any fresh flow is considered. `BlackoutObservationPropagator` advances its valid relative boxes using the installed global drift/input bounds and finite sensor-error horizon. The blackout path invokes no new nonlinear or nominal flow service. `BlackoutNavigationEstimate` explicitly withholds a current target ephemeris rather than relabeling stale data. `.recover_navigation()` later replays retained actual input boxes through validated dynamics and intersects recovered packets; unresolved recovery cannot enable a new performance plan.

`.advance(...)` returns `NonlinearExecutionStep`, compatible with `ExecutionStep`, with per-hold `control_sources`, actual numerical truth, membership transitions, delivered packets, and audit journal. `.navigation.estimate()` returns the navigation estimate. Initial q0 sensor acquisition occurs once, pending receipts are retained, and `.drain_delivered_packets()` exposes only arrived products. A contracted planning model requires an explicit `planning_model_validator(submodel,globalmodel)` membership-evidence callback and parameter/core-axis containment; admission retains its global prior. Target-parameter contraction also needs a compatible target forecast. The configured dense hold is `exact(config.anom_step)/feedback_substeps`, taken as an exact rational of the stored binary value.

Before any numerical motion proposal or physical commit, the archive emits `ADMITTED_BEFORE_MOTION` with the admitted decision, initial observations and complete current target/relative/nominal witnesses. A supplied `certificate_sink` must finish its durable write before returning. The subsequent `APPLIED_HOLD_COMPLETE` keeps the full executable/runtime record and refers to that witness through the shared `staged_identity`; full flow payloads need not be written again. Without a sink these events are dropped, so a caller that needs this evidence must supply one. `retain_journal=False` suppresses the executor's cumulative hold list while preserving the current outcome's completed holds for a streaming recorder.

An exception during `.advance(...)` emits `ASSUMPTION_VIOLATION` and raises `NonlinearExecutionFailure`, carrying `.outcome`, `.event`, `.staged_archive`, `.actual_committed_q`, `.actual_truth_relative`, and `.target_state`. The event field `physical_motion_committed` says whether the interrupted hold had already moved the fleet. The exact physical endpoint is retained even when navigation, runtime bookkeeping or sink acknowledgement failed. Controller state remains an estimate; neither a truth reset nor a clock pause is inferred. The failed executor cannot silently resume. A failed sink also leaves an explicit unconfirmed-persistence marker and the full staged witness in the exception. A sink that wrote completion and then failed acknowledgement can leave both completion and violation events; any violation makes the run invalid.

Runtime/timeout exceptions from target or normal fallback-navigation proof services use the installed finite blackout policy. A nominal-surrogate service outage refuses the candidate performance action and selects the installed fallback. An admitted performance flow must remain available in its exact cache. Finite blackout endpoint propagation is checked on a candidate observer/time before motion and installed only after physical commit. Rejected performance feedback is not recorded as executed ancillary feedback: fallback ancillary is explicitly zero under that label, while its complete applied fallback command remains recorded.

## Declared command-dependent actuation support

`CommandDependentActuationPrior(gain_error,tilt_rad,bias_abs,round_relative,round_absolute,command_abs_limit)` is a typed prospective study declaration supplied through the executor's `actuation_prior` argument. For a known command `u`, it produces

    eta_i(u) = theta*(1+g)*sqrt_upper(sum(u_j^2)) + g*abs(u_i) + b
               + round_relative*sqrt_upper(sum(u_j^2)) + round_absolute,

and a further term for the thrust direction of a turning bus, when the study declares it
([below](#thrust-direction-of-a-turning-bus)).

For a proper tilt `R` and bounded diagonal gain `D`, `R*D-I=(R-I)*D+(D-I)`, `||R-I||2<=theta`, and `||D||2<=1+g` give this component bound. Its magnitude is determined by the declared prior and commanded input, independently of the actual realized matrix. Default study declarations are `g=.001`, `theta=.001 rad`, `b=.2 m/rad²`, numerical reserves `1e-10*||u||+1e-9`, and component command cap `100000 m/rad²`. The maximum component allowance at that cap is about `273.5783 m/rad²`, within the global `300 m/rad²` support. These remain synthetic study assumptions.

The constructor independently validates the supported `AffineActuatorRealization`. It clips the actual matrix diagonal into the declared `[1-g,1+g]` range to obtain a proof-only `Dproxy`, and checks exact outward row norms of `M-Dproxy` plus conservative binary64 evaluation error against the fixed declared slope. A gamma16/underflow allowance covers the supported affine evaluation. This establishes the needed component envelope and can cover a superset of exact proper `R*D` matrices; it does not identify an actual tilt/gain decomposition. The record retains the exact matrix/bias, source-bound prior and validation identities. Changing either realization or prior after validation refuses before motion. Neither the validation row norms nor physical truth set the controller's error allowance.

The NLP forcing, performance admission input boxes, fallback invariance/geometry and resource charges retain the global `300` support. Navigation additionally propagates a separate validated flow using `command +/- eta(command)` after checking it is a subset of the admitted box. Stage archives retain both `flows` and `navigation_flows`; records retain `admission_input_supports`, typed `navigation_input_supports`, both flow ID maps and the prior/validation identities. `navigation_prediction_input_supports` names the boxes actually used by prediction. If a subset proof cannot be established while a complete admitted flow remains available, prediction conservatively uses that full flow and records the wider request explicitly. Blackout selection/observation propagation retains its global invariant bound; later recovery may use the justified subset of each known held command. Membership transitions bind that actual input-support source as well as the observation identity.

## Thrust direction of a turning bus

The nozzles are fixed to the bus, and the bus turns while a command is held. Let the
controller resolve a command with the measured attitude, extrapolated to the middle of the
hold. Let `e` be the attitude error, `r` the rate error, `w` the largest body rate, `a` the
largest angular acceleration, `n` the largest rate of the reference frame and `h` the
longest hold in seconds. At every time of the hold the force direction differs from the
command by a rotation of at most

    p = e + r*h/2 + a*(h/2)^2/2 + (w + n)*h/2.

Rotation angles add at most, which gives the sum. `ThrustPointingBound` computes `p`, and
the prior adds

    p*((1+g) + 2*(theta*(1+g) + round_relative))*sqrt_upper(sum(u_j^2))

to every component of `eta(u)`. The force may change within the hold. The flow proof
stays valid, because its Picard inclusion uses the complete input box at every time and
only needs an input that is bounded and measurable
([argument](continuous-safety.md#continuous-picard-enclosure)). The linked membership estimator treats the mounting
error and the bias as fixed over the flight, and lets the pointing part change in every
hold.

The simulated force follows the simulated bus. `BusAttitudeFlight`
(`mission/approach/physical/flight.py`) flies the attitude of every chaser during the
approach, with the feedback, the sensor errors and the time grid of the
[attitude replay](chaser-attitude.md) with full tanks. At the start of a hold the command
is resolved into bus axes with the measured attitude, extrapolated to the middle of the
hold. `BusActuatorRealization` then turns the force with the true attitude for the rest of
the hold. If the turn exceeds `p`, the mission stops. The thrust does not act on the
attitude: the nozzles of the attitude control are separate torque couples, and the
translation thrust is assumed to pass through the center of mass.

For `e = 0.0003 rad`, `r = 1e-5 rad/s`, `w = 0.05 rad/s` and `a = 0.05 rad/s²` the bound is
`p = 0.00108 rad`. The central mission of study v17 declares these limits, charges the bound
in every hold and allows 500 m/rad² for the complete actuator error. All eight chasers kept
the limits, with at most 0.0421 rad/s and 0.0221 rad/s²
([record](claims.md#record-of-the-central-mission)).

Study v14 flew the same case without `thrust_pointing`. Its largest command had
50,384 m/rad² in one component, and the complete error for it, mounting and pointing
together, is at most 158 m/rad². Tracking, collision and fuel admission charged
300 m/rad² in every hold, so they already covered the coupling. The navigation filter did
not, because it used the smaller bound without `p`.

## Parameter membership and integration boundary

`NonlinearMembershipContractor(encloser,max_boxes).contract(candidate_models,transitions,clock=clock)` consumes typed `NonlinearTransitionObservation`s with initial/observed relative boxes, actual command/disturbance/timing boxes, and target initial state/time. Optional target observations can also rule out a candidate. A physical parameter candidate is removed only when a **proven** target or relative endpoint set is disjoint from the observation set. Failed inclusion and budget-limited candidates remain unresolved and retained. The shipped study selects `LinkedNonlinearMembershipContractor` (`linked-affine-window-v1`), which links the retained transitions of each chaser through one fixed actuator matrix and bias. It also removes a candidate only on proven disjointness. It falls back to the independent contractor when a transition lacks an exact clock, agent, command or fixed-affine declaration.

For stationary inverse-radius drag, the convention `a_D=-sigma*rho*|v|v/2` gives `alpha=sigma_target*rho_ref*r_ref/2` and `beta=sigma_chaser*rho_ref*r_ref/2`. Under exponential co-rotating drag these are surrogate nominal coefficients; actual osculating eccentricity need not be constant under J2. Keep physical parameter membership distinct from nominal coefficient fitting.

`NonlinearMissionRunner` connects bounded navigation, sensed ancillary reserves, validated occupied pose, physical endpoint transfer and finite fleet continuation. Each actual run still needs its complete admission journal and successful arrival, contact and continuation gates before a full mission claim.

Membership records retain candidate and composite observation IDs, available target/flow fingerprints and statuses, and a rejection/retention reason. The linked contractor also records the linked start boxes, the shared input boxes and the actuator cells before and after the test. Membership records do not retain candidate endpoint boxes or complete candidate-specific interval flow witnesses. Independently checking a parameter rejection therefore requires source-bound replay of that candidate inclusion; verifying the global safety journal alone does not establish that separate result. Failed or budget-limited inclusions retain the candidate.

Generated probe and evidence files stay out of commits. `.gitignore` excludes `data/` and `results/`. These modules add no test or validation infrastructure to the repository.
