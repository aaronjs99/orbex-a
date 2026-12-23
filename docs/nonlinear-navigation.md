# Nonlinear reference motion and bounded navigation

The nonlinear services define a finite synthetic plant and conditional continuous enclosures. They do not establish flight qualification, atmosphere/weather coverage, sensor calibration, or a completed closed-loop mission. GEKKO/IPOPT and Carter-Humi dynamics remain the nominal planning path. The nonlinear plant, sensing and admission services must be explicitly selected by mission orchestration.

## Coordinates, clock and forces

`orbexa.models.dynamics.reference_frame.ReferenceClockFrame` is immutable. Its reference rotation obeys `C'=C Z`, with `Z p=(-p_y,p_x,0)`. Its positive rate `nu_ref(q)` defines physical seconds through `dt/dq=1/nu_ref`. The reference ellipse parameters are fixed scheduling/coordinate declarations, independent of later adaptive coefficient estimates. These axes are called `reference-orbit-frame-v1`, not the perturbed target LVLH.

Let `p=C^T(r_c-r_t)` and `w=dp/dq`. Then

    r_c = r_t + C p
    v_c = v_t + nu_ref C(w+Zp)
    r_t' = v_t/nu_ref
    v_t' = a_t/nu_ref
    p' = w
    w' = C^T(a_c-a_t)/nu_ref^2 - 2Zw - Z^2p
         - (nu_ref'/nu_ref)(w+Zp) + u.

Here the force difference excludes the applied command; physical command acceleration is `nu_ref^2 C u`. The six-state `HeldInputRequest` therefore holds the coordinate command, while physical direction/magnitude follow the declared reference schedule. This is distinct from inertial force/acceleration ZOH. Additional actuator error is a declared anomaly-acceleration inclusion in `request.acceleration_disturbance`.

`NonlinearModelBounds` supports central gravity, fixed-axis J2, and full vector isotropic quadratic drag. `ExponentialAtmosphere` declares positive scale height, nonnegative reference density, rigid atmospheric co-rotation and a constant bounded wind. Density, J2, mu, drag area/mass and atmosphere parameters may be finite intervals. Arbitrary numerical callbacks have no proof interpretation here. `radius_domain_m` applies to the entire target and chaser radius enclosures. Relative position/velocity limits are componentwise absolute bounds in m and m/rad.

Central and J2 differences use canceled inverse-power identities with `S-R=(2r.d+d.d)/(S+R)`. Differential drag similarly uses speed and density differences. This avoids subtracting wide absolute gravity fields. The same algebra functions are used with binary64 and Arb arithmetic. The numerical realization must be point-valued: choosing `model.midpoint_model()` is an explicit synthetic realization, not an implicit use of parameter truth.

Public core operations are:

- `clock.point(q)`: rotation, positive rate in 1/s, and logarithmic q derivative of rate.
- `clock.interval_bounds(q_interval)`: exact outward boxes for nine rotation entries, rate and rate derivative.
- `clock.elapsed_bounds(q_start,q_end, max_step=..., max_segments=...)`: finite-budget interval quadrature of physical duration.
- `clock.to_reference(cartesian_states,q,target_state)` and `to_inertial(relative_states,q,target_state)`: numerical frame transforms.
- `NonlinearRelativeDynamics(model,clock).target_rhs(q,target)` and `.relative_rhs(window,relative,u)`: numerical q derivatives. `window` is `.window(q,target)`, a `RelativeFieldWindow` that evaluates the frame rotation, its rate and the target-dependent factors of the gravity, J2 and drag differences once. Every chaser at the same anomaly shares it. The Arb enclosures use the same class with interval arithmetic.

## Interval propagation and regional residuals

`orbexa.proofs.nonlinear.NonlinearFlowEncloser` accepts the existing finite `ReachabilityConfig`. It evaluates the explicitly supported nonlinear algebra with Arb, proves strict interval Picard self-inclusion on each segment, and retains rational state/derivative/Picard witnesses. It refuses domain escape, incompatible identity, failed inclusion, unavailable Arb, and exhausted budgets. It never substitutes a DOP853 result for a proof.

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

The optional last argument produces own-chaser GNSS packets; the target has no assumed cooperative GNSS. `infer_target_ephemeris(gnss_packet,relative_box,clock)` uses Arb to infer target position/velocity from chaser absolute measurements and relative geometry. Callers must wait until the packet's receipt event before relying on this inferred prior. Initial velocity uncertainty comes from a declared release/navigation prior and observations, not truth velocity.

Range/bearing products are processed target-COM geometry in the reference frame. Bearing components are perturbed independently and deliberately not renormalized, preserving their deterministic component support. The range support is derived from reported range and the calibration inequality, rather than leaking hidden true range through its metadata. A target-pose packet supplies a processed matrix/rate support; no raw image, point-cloud, natural-feature association or occlusion reconstruction is claimed. Range gates are implemented. An application needing visibility/FOV/occlusion must supply those observation guarantees before treating these products as a physical sensing qualification.

`StudySensorProfile` defaults are explicit illustrative values: range noise support `0.5 mm + 20 ppm * range`, an additional bounded persistent range bias of `0.5 mm`, bearing component support `30 microrad`, target rotation operator error `1e-3`, target rate component support `1e-4 rad/s`, chaser GNSS supports `1 m` and `0.005 m/s`, latency up to `0.05 s`, and no stochastic dropout by default. Finite dropout bursts and stochastic dropout are configurable. These numbers are study assumptions, not device specifications. Sensor packet support includes declared errors; numerical synthetic truth and sensor evaluation still need their own verified numerical-error allowance for a fully rigorous synthetic-sensing claim.

GNSS and target-rate packet supports additionally retain two ULPs of each reported binary64 value, added by exact rational arithmetic to the unchanged hardware error. These allowances use the reported measurement rather than hidden truth. They cover endpoint addition rounding without changing the noise draw, bias, seed, or hardware magnitude. Range/bearing and pose-matrix products retain their separate explicit numerical evaluation reserves. The small component allowances do not qualify arbitrary perception or sensing algorithms.

`BoundedNavigationFilter(initial_relative_boxes,target_ephemeris_box,clock,model,...)` is separate from the sampler. Its inputs are authoritative initial priors, `.predict(flows_by_agent,target_flow)` and `.consume(packets)`. A point estimate is the midpoint of the retained box; it is never a truth-centered measurement. The filter verifies flow/prior/model/clock identities, narrows position with packet support, handles delayed observations through finite certified history replay, and infers/constrains target ephemeris from GNSS/relative geometry. Out-of-history or unresolved inversion/replay retains the prior. Empty intersections mark `INCONSISTENT`. A later sensor-model change requires an explicit declared transition; optional `sensor_fingerprints` can bind the allowed set from construction.

Velocity contraction is obtained from two acquired position boxes and the certified acceleration history:

    w(q1) = (p(q1)-p(q0))/(q1-q0)
            + integral((s-q0)*w'(s),s=q0..q1)/(q1-q0).

All segment acceleration boxes and nonnegative integral weights are exact. Delayed constraints are replayed to the current event before intersection. This reduces velocity uncertainty without a truth velocity packet. Dropouts lengthen prediction; they never synthesize perfect observations. Receipt timestamps are checked against the retained physical-time enclosure, and observations are never relabeled as acquired now.

The filter's target pose/rate propagation requires explicit whole-window rate and angular-acceleration bounds. Its initial defaults are study priors, not an independently proven rigid-body attitude model. A dedicated attitude inclusion or a separately justified physical bound must supply those hypotheses for occupied-geometry admission.

The pose point now advances with midpoint observed body rate and the prescribed reference-frame motion. Its support adds rate uncertainty, bounded angular acceleration, clock uncertainty, and an Arb enclosure of the floating rotation evaluation error. A delayed packet therefore does not leave its point estimate frozen at acquisition. Body-rate packet components are in target-body axes; its rotation maps that body into the reference axes.

## Sensor visibility

`VisibilityGate` (`estimation/navigation/visibility.py`) decides from truth
whether a chaser can observe the target. The fiducials are the attachment patch
points, lifted off their dilated surface along the patch normal. A fiducial is
in view when:

- the segment from the chaser to it misses every component box, each dilated by
  its geometry uncertainty; and
- it lies inside a cone of `field_of_view_half_angle_rad` about the line from
  the chaser to the target centre of mass, when a cone is declared.

The chaser sees the target when at least `minimum_visible_fiducials` are in
view. A hidden sample emits no range/bearing packet, so the filter sees a gap
and propagates, as it does for a dropout. GNSS and target-pose packets are not
gated. The cone assumes a sensor pointed at the target centre; chaser attitude
is not used.

Declare it with `sensor_visibility` in the study options. Without it every
in-range sample is visible and the run is unchanged. With it, the run metadata
records the declaration and each chaser's outage intervals under
`sensor_visibility`.

On the Envisat geometry all eight patches are on one face. From 3,000 random
directions the target is visible from about half of them at 300 m and from
0.40 at 5 m; a 0.1 rad cone lowers that to 0.06 at 5 m. A capped two-update
central run with a 1 mrad cone hid range/bearing for all eight chasers from the
start and still executed both updates on GNSS and propagation.

A capped central adaptive/dynamic run of 80 updates (76.9 s of flight, about
185 degrees of target rotation, all in the carrier transfer near 300 m) with
occlusion gating and no cone recorded no outage for any chaser: at least one
patch stayed in view throughout. The run kept its target margins, pair spacing
and tube containment. So this prefix does not exercise an outage, and no
complete mission has been run with visibility on.

## Nonlinear target truth, observed preview and occupied pose

`orbexa.models.targets.nonlinear.NonlinearTargetTruth(template,clock,point_model,initial_target_state,...)` propagates executed target ephemeris, physical seconds, scalar-last inertial quaternion and body rate together. `.propose_interval(end_q)` integrates without committing, and `.commit_interval(proposal)` extends executed coverage only. Queries beyond executed coverage refuse. The template contributes declared geometry, mass/inertia and initial body-to-reference quaternion/rate, not its analytical future trajectory. The inertial axes are the declared initial-reference basis; no GCRF or Earth-orientation epoch is inferred.

`NonlinearTargetPreview(template,clock,model_bounds,initial_target_box,preview_width_q=...)` is the separate controller proxy. `.update_observation(navestimate)` mutates that stable proxy in place from a same-model, same-clock observation. Its numerical future uses a declared midpoint physical realization. Each observation replaces the previous prediction, so the proxy answers only from the latest event to `preview_width_q` ahead. This object never receives the physical truth target. It exposes the existing geometry, rotation, docking-state/acceleration and collision-parameter duck APIs with `reference_frame_id` and `reference_clock`.

Both objects evaluate central spherical gravity-gradient torque using their actual or predicted Cartesian target position. J2 and atmosphere perturb translation; J2-specific, aerodynamic, magnetic, flexible-body and contact torque are not inferred. `recorded_kinematics` retains actual/predicted inertial target r/v and reference-rate histories with an explicit role in target metadata. Numerical preview success does not prove pose accuracy.

`orbexa.proofs.attitude.AttitudeFlowEncloser(config).enclose(initial_quaternion_box,initial_body_rate_box,target_flow,inertia,model,clock,gravity_gradient=True)` proves a finite quaternion/Euler inclusion driven by the certified nonlinear ephemeris. `enclose_observation(rotation_reference,operator_error,body_rate_box,...)` first lifts the bounded processed pose into quaternion space with a certified projection error. Initial physical unit norm is an explicit hypothesis; the exact ODE preserves it. A nonunit midpoint is not treated as a physical attitude.

The returned `AttitudeFlowCertificate` retains seven-state endpoints, full Picard witnesses, model/target/clock/source identities, a start rotation/operator-error bound, and a whole-hold relative angular-rate bound. `AttitudePoseBoundsProvider` converts its swept quaternion boxes to the rotation-entry bounds that enclose the occupied target geometry. Refused or unresolved inclusions supply no occupied-pose certificate. This is a continuous interval construction, not a maximum over numerical attitude samples.

The interval Euler equation collects identical quadratic monomials before evaluation. Gravity-gradient torque uses a continuous component-clipped radial-body extension away from the unit quaternion manifold; it equals the physical torque on every preserved unit trajectory. This limits artificial off-manifold torque growth without a numerical recenter or a truth reset. A 0.06 q forecast can still refuse if the declared box/budget becomes too broad.

Navigation can accept an explicit `initial_target_rate_box` instead of a zero-centered cube. `verify_angular_acceleration_bound(attitude_certificate)` requires the inclusion to bind the retained same-model observed rotation/error and rate prior, bounds `omega_dot=nu_ref*omega_q` over every segment, and refuses/marks the navigation inconsistent if its declared acceleration support is insufficient. A successful short numerical attitude replay is not that gate.

`AttitudeFlowCertificate.state_at(q)` supplies a checked point inclusion without changing any segment sweep. Inside a segment starting at `a`, it intersects `X(a)+(q-a)*F(Y)` with the proved swept box; exact endpoints use their endpoint witnesses. It checks exact complete segment chaining and covered clock scope. A point query cannot be used as a whole-window occupied-pose enclosure.

`simulation.nonlinear_target_bounds.preview_error_bounds(..., target_flow=full_target_certificate)` bounds moving docking goals at the declared planning nodes. The full target certificate must match the attitude forecast's target/model/clock/start/width identities, including physical-time witnesses. Direct quaternion point images remain an independent conservative calculation. With directly supplied initial pose support, a second comparison preserves the physical rotation constraint instead of treating every quaternion-box corner as a possible proper rotation.

Let `R(t)` be the physical body-to-inertial rotation, `G0` an exactly unit-quaternion normalized declared reference, and `omega0` any fixed observed numerical body-rate center. Define `G(t)=G0*exp([omega0]x*(t-t0))`. Since both `R` and the exponential are proper,

    ||R(t)-G(t)||op <= Gamma0 + integral(||omega(s)-omega0|| ds).

This follows by differentiating `R(t)*exp(-[omega0]x*(t-t0))`; the two exterior rotation factors have operator norm one. `Gamma0` adds the directly declared initial observation operator error and an Arb Frobenius bound for its projection onto `G0`. Every integral piece uses the physical body-rate support of the unchanged nonlinear Euler/Picard certificate and a positive-clock duration enclosure on an exact common cut. Arb Rodrigues evaluation, including a separate zero-spin branch, then encloses `C(q)^T*G(t(q))-Rpreview_float(q)`. Adding that explicit discrepancy gives `Gamma(q)` about the defined numerical preview. No numerical preview integration accuracy, hidden attitude sample, future observation, or nominal attitude ODE is assumed.

For a body-fixed docking point `b`, a numerical preview matrix/rate `Rbar,omegabar`, positive exact clock lower bound `nu_min`, and point rate-error norm `delta_omega`, the resulting goal bounds are

    E_position <= Gamma*||b|| + epsilon_position_eval
    E_velocity <= [Gamma+(Gamma*||omegabar||+delta_omega)/nu_min]*||b||
                  + epsilon_velocity_eval.

The evaluation defects enclose the actual numerical `docking_state` output against exact declared matrix/rate/clock arithmetic. In the rate term, `(Ractual-Rbar)*omegabar + Ractual*(omegaactual-omegabar)` uses the physical `||Ractual||op=1`. The minimum of this bound and each independent quaternion-point bound is valid for the same source-bound physical support. `proper_rotation_comparison=False` retains the quaternion-based alternative. None of these pointwise bounds narrows whole-window geometry sweeps.

Before a planning context is returned, a supplied certificate sink acknowledges one `kind='moving_goal_forecast'` event containing the complete target and attitude certificates, exact rate/clock comparison trace, node supports, numerical preview values and source identities. The retained streamed context contains the charged scalar bounds and forecast/comparison IDs; it drops full trace/point/segment payloads. Without a sink, the context explicitly retains that full witness in memory. An event given to a sink holds certificate objects; `common/serialization.canonical_json` writes it. A failed archive acknowledgment prevents planning-context return. This is prospective bounded attitude/goal prediction under the declared model, not a docking or full-mission completion claim.

## Sensed dense execution and proof blackout

Delivered position observations also constrain velocity over multiple past
baselines. If \(p_0,p_1\) are bounded positions at exact reference anomalies
\(q_0<q_1\), and \(A(s)\) encloses the admitted acceleration \(w'(s)\), then

\[
w(q_1)\in\frac{p_1-p_0}{q_1-q_0}
 +\frac{1}{q_1-q_0}\int_{q_0}^{q_1}(s-q_0)A(s)\,ds.
\]

The filter intersects this constraint for the oldest supported observation,
the original supported baseline and logarithmically spaced recent baselines.
Exact cumulative acceleration moments make each integral query inexpensive;
every query still authenticates the retained hold history. Finite-history
eviction removes unsupported baselines. A contradiction latches
`INCONSISTENT`; subsequent measurements cannot silently restart prediction.
No position support or acquisition timestamp is narrowed by this construction.

`orbexa.mission.execution.coordinator.NonlinearDenseExecutor` takes a scenario, navigation filter, separate literal `NonlinearTargetTruth`, private relative truth states, fixed clock, global model bounds, point physical realization, sensor suite, and a pure bounded actuator realization. Its controller-facing `CoupledMissionState.states` contains estimates only. `AffineActuatorRealization` supports a fixed gain/axis matrix and coordinate-acceleration bias; the applied realization must remain inside each decision's declared input support.

Install a complete `FleetAdmissionRuntime` before motion. `.flow_provider(agent,request)` caches the complete nonlinear certificate by exact request and current target identity. Each proposed performance hold checks the v2 sensed tube, measurement coverage, actual feedback reserve, command box, model/clock context, prospective regional inclusion, and a complete finite successor. Target enclosure starts from navigation, never literal truth. Every agent is selected together by the fallback runtime.

Optional `successor_preparer(projection, *, sensing_prior, certificate_sink)` receives an immutable `ProspectiveFleetEndpoint` built from all eight exact runtime requests with the full global `300` input error, the current target/time hold, observations, controller contexts and physical-model identities. The stored `active_plan.suffix(q+h)` is tried first. Only when its complete entry test fails is a fresh successor requested. The callback receives the genuine current navigation estimate, not a synthetic future observation, and returns `(FleetFallbackPlan,compact_record)`. Its full witness must acknowledge the exact projection and plan before final admission. The runtime independently checks those same cached physical flows, complete endpoint entry, geometry, identities and remaining fuel. It installs the replacement only on commit. Refused, stale, partial, unacknowledged or exceptional preparation leaves the identical stored feedback available. Blackout never requests fresh preparation.

The successor witness is written to the durable sink before the admitted-hold stage. `prospective_successor` records its projection, candidate plan and acknowledged witness IDs together with `selected_for_motion`; a prepared but rejected candidate is never labeled installed. Without a durable sink the complete witness remains in the staged envelope's `successor_witnesses` and is labeled `STAGED_OUTCOME_MEMORY`. A callback cannot install a runtime, advance navigation or alter current fuel. Near-target geometry continues a genuine current attitude inclusion through the intervening hold and complete future refuge; no future sensor receipt is assumed.

Nominal centers advance with the authenticated CH `OrbitalHoldProofService`. Its original strict Picard flow remains the continuous swept witness; a separately identified variation-of-constants certificate refines its endpoint. This analytical CH service has a nominal surrogate role in commanded coordinates; its historical physical/LVLH labels do not grant nonlinear physical/frame admission. The full exact refined endpoint enclosure is transferred to the selected floating center by enlarging Omega and Phi, including sliding-coordinate error; an unbounded RK4 endpoint reset is not used. Journals retain combined, Picard and endpoint identities. Parameter-context services may be reused; each prove operation retains the service's source-byte authenticity check. A transfer exceeding the solved stage peaks refuses the performance action. A fallback action resets the next performance center/envelopes from authoritative navigation and labels `RESET_FROM_CERTIFIED_NAVIGATION`; it does not claim that the old ADTMPC tube continued.

Physical tube membership is relational: `|p-center_p|<=Omega` and `|w-center_w+Lambda*(p-center_p)|<=Phi`. Initial entry or changed tube data requires the complete current navigation box to satisfy both inequalities by exact rational corner bounds. After a successful performance hold the executor retains a private immutable `PhysicalTubeWitness` bound to exact q, center, Phi, Omega, Lambda, physical model and clock. It carries the prior admitted first-exit comparison and certified continuous nominal endpoint transfer. A later navigation rectangle may contain unreachable position/velocity corner combinations; that rectangle need not itself fit the physical relational tube when the prior witness still matches. The current measurement-error bound, hardware/reserve gates, full physical flow and prospective residual region are checked again. A stale or changed witness restores full-box initialization; fallback clears every performance witness and outwardly derives the next reset from authoritative navigation.

The nonnegative sensed v2 sample-hold algebra is independently evaluated over the exact binary input rationals. Effective disturbance and input reserves round upward. Arb exponentials enclose the positive Phi/Omega comparison endpoints, and exact outward sums transfer the CH endpoint uncertainty to the chosen float center. Both initial and transferred bounds must fit the declared stage peaks strictly; refusal reports the maximum excess. Staged `performance_tube_proofs` retain initialization or prior-witness ID, complete exact forcing, regional residual/box, physical flow, measurement support and nominal transfer. Completion `physical_tube_witnesses` bind those IDs and the parent witness. This is a conditional mathematical induction under the declared model/sensing/implementation-error assumptions, separate from numerical truth diagnostics and hardware timing qualification.

An optional nonzero `DynamicTubeSpec.nominal_endpoint_error_abs` declares six prospective center-transfer allowances. The NLP can reserve their positive comparison forcing before solving: `Fnum=alpha*(epsilon_v+Lambda*epsilon_p)/(1-exp(-alpha*h))` and `Gnum=Lambda*epsilon_p/(1-exp(-Lambda*h))`, with the zero-gain limits given by division by `h`. These affect prediction and resulting peaks; physical forcing and ancillary reserves retain their original meanings. Every actual certified endpoint defect must fit the declared epsilon componentwise, and every performance hold must equal that exact budgeted dense width. A shorter scoped hold selects the stored feedback; no implicit budget scaling is asserted. Absent or all-zero budgets preserve the prior strict-peak behavior. Actual transfers, epsilon, width and identities are retained in the proof record.

Optional prospective `stage_peak_padding_abs` places positive Phi/Omega margin in all node-to-peak NLP inequalities before optimization; its enlarged peaks enter the same forcing, reserve and geometry constraints. It does not change execution's strict initial/endpoint comparisons. Source snapshots retain that declared padding. Refused peak comparisons retain structured initial/transferred bounds, peaks, q/h and exact excess in the performance attempt; a failed candidate is not repaired after solving.

`control.nonlinear_flow.bound_nominal_coefficients(q_interval,nominal_parameters,precision_bits=128)` supplies frozen `NominalCoefficientBounds` with exact row-major 18-component acceleration matrix and three-component drift enclosures, row views, absolute and variation upper bounds, and source identity. It uses the same fixed Arb CH expression as the nominal service and residual. The executor independently invokes that expression on the exact outer interval, requires the effective first-stage coefficient/variation and residual bounds to dominate their sources, requires zero `delta_A` for this protocol, and binds residual nominal/model/clock/target/region/input fields. Eta must cover the global admitted actuation error, extra disturbance and declared numerical reserve. Used first-stage arrays, parameters, context and residual records are checked again each hold. Feedback uses a locally regenerated declared CH matrix. Mutating a candidate callback or source cannot relabel a different forcing bound.

The configured feedback numerical reserve is verified for each known held command. A shared point-q Arb nominal matrix and exact rational measurement-minus-center, sliding coordinate, saturation and gain products enclose the ideal executable command. The actual binary64 `u_nom+feedback` must lie within the declared numerical reserve of that enclosure. This covers matrix evaluation, state subtraction, saturation arithmetic and final command addition without observing truth. `performance_feedback_coefficients` and each `feedback_evaluation` retain the complete proof inputs, command/evaluation enclosure and IDs used by the next physical-tube witness. Environmental forcing is still bounded over whole regional sets; this finite command check does not replace that obligation.

Each dense hold ends no later than the current installed feedback segment. A segment boundary can split the configured hold; execution continues until the exact outer endpoint. Journals retain `exact_hold_width`, and control means/effort must be weighted by these widths. No requested hold crosses a bound's scope. Planning contexts must start at the exact outer event; physical admission continues to use the global model even when the nominal regional residual uses a validated contracted physical hull.

The literal target proposes an executed numerical interval without committing; relative numerical holds use that one shared target ephemeris. The complete fleet and target then commit together. Sensor generation and numerical containment/occupied-component/peer-spacing diagnostics happen on this separate truth path. Diagnostic samples do not replace continuous interval admission. Journals retain selected command versus actual applied realization, sensor/profile identities, proof and fallback identities, and the nominal transfer/reset policy.

Relative numerical truth uses adaptive DOP853 with `rtol=1e-11`, `atol=1e-10`, and maximum anomaly step `min(hold_width,.0001)`. Its independent interval admission remains unchanged. Finite far-release/rendezvous/near-patch comparisons against h/8 refinement and continuous Arb enclosures support this numerical policy; they are not a global solver-error theorem or a flight timing guarantee.

Static collision declarations are cached only from the immutable target template and copied for public callers; every query still evaluates its current dynamic rotation. Numerical occupied-union diagnostics can query the same immutable geometry directly without reconstructing exact vertices or serializing geometry hashes. Immutable clock/model fingerprints are cached from explicit declaration fields. These caches do not cache mutable observations or bypass any proof/admission check.

When proof is deliberately unavailable, the already admitted finite feedback plan is selected before any fresh flow is considered. `BlackoutObservationPropagator` advances its valid relative boxes using the installed global drift/input bounds and finite sensor-error horizon. The blackout path invokes no new nonlinear or nominal flow service. `BlackoutNavigationEstimate` explicitly withholds a current target ephemeris rather than relabeling stale data. `.recover_navigation()` later replays retained actual input boxes through validated dynamics and intersects recovered packets; unresolved recovery cannot enable a new performance plan.

`.advance(...)` returns `NonlinearExecutionStep`, compatible with `ExecutionStep`, with per-hold `control_sources`, actual numerical truth, navigation estimate, membership transitions, delivered packets, and audit journal. Initial q0 sensor acquisition occurs once, pending receipts are retained, and `.drain_delivered_packets()` exposes only arrived products. A contracted planning model requires an explicit `planning_model_validator(submodel,globalmodel)` membership-evidence callback and parameter/core-axis containment; admission retains its global prior. Target-parameter contraction also needs a compatible target forecast. Exact fallback maximum hold must cover `exact(config.anom_step)/feedback_substeps`, including its exact binary-rational interpretation.

Before any numerical motion proposal or physical commit, the archive emits `ADMITTED_BEFORE_MOTION` with the admitted decision, initial observations and complete current target/relative/nominal witnesses. A supplied `certificate_sink` must finish its durable write before returning. The subsequent `APPLIED_HOLD_COMPLETE` keeps the full executable/runtime record and refers to that witness through the shared `staged_identity`; full flow payloads need not be written again. Without a sink, the bounded current outcome retains these full events in memory. `retain_journal=False` suppresses the executor's cumulative hold list while preserving the current outcome's completed holds for a streaming recorder.

An exception after motion emits `ASSUMPTION_VIOLATION` and raises `NonlinearExecutionFailure`, carrying `.outcome`, `.event`, `.staged_archive`, `.actual_committed_q`, `.actual_truth_relative`, and `.target_state`. Its exact physical endpoint is retained even when navigation, runtime bookkeeping or sink acknowledgement failed. Controller state remains an estimate; neither a truth reset nor a clock pause is inferred. The failed executor cannot silently resume. A failed sink also leaves an explicit unconfirmed-persistence marker and the full staged witness in the exception. A sink that wrote completion and then failed acknowledgement can leave both completion and violation events; any violation makes the run invalid.

Runtime/timeout exceptions from target or normal fallback-navigation proof services use the installed finite blackout policy. A nominal-surrogate service outage refuses the candidate performance action and selects the installed fallback. An admitted performance flow must remain available in its exact cache. Finite blackout endpoint propagation is checked on a candidate observer/time before motion and installed only after physical commit. Rejected performance feedback is not recorded as executed ancillary feedback: fallback ancillary is explicitly zero under that label, while its complete applied fallback command remains recorded.

## Declared command-dependent actuation support

`CommandDependentActuationPrior(gain_error,tilt_rad,bias_abs,round_relative,round_absolute,command_abs_limit)` is a typed prospective study declaration supplied through the executor's `actuation_prior` argument. For a known command `u`, it produces

    eta_i(u) = theta*(1+g)*sqrt_upper(sum(u_j^2)) + g*abs(u_i) + b
               + round_relative*sqrt_upper(sum(u_j^2)) + round_absolute.

For a proper tilt `R` and bounded diagonal gain `D`, `R*D-I=(R-I)*D+(D-I)`, `||R-I||2<=theta`, and `||D||2<=1+g` give this component bound. Its magnitude is determined by the declared prior and commanded input, independently of the actual realized matrix. Default study declarations are `g=.001`, `theta=.001 rad`, `b=.2 m/rad²`, numerical reserves `1e-10*||u||+1e-9`, and component command cap `100000 m/rad²`. The maximum component allowance at that cap is about `273.5784 m/rad²`, within the existing global `300` support. These remain synthetic study assumptions.

The constructor independently validates the supported `AffineActuatorRealization`. It clips the actual matrix diagonal into the declared `[1-g,1+g]` range to obtain a proof-only `Dproxy`, and checks exact outward row norms of `M-Dproxy` plus conservative binary64 evaluation error against the fixed declared slope. A gamma16/underflow allowance covers the supported affine evaluation. This establishes the needed component envelope and can cover a superset of exact proper `R*D` matrices; it does not identify an actual tilt/gain decomposition. The record retains the exact matrix/bias, source-bound prior and validation identities. Changing either realization or prior after validation refuses before motion. Neither the validation row norms nor physical truth set the controller's error allowance.

The NLP forcing, performance admission input boxes, fallback invariance/geometry and resource charges retain the global `300` support. Navigation additionally propagates a separate validated flow using `command +/- eta(command)` after checking it is a subset of the admitted box. Stage archives retain both `flows` and `navigation_flows`; records retain `admission_input_supports`, typed `navigation_input_supports`, both flow ID maps and the prior/validation identities. `navigation_prediction_input_supports` names the boxes actually used by prediction. If a subset proof cannot be established while a complete admitted flow remains available, prediction conservatively uses that full flow and records the wider request explicitly. Blackout selection/observation propagation retains its global invariant bound; later recovery may use the justified subset of each known held command. Membership transitions bind that actual input-support source as well as the observation identity.

## Parameter membership and integration boundary

`NonlinearMembershipContractor(encloser,max_boxes).contract(candidate_models,transitions,clock=clock)` consumes typed `NonlinearTransitionObservation`s with initial/observed relative boxes, actual command/disturbance/timing boxes, and target initial state/time. Optional target observations can also rule out a candidate. A physical parameter candidate is removed only when a **proven** target or relative endpoint set is disjoint from the observation set. Failed inclusion and budget-limited candidates remain unresolved and retained. This is not the old CH RK4 contractor.

For stationary inverse-radius drag, the convention `a_D=-sigma*rho*|v|v/2` gives `alpha=sigma_target*rho_ref*r_ref/2` and `beta=sigma_chaser*rho_ref*r_ref/2`. Under exponential co-rotating drag these are surrogate nominal coefficients; actual osculating eccentricity need not be constant under J2. Keep physical parameter membership distinct from nominal coefficient fitting.

`NonlinearMissionRunner` connects bounded navigation, sensed ancillary reserves, validated occupied pose, physical endpoint transfer and finite fleet continuation. Each actual run still needs its complete admission journal and successful arrival, contact and continuation gates before a full mission claim.

Membership records retain candidate and composite observation IDs, available target/flow fingerprints and statuses, and a rejection/retention reason. They do not retain candidate endpoint boxes or complete candidate-specific interval flow witnesses. Independently checking a parameter rejection therefore requires source-bound replay of that candidate inclusion; verifying the global safety journal alone does not establish that separate result. Failed or budget-limited inclusions retain the candidate.

Generated probe/evidence files belong outside this repository. No repository test or validation infrastructure is introduced by these modules.
