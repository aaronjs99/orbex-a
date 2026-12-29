# ORBEX-A architecture

In the sensed nonlinear mission, the controller gets its data from simulated sensors.
The code keeps five things apart: the physical truth, the bounded measurements, the
nominal plans from IPOPT, the admission of commands, and the recorded evidence. A *hold*
is a control interval with a constant command. *Admission* is the set of checks that a
hold must pass before the spacecraft move. A *tube* is the region around a nominal path
in which the actual state must stay.

The Python package is `orbexa`. Its source is the folder `scripts/`.

## Entry points and composition

`NonlinearMissionRunner` runs one approach. It takes a truth case
(`IndependentTruthCase`), the study options (`NonlinearStudyOptions`), a vehicle design
(`SpacecraftMissionDesign`) and the configuration (`SimulationConfig`). The truth case
sets the simulated eccentricity, drag, target spin and noise seed.

`orbexa-run-nonlinear` creates a `StudyArmRequest` for `run_study_arm`. This function
copies the source, the configuration, the spacecraft file and the study file into a new
output directory. Then it runs one arm of the study: adaptive or frozen belief, with
dynamic or fixed bandwidth. An approach that stops at the update limit does not count as
a completed mission. `resume_study_arm` continues a stopped arm from its last snapshot.
It uses the source that was copied into the run directory.

`LiveSimulationService` uses the same runner, planner, executor and completion. It runs
one job at a time in a separate worker process. Before a job starts, the service copies
the source, the configuration and the spacecraft file into the job directory. The worker
sends its committed results, and the browser page displays them.

A live run takes three values from the page: release distance, cluster spacing and
target spin rate. For every other study option it uses the default of
`NonlinearStudyOptions`, not a study file. The page also sets the true spin rate; the
rest of the truth case is fixed. A live run always has eight chasers. Neither entry
point implements a second controller or a second physical model.

```mermaid
flowchart TD
    CLI[StudyArmRequest and frozen study arm] --> R[NonlinearMissionRunner]
    LIVE[LiveSimulationService worker] --> R
    R --> TR[Separate target and relative physical truth]
    TR --> SS[SensorSuite truth-side sampler]
    SS --> NAV[BoundedNavigationFilter]
    NAV --> PRE[Observed NonlinearTargetPreview]
    NAV --> AD[NonlinearMissionAdaptation and membership]
    AD --> PL[NonlinearMissionPlanner]
    PRE --> PL
    PL --> GK[Path and tube program in IPOPT]
    GK --> PROP[Performance proposal]
    NAV --> SAFE[NonlinearSafetyPlanner and finite backup]
    SAFE --> ADM[FleetAdmissionRuntime]
    PROP --> ADM
    FLOW[NonlinearFlowEncloser and AttitudeFlowEncloser] --> PL
    FLOW --> ADM
    ADM --> EX[NonlinearDenseExecutor]
    EX --> TR
    EX --> NAV
    EX --> ARC[Staged and applied hold archive]
    EX --> REC[NonlinearMissionRecorder]
    REC --> RAW[Saved approach result]
    RAW --> COMP[Authenticated completion boundary]
    ARC --> COMP
    COMP --> LIFE[Finite contact and physical lifecycle]
    RAW --> PROJ[StudioDataset]
    LIFE --> LPROJ[LifecycleDataset]
    PROJ --> STUDIO[One MissionStudio replay]
    LPROJ --> STUDIO
```

The arrows show responsibility and data flow. The truth reaches the controller through
sensor packets and navigation. The recorded truth, and the check that it lies in the
tubes, are separate outputs.

## Package boundaries

The source folders follow the responsibilities at run time. Package `__init__` files
re-export nothing, so callers import each class or function from the module that defines
it. There are no forwarding modules.

| Layer | Package | Responsibilities | Guide |
|---|---|---|---|
| 1 | `common/` | Solver records, project paths, serialization, intervals, geometry algebra and explicit configuration and data IO | [package table](../scripts/common/README.md) |
| 2 | `models/` | Structured configuration, force and frame dynamics, spacecraft and patch geometry, target motion | [theory](theory.md), [Envisat](envisat.md), [target](uncontrolled-target.md) |
| 3 | `proofs/` | Arb interval flows, held-input and attitude enclosures, and coasts over whole orbits | [continuous safety](continuous-safety.md), [held flow](orbital-held-flow.md), [passive safety](passive-safety.md) |
| 4 | `control/` | MPC, tube algebra, actuation, finite fallback and terminal admission | [theory](theory.md), [sensed tube](sensed-tube.md), [fallback](fleet-fallback.md) |
| 5 | `estimation/` | Navigation, conservative membership and adaptation | [navigation](nonlinear-navigation.md), [drag identifiability](drag-identifiability.md) |
| 6 | `solvers/` | Coupled path and tube program for IPOPT through GEKKO or CasADi, and the SciPy backend | [solver acceptance](nonlinear-solver.md) |
| 7 | `evidence/` | Journals, proof archives, source freezing and recorded-data projections | [package table](../scripts/evidence/README.md) |
| 8 | `mission/` | Approach, safety planning, execution, contact, attached flight, lifecycle and recording | [mission](nonlinear-mission.md), [contact](finite-contact.md), [attached flight](attached-flight.md), [lifecycle](mission-lifecycle.md) |
| 9 | `studies/` | Matched adaptive/frozen by dynamic/fixed arms, their records and metrics | [configuration](configuration.md) |
| 10 | `figures/` | Plots, renderers, publishing and the browser Studio assets | [package table](../scripts/figures/README.md) |
| 11 | `service/` | Live job control, snapshots and the loopback HTTP adapter | [package table](../scripts/service/README.md) |
| 12 | `cli/` | The `orbexa-run-nonlinear`, `orbexa-run-batch`, `orbexa-serve-studio`, `orbexa-figures`, `orbexa-identifiability`, `orbexa-passive-safety` and `orbexa-results` commands | [root README](../README.md#usage) |

A package imports only from itself and from packages with a lower layer number.

The folder name `scripts/` and the names of the commands stay the same. `setup.py`
finds the Python packages recursively. The static Studio files are package data, not
packages. The exporters find the folder of these files from the package root, so they do
not depend on where their own module lies.

## Maintained module ownership

Paths in this table are relative to `scripts/`. The table names the modules that
carry the main responsibilities. The README of each package folder lists all of its
files.

| Module | Main interfaces and responsibility |
|---|---|
| `models/configuration/types.py`, `models/configuration/loader.py`, `models/configuration/model.py` | Structured scenario validation, YAML loading and configuration composition |
| `common/contracts.py`, `common/layout.py` | Solver problem/result records, the `ProjectLayout` paths for run directories and results, and the default scenario path |
| `models/dynamics/reference_frame.py` | `ReferenceClockFrame`: declared reference orbit, commanded anomaly clock and frame transforms |
| `models/dynamics/relative.py` | `NonlinearModelBounds`, `ExponentialAtmosphere`, `NonlinearRelativeDynamics`: central gravity, J2, co-rotating vector drag and exact transformed relative RHS |
| `models/targets/nonlinear.py` | `NonlinearTargetTruth` owns numerical Cartesian, quaternion and body-rate truth; `NonlinearTargetPreview` is updated from current navigation observations |
| `models/geometry/composite.py`, `mission/lifecycle/configuration/{design,profile}.py` | Exact expanded component solids and patch geometry; `SpacecraftMissionDesign` declares chaser mass, actuators and standoff, and `MissionCompletionProfile` declares the contact, detumbling and disposal settings |
| `proofs/nonlinear.py` | `NonlinearFlowEncloser`, `TargetEphemerisCertificate`, `RegionalResidualCertificate`: strict Picard flow bounds, physical-time support, nonlinear-minus-nominal regional bounds and Arb nominal coefficients |
| `proofs/attitude.py`, `mission/safety/target_bounds.py` | `AttitudeFlowEncloser` and source-bound moving-goal errors from observed pose/rate supports; continuous occupied-geometry bounds remain separate |
| `estimation/navigation/records.py` | `StudySensorProfile`, `SensorPacket`, `NavigationEstimate`: immutable sensor declarations, processed packets and retained navigation products |
| `estimation/navigation/sensors.py` | `SensorSuite`: truth-side sampling with versioned random draws, delivery latency and deterministic error support |
| `estimation/navigation/filter.py` | `BoundedNavigationFilter`: prior/prediction/observation intersections, delayed packets and finite-history velocity bounds |
| `estimation/navigation/triangulation.py` | `Slab`, `Sighting`, `PeerLink`, `locate`: exact position box from the directions that several chasers measured |
| `estimation/navigation/allowance.py` | `NavigationAllowance`: navigation error that the tubes of a plan allow for, from the sensor model and the geometry of the fleet |
| `estimation/navigation/moments.py` | Exact running moments of the certified acceleration over the retained holds |
| `estimation/navigation/boxes.py` | Exact box intersection, interval products and numerical midpoint representatives shared by records and the filter |
| `estimation/navigation/target_pose.py` | Chaser GNSS target-ephemeris inference and acquisition-age target-pose propagation |
| `estimation/navigation/noise.py` | `PhysicalSlotNoise`: versioned bounded common random field keyed to physical-time bins and sensor channels; acquisition scheduling remains owned by `SensorSuite` |
| `estimation/navigation/visibility.py` | `VisibilityGate`: optional rule that drops a chaser's range and bearing measurements while too few reference points on the target are in view, because a component hides them or they lie outside the field of view. The target-pose measurement that the fleet shares stops while no chaser sees the target. GNSS packets are not affected; off unless a study declares `sensor_visibility` |
| `estimation/membership/nonlinear.py`, `estimation/adaptation/nonlinear.py`, `estimation/adaptation/belief.py` | Nonlinear transition/observation membership, retained parameter sets and admissible nominal updates; unresolved parameter boxes are retained |
| `estimation/membership/{linked,distinguishability,coast}.py` | `LinkedNonlinearMembershipContractor` (option `linked-affine-window-v1`) ties consecutive holds of a chaser to one actuator hypothesis; `DragDistinguishability` and `CoastDragIdentification` serve `orbexa-identifiability` |
| `estimation/membership/nuisance.py` | `CompensatedDragDistinguishability`: the same bound when a thruster bias may hide the drag difference |
| `mission/profile.py` | `NonlinearStudyOptions`, `IndependentTruthCase`, declared model/clock/prior and compact fleet composition |
| `mission/rendezvous/{carrier,routes}.py`, `mission/approach/deployment/` | `CompositePatchDeployment`: compact release cluster, chaser-to-patch matching, staged routes around the target components and a new reference after a fallback; `CompositeDeploymentPolicy` holds the checks that start docking. These are references, not proofs of safe motion |
| `mission/planning.py`, `mission/approach/planning.py` | `NonlinearPlanningContext`, `NonlinearMissionPlanner`: sensed uncertainty, target forecasts, regional residuals and coupled nominal/tube candidates |
| `control/tubes/specification.py`, `control/tubes/sample_hold.py`, `solvers/tube/program.py` | `DynamicTubeSpec`, sensed held-feedback bounds and `DynamicTubeProgram`, the nonlinear formulation for IPOPT |
| `solvers/tube/{model,gekko_model,casadi_model}.py` | `TubeModel`, what the formulation needs from a modelling backend, and its GEKKO and CasADi implementations |
| `solvers/tube/iterations.py` | Native IPOPT final-summary iteration counts with log hashes and exit provenance; unavailable work remains unknown |
| `solvers/{base,registry,controller}.py`, `solvers/{constraints,gekko_solver,casadi_solver,scipy_solver}.py` | `SolverBase` contract, backend choice by name, `MPCController`, and the backends with the check that refuses constraints they do not implement |
| `control/mpc/`, `control/terminal/` | MPC problem assembly, terminal cost and reference samples; the contact-speed and reach checks |
| `mission/coordination/allocation/{contracts,networks,system}.py` | Agent state, explicit neighbor graphs and task-allocation scheduling |
| `mission/coordination/allocation/policies/`, `mission/coordination/allocation/demo.py` | Greedy, Hungarian and auction policies; optional plotting and demonstration stay outside controller imports |
| `control/fallback/fuel.py` | `FleetFuelBudget`: exact same-event, same-hardware remaining-fuel budget for finite successor selection; admission independently rechecks the debit and complete reserve |
| `proofs/reachability.py`, `proofs/orbital.py` | Interval, held-input and flow records; `OrbitalHoldProofService` refines the nominal endpoint while retaining its swept witness |
| `proofs/coast.py`, `proofs/clearance.py`, `proofs/turning_body.py`, `control/last_burn.py` | `CoastSensitivityProof`, `FleetCoastClearance`, `TurningBody`: proof of when no two spacecraft can touch after all engines stop; `LastBurn`: small last burns that keep them clear |
| `control/fallback/refuge.py`, `control/fallback/plan.py` | `RefugeController`, `FleetFallbackPlan`: finite feedback authority, complete route construction and retained certificates |
| `control/fallback/polynomial.py`, `control/fallback/geometry.py` | Exact polynomial peer bounds, occupied-component projections and whole-fleet separation |
| `control/fallback/records.py`, `control/fallback/runtime.py` | Immutable proposal/decision/resource records and `FleetAdmissionRuntime` transactions, current-state checks and fuel accounting |
| `mission/safety/reference.py`, `mission/safety/drift.py` | Exact C2 retreat bounds and Arb actual-drift envelopes under a fixed nominal model |
| `mission/safety/{geometry,resources}.py`, `common/immutability.py` | Complete occupied-pose adapters, physical propulsion limits, and the write-once base that fixes a plan's or provider's identity at construction |
| `mission/safety/{setting,endpoint,forecast}.py` | What a fallback proof assumes, the proved fleet states it starts from (`ProspectiveFleetEndpoint` for a successor), and the target motion, attitude and drift along it |
| `mission/safety/{path,routes,turning,tracking,braking,proximity}.py` | Proposals: planned path, near retreats that turn with the target, far retreats, tracking laws and the radius that selects between them. A proposal has no authority until the complete plan is proved |
| `mission/safety/{construction,search,planner,reuse,witness}.py` | Window-by-window proof of a route, search for the first proved one, preparation and reuse of a plan, and its archived witness |
| `mission/execution/blackout.py` | Finite causal observation propagation while the installed backup executes |
| `mission/execution/rehearsal.py` | `BlindRehearsal`: how long the installed backup is proved if all sensors fail now. `OutageRehearsal`: accepts a new backup only if it is proved long enough without measurements for every chaser that gets none; `RehearsedFlight` keeps the boxes of that flight |
| `mission/outage.py` | `OutageRetreat`: checks the installed backup when measurements stop and changes to a retreat with a longer proof if it would end early |
| `mission/drift_end.py`, `mission/drift_flight.py` | `DriftEnd`: a fleet without measurements stops its engines at an update from which its drift is proved clear; `DriftFlight` simulates the last burns and the drift |
| `control/actuation.py`, `control/pointing.py`, `control/tubes/sensed.py` | Declared actuator support/realization, thrust direction bound of a turning bus, exact sensed sliding-tube algebra, stage checks, feedback evaluation and physical tube witnesses |
| `mission/execution/coordinator.py`, `mission/execution/contracts.py`, `mission/approach/state.py` | `NonlinearDenseExecutor`: admission, physical commit and failure ordering; explicit execution outcomes and controller estimate state |
| `common/metering.py`, `mission/execution/stages.py`, `mission/execution/collection.py` | `StageClock` and `CommandSchedule`: computing time of each stage and spacecraft, and margin of each command, with one computer for the fleet or one on each spacecraft; `UpdateCollections`: garbage collections only between the updates of a flight that computes its feedback in time |
| `mission/execution/plant.py`, `mission/execution/sensing.py` | `NonlinearFleetPlant` proposes numerical motion; `MissionSensorDelivery` owns acquisition and delayed packet queues |
| `mission/execution/bindings.py`, `mission/execution/nominal.py` | `PerformanceStageBindings` checks planning sources; `NominalTubePropagator` owns certified nominal flow/cache and tube endpoint transfer |
| `evidence/journal.py` | `ExecutionJournal` passes each hold event to the archive, which stores it on disk before the run counts the hold as completed. The outcome of each update holds the records of its completed holds, so a later recorder failure keeps them |
| `mission/runner.py`, `mission/records/recorder.py` | Outer orchestration, arrival/deadline/dwell gates and `NonlinearMissionRecorder` with explicit truth/navigation/control-source histories |
| `evidence/records/archive.py` | `NonlinearProofArchive`, `NonlinearHoldArchive`: durable staged/applied/failure witnesses, hash-bound lightweight indexes and lazy complete-hold iteration |
| `evidence/records/results.py`, `evidence/records/lifecycle.py` | `MissionResultStore`, `MissionLifecycleStore`: files of the approach and of the later stages; the lifecycle file names its approach file by SHA-256 |
| `studies/api.py`, `studies/request.py`, `evidence/source.py`, `cli/run_nonlinear.py` | Guarded study entry for new and resumed arms, prospective request/declaration, coherent source/input freezing and the claim of one run directory by one process |
| `studies/batch.py`, `cli/run_batch.py` | `StudyBatch`: runs the open arms of a study in separate processes and continues them after an interruption |
| `studies/catalog.py`, `cli/results.py` | `RunRecord`, `RunCatalog`: outcome, host, solver versions and deadline misses of the recorded runs, and removal of named runs |
| `studies/passive.py`, `cli/passive_safety.py` | `RecordedPassiveSafety`: the same proofs from the saved navigation boxes of a recorded mission |
| `studies/execution.py`, `studies/records.py`, `studies/metrics.py` | `StudyArmExecution`, `StudyTelemetry`, atomic records and outcome metrics; setup, approach, completion, resumption and failure retention remain separate stages |
| `evidence/snapshots.py`, `common/pickling.py` | `MissionSnapshotStore`: saved mission state from which another process continues a stopped run; process-bound objects are stored by name |
| `evidence/computations.py`, `common/computation.py` | `ComputationJournal`: results of the steps after the capture, which a resumed run takes in the same order instead of computing them again |
| `mission/lifecycle/nonlinear/coordinator.py`, `mission/lifecycle/nonlinear/contracts.py` | Physical lifecycle composition and shared completion contracts/source identity |
| `mission/lifecycle/nonlinear/arrival.py`, `mission/lifecycle/nonlinear/boundary.py`, `mission/lifecycle/nonlinear/journal.py`, `mission/lifecycle/accounting.py` | Arrival/contact-boundary authentication, complete-hold authentication and translation fuel accounting |
| `mission/lifecycle/environment/point.py`, `mission/lifecycle/nonlinear/observers.py` | Physical environment and causal attitude/contact observations |
| `mission/approach/physical/{attitude,flight}.py`, `mission/contact/simulator.py`, `mission/contact/capture.py` | Controlled chaser-attitude replay, bus attitudes flown with the approach that turn the simulated thrust, finite-contact coordination, reach/contact gates and accepted assembly construction |
| `mission/contact/contracts.py`, `mission/contact/dynamics/state.py`, `mission/contact/control/controller.py`, `mission/contact/dynamics/mechanics.py`, `mission/contact/control/guards.py`, `mission/contact/records.py` | Typed contact inputs/results, packed fleet state, observed control, physical wrench/RHS, geometric/load guards and balance/history recording |
| `mission/contact/{boundary,enclosure}.py`, `mission/contact/sensing/`, `mission/contact/lock/` | `TerminalContactBoundary` carries the terminal state set into contact; `ContactStepEncloser` bounds each contact hold, bounded observations narrow the set, and `FiniteLockTransition` closes the settled pads over a finite time |
| `mission/attached/assembly/model.py`, `mission/attached/propulsion.py`, `mission/attached/loads.py` | `AttachedAssembly`, `AssemblyState`, `ThrusterSystem`: mass/inertia/fuel evolution, bounded nozzle allocation, pre-motion pad-load admission and actual load reconstruction; `AttachmentLoadEncloser` bounds the pad loads over a whole hold |
| `mission/attached/assembly/flow.py`, `mission/attached/disposal/entry.py` | `AssemblyFlowEncloser` carries the assembly state set from hold to hold; `EntryInterfaceMonitor` brackets the descending crossing of the entry interface |
| `mission/attached/disposal/axis.py`, `mission/attached/disposal/preview.py`, `mission/attached/detumbling.py`, `mission/attached/disposal/simulator.py`, `mission/lifecycle/stages.py` | Burn-axis/throttle previews, controlled rate damping, finite-burn events and `MissionLifecycle` stage ownership and load/failure gates |
| `service/{contracts,session,http}.py` | Typed live inputs, one worker/session owner and the bounded loopback HTTP adapter |
| `service/{snapshot,process}.py`, `service/jobs/` | Coherent source/input freeze, isolated spawned lifetime and the nonlinear execution route |
| `evidence/{artifacts,native}.py` | Shared durable/native evidence instrumentation, independent of HTTP |
| `evidence/projections/studio.py`, `figures/renderers/lifecycle.py`, `figures/renderers/contact.py`, `figures/publishing/studio.py`, `figures/studio/` | `StudioDataset`, `LifecycleDataset`, `FiniteContactReplay`, `MissionStudio`: one recorded-data browser replay and synchronized approach/lifecycle views |
| `common/geometry/` | Distance, skew-matrix and rotation-matrix helpers |
| `common/io/{configuration,data}.py` | Explicit YAML configuration and atomic data persistence |

## Changing one subsystem

Change numerical integration in `mission/execution/plant.py`, sensor delivery in
`mission/execution/sensing.py` and observed contact control in
`mission/contact/control/controller.py`.

Some equations exist in more than one module. Change all their copies together.
Otherwise a plan or a proof describes a different system from the one that runs.

- **Tube equations.** `control/tubes/sample_hold.py` defines the forcing and the input
  reserve. `control/tubes/model.py` steps the tube for the starting values of the
  optimizer, and `solvers/tube/program.py` states the same step as constraints.
  `control/tubes/sensed.py` repeats the forcing in exact arithmetic and encloses the
  step for the executed tube.
- **Contact forces.** `mission/contact/dynamics/mechanics.py` computes them for the
  numerical motion. `mission/contact/enclosure.py`, with `strain.py` and `wrench.py` in
  `mission/contact/dynamics/`, bounds them for the proof.
- **Contact limits.** `FiniteContactOptions` in `mission/contact/contracts.py` holds the
  load, compression, speed and clearance limits. `mission/contact/control/guards.py`
  checks them at computed states, and `mission/contact/enclosure.py` proves them over
  each whole step.

Change arrival authentication in `mission/lifecycle/nonlinear/arrival.py`, the fuel
debit of the approach in `mission/lifecycle/accounting.py`, and study reporting in
`studies/metrics.py` and `studies/records.py`. The coordinators connect these parts and
set the order of the stages. They do not contain their own copies of the equations.

The execution coordinator forwards its packet-queue, journal and sink attributes to
their owners, and `NominalTubePropagator` holds the cache of nominal proofs. So there is
one queue and one cache, not several copies.

Records name the code behind them by the SHA-256 hash of its source files. An actuation
record or a tube record holds the hash of the module that contains its mathematics. The
manifest of a study holds the hashes of all Python source files. Contact, lock and
attached-load certificates hold the hashes of the source files behind their own proofs.
Each terminal contact-speed record holds the hash of every source file of the completion
packages, which `mission/lifecycle/nonlinear/contracts.py` lists.

This structure only organizes the code. It does not show that a full mission succeeds,
that the code runs in real time, or that adaptation has an advantage.

## Clock, model and estimation boundaries

`ReferenceClockFrame` defines a reference orbit with a rotating frame and a clock. The
variable of the clock is the anomaly `q` (rad) of the reference orbit, and its rate is
positive. The relative position is `C_ref(q).T @ (r_chaser - r_target)`, and the
relative velocity is its derivative with respect to `q`. This frame is not necessarily
the LVLH (local vertical, local horizontal) frame of the actual target orbit. The clock
converts `q` to physical seconds for the orbit in inertial coordinates and for the
attitude.

The numerical simulation and the proofs use the same equations of motion and the same
declared physical values. The proofs use Arb, a library for interval arithmetic that
bounds every rounding error. The Arb service encloses the target orbit in inertial
Cartesian coordinates and the relative state of each chaser in the reference frame. A
certificate names the model, the clock, the target orbit, the input, the region and the
source code for which it holds. The service gives bounded predictions, not measurements
for the controller. See [navigation](nonlinear-navigation.md).

`SensorSuite` makes the sensor packets from the physical truth. Navigation combines the
declared start bounds, the proved predictions over each hold and the delivered packets,
which carry their error bounds. A chaser's own GNSS packet together with the relative
position and velocity can narrow the bounds of the target orbit. No GNSS receiver on the
target is assumed. The preview of the target motion starts from the current estimate of
pose and rate and predicts forward. It does not use the future truth. The sizes of the
sensor and actuator errors are study parameters, not the specification of a device.

In an adaptive arm, membership keeps the drag values that agree with the measurements.
For this it uses the nonlinear equations of motion and the bounds of the observed
states. It removes a box of drag values only if a proof shows that the box contradicts
the observations. It keeps a box that the proof cannot decide. A failed run of the
optimizer is recorded as a failed attempt. It does not show that the problem has no
solution or that the goal cannot be reached.

## Planning, admission and physical commits

The optimizer plans with the linear Carter–Humi model of the relative motion. Each plan
keeps a margin for what this model leaves out: the difference from the nonlinear motion
in the region of the plan, the bounds of the measurement and actuator errors, the
constant command during a hold, and the numerical error of the endpoint.
`NonlinearPlanningContext` ties each solve to one observation, one model, one clock and
one forecast of the target. `DynamicTubeProgram` solves the nonconvex problem with
IPOPT, through the backend that the configuration names: GEKKO or CasADi. A controller
with another backend is refused. The SciPy solver takes the nominal problem with its
bounds and affine constraints, and refuses a problem that declares a tube, a target or a
pairwise constraint.

A *performance* hold follows the plan of the optimizer and adds the feedback of the
tube. A *fallback* hold follows the installed backup plan, a finite route with its own
feedback that is proved for the whole fleet before it is used. Every hold is one of the
two.

Before a performance hold, the executor checks that the plan comes from the current
sources, that the motion stays in the declared region, that the sensing error is within
the planned bound, and that the input reserves and tube peaks hold.
`FleetAdmissionRuntime` makes its own checks for the whole fleet: the proved motion over
the hold, the separation from every target component and between the chasers, the entry
into the next backup plan, the context and the fuel.

`NonlinearSafetyPlanner` supplies the backup plans. It can keep the rest of the
installed plan after new checks of its sources, geometry, clock, sensing and fuel. It
can prepare a new finite plan from the current estimate. For a proposed performance hold
it can prepare a successor, which starts from the proved end boxes of that hold.
Preparing a plan does not install it. If a proposal is refused, the installed plan and
its feedback stay in force. The executor does not replace them with zero thrust.

The search for a backup plan also counts the fuel. For a proposed hold, the upper bound
of its fuel use is subtracted once from the current fuel. The rest must cover the
complete backup plan. The stored plan is used if it contains the end boxes and if the
fuel is enough. Otherwise a search for a new finite plan starts. This search continues
past a candidate that needs too much fuel, both far from the target and near it. It uses
only candidates whose whole retreat and holding phase fit into the remaining range of
the clock. The final admission still checks the fuel of the hold plus the fuel of the
whole successor. While a successor is prepared, the proof services must not change the
installed plan, the clock, the fuel ledger, a pending decision, the disturbance bound or
the navigation state. The executor checks this and stops with an error after a change.

With the study option `planning_ahead_updates` the mission has no performance holds.
`AheadPlanner` computes a plan for a later start while the fleet flies its installed
plan, and `FleetAdmissionRuntime.exchange` changes to the new plan at that start
([guide](fleet-fallback.md#planning-ahead-of-the-motion)).

Performance and fallback holds use the same executor and the same physical simulation.
After a performance hold, the proof that the actual state lies in its tube carries over
to the next performance hold. At the start and after a fallback hold, the tube is set
from the bounds of the navigation. If the proofs of the motion are not available, the
executor continues with the admitted backup plan. This is a *blackout*. During a
blackout, `BlackoutObservationPropagator` predicts the bounds of the states. A blackout
has a maximum length, and the limits of the backup plan on geometry, clock, sensing and
fuel still apply.

The archive has three kinds of hold record. `ADMITTED_BEFORE_MOTION` saves the decision
and its complete proofs before the simulated motion. `APPLIED_HOLD_COMPLETE` saves the
actual endpoint, the delivered input and the navigation update. If the step itself
fails, before or after motion, the executor records `ASSUMPTION_VIOLATION` with the
actual committed clock and state, and the run does not continue. A failed planning
attempt and the fallback motion that follows it are separate records.

In a study and in a live run, the recorder keeps only a short index of each hold in
memory. The complete records are in the archive on disk. The fuel accounting reads them
from there one at a time. See the detailed
[nonlinear mission contract](nonlinear-mission.md) and
[solver formulation](nonlinear-solver.md).

## Physical continuation

`complete_nonlinear_mission` continues a mission after the approach. It requires a
successful sensed approach, a verified arrival record, the same model, clock and
vehicle, the saved actual end state, and the complete journal of the admitted holds. It
charges the fuel for the translation first. Then it replays the attitude of each chaser
along the saved approach with a separate attitude controller.
`PastNavigationAttitudeObserver` gives this replay the pose and rate of the target,
predicted from the latest past navigation record. The physical truth stays separate. The
replay must pass its attitude and fuel checks before the finite contact starts.

`FiniteContactSimulator` simulates compliant contact pads and the local feedback from
observed states. `FiniteLockTransition` then brakes the small remaining relative motion
over a finite time, and takes longer if the pad loads are not proved. If the capture is accepted, detumbling starts with the attached
assembly and with its actual pose, rate and remaining fuel.

`ThrusterSystem` applies hardware and fuel limits before controlled motion. An
assembly from a finite capture also declares load limits for every pad.
`ThrusterSystem` first computes the Newton–Euler pad loads at the start state. If a load
is too high, it scales the whole command down. `AttachmentLoadEncloser` must then prove
that the loads stay within the limits over the whole hold. If this command has no proof,
smaller scales of it are tried, down to zero thrust. If none is proved, the hold is
refused. A coast needs the same proof with zero thrust. Each proof is conditional on
its declared start set and on the rigid-body model.

Detumbling and deorbit also keep the endpoints that were applied and check their loads
at once. The lifecycle checks the complete sampled load history again before it accepts
the stage. These checks are numerical and hold only at the sampled points. Neither the
proofs nor the checks qualify a hardware bond.

`MissionLifecycle` holds the results of attachment, detumbling and deorbit. If a later
stage is refused, it keeps the completed stages. The predicted burn axis and throttle
are only candidates. The checks of the propagated motion decide the result: pointing,
fuel, rate, load and orbital events. Two outcomes are recorded separately: whether the
assembly crossed the entry interface on its way down, and whether its perigee reached
the goal. Heating, breakup, demise and impact below the interface are not modeled.

A stage can also run alone from a supplied start state, for example detumbling of a
constructed assembly. Such a run has its own source, start state and evidence. Its
success does not replace a missing approach, and it is not a full sensed mission. See
[finite contact](finite-contact.md) and [mission lifecycle](mission-lifecycle.md).

## One Studio and evidence ownership

`StudioDataset` and `LifecycleDataset` turn the saved records of the approach and of the
lifecycle into *projections*, the data that the browser displays. `MissionStudio` writes
them with the browser files into one local folder. It checks that each raw record equals
the supplied result and that a lifecycle record belongs to the same approach. Static
replay, plots and browser video use recorded samples. The browser does not run a solver
or a physical simulation.

A live run fills the same projection from the committed results of the worker. The first
and the last commit carry the whole projection. A commit between them carries only its
new samples and the sample before them. The service adds these to the projection that it
holds. When a commit changes anything other than the samples, such as a note, it carries
the whole projection. A reply to a page carries only what changed since the revision
that the page last received.

The approach and the lifecycle have separate clocks with separate labels. If a history
was not recorded, the Studio does not invent it to complete a scene.

Each kind of record has its own purpose: saved results, complete proof archives, copies
of the source and configuration, declarations of case and arm, and lifecycle records. A
proposal of the controller is not the physical truth. A numerical sample is not a proved
motion. A replay is not new evidence that a mission ran. Old records keep their original
identities and the scope that they state. Judge a study run, a completed mission or a
published gallery only by its own closed records.

`setup.py` maps the folder `scripts/` to the package `orbexa`, so a wheel contains
`orbexa/`. Run records and live jobs go to the gitignored `data/` folder, and rendered
output goes to the gitignored `results/` folder. `ProjectLayout` in `common/layout.py`
resolves both. A study run and the live service refuse an output directory anywhere else
in the checkout. The repository holds no test or validation infrastructure.

The mathematical claims hold only in the finite declared domains and under the admission
conditions of [the nonlinear formulation](nonlinear-mission.md). This guide makes no
claim about flight, about a real device, about every possible environment or about
real-time execution.
