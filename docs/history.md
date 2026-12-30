# History

Results of earlier versions that the current code no longer reproduces. They explain past
design decisions. They are not evidence for the current mission; that evidence is in
[claims and records](claims.md). The records named here are not part of this repository.

## Timeline

| Date | Change |
|---|---|
| 2025 | The conference paper on adaptive tube MPC for the capture of tumbling objects. |
| 2026-10-14 | Matched analytical comparison of adaptive and frozen estimates (below). |
| October 2026 | The sensed nonlinear mission with eight chasers and a stored fallback plan. Its development comparison v6 has four arms of 22 updates ([below](#development-comparison-v6)). |
| 2026-10-18 | A mission of eight chasers from 300 m (commit `c30e833`) failed before any attachment (below). |
| 2026-11-24 | Restructure into layers. The analytical mission and its entry points were removed; they remain in the Git history. |
| 2026-12-23 | First complete approach, from 45 m. Contact is joined to the approach. Two options for sharing effort and several costs of each update were removed ([below](#removed-options-and-costs)). |
| 2026-12-24 | First complete mission, from 300 m to the 120 km crossing (study v14). |
| 2026-12-25 | The same case completed with thrust that turns with the buses (study v17). A satellite with two chasers and an upper stage with three completed their missions. |
| 2026-12-26 | Held-out comparison of the four arms completed. Each tube restarts from the navigation box after an update. The terminal limits of a plan use the tube at the start of the plan and may be exceeded at a cost ([arrival policy](arrival-policy.md)). First missions with every command and every flown plan of the approach in time. |
| 2026-12-27 | Missions with measurements between the chasers, with 100 times the range errors and with a loss of all sensors. The option that learned the navigation error was removed ([below](#learned-navigation-error)). |
| 2026-12-28 | Review of the whole code and of the guides: faults corrected, unused code and development diaries removed. |
| 2026-12-29 | Version 3.0.0. An engine stop beside the turning body of the target can be proved. The small satellite and, in its fourth flight, [Envisat with eight chasers](claims.md#envisat-when-the-sensors-never-return) stopped their engines in time after a loss of all sensors. |
| 2026-12-30 | Version 3.1.0. The pages of the Mission Studio were rebuilt after the owner's rules for app screens in `CLAUDE.md`. The Studio service has the command Stop in place of Reset. The simulation is the same as in 3.0.0. |

## Failed mission of 18 October 2026

The central case from 300 m, run with commit `c30e833`, stopped after 959.9 s of flight,
before any attachment. Its stored fallback plan ran out. The last new plan had been
refused, because the reserved fuel did not cover the complete plan. All 999 attempted
updates took longer than the flight time that they covered: 26.0 s in the median for
about 0.96 s of flight. Three changes followed. The common braking of the fleet is also
tried with shorter durations. The fuel charge of a fallback hold may use the bound of the
command that is flown. Every completed hold is recorded at once, because five holds were
missing from the saved approach.

## Development comparison v6

Study `nonlinear-envisat-2026-10-19-v6` had four arms of 22 updates each: the parameter
estimate was adaptive or frozen, and the tube bandwidth was dynamic or fixed. Each arm
had 704 acknowledged fleet holds and 21.1496 simulated seconds. All 88 updates took
longer than the physical time that they cover, and all four drag candidates remained. An
audit authenticated the source and native outputs, the complete archives, the measured
packets, the links between certificates and the exact fuel and effort ledgers. It did
not rerun every interval differential proof. These cases informed development and are
not held out; the [held-out comparison](claims.md#held-out-comparison-of-the-four-arms)
replaces them.

## Removed options and costs

Two options for sharing effort between the chasers were removed. A weight on each
chaser's input cost lowered the largest squared-input integral by 4.2% over the first 9
updates of a recorded pair of runs and, as computed, by less than 0.01% from the release
to the staging points. A matching that first minimizes the longest route lowered it by
4.1% and raised the total delta-v by 2.9%; these values were computed from the
reference, not flown.

Three habits that made every update slow were removed: unchangeable certificates and
plans were hashed again at every check, the motion of the target and the matrix
exponentials of a hold were computed once per chaser instead of once per hold, and
OpenBLAS started four threads for matrices of a few rows. Records also no longer carry
the ids of all packets since the release. The first three central updates then took 28.7
and 25.3 s of processor time instead of 57.4 and 54.8 s, in two rounds on one loaded
computer with four cores.

## Learned navigation error

An option of 2026-12-26 let the adaptive arms plan with 1.5 times the largest navigation
error of their last 16 updates, if that was smaller than the bound from the sensor
model. Three results led to its removal on 2026-12-27:

- In trials of the last updates with 24 times the range errors, learning and the dynamic
  bandwidth together halved the growth of the sliding tube inside a plan, from 12.9 to
  6.6 m/rad at its end. Both arms still arrived by the deadline, with contact speed
  bounds of 9.17 and 9.15 mm/s.
- Two missions flew from the release with 18 times the range errors, one frozen with a
  fixed bandwidth and one with both options. Their nominal paths differ by at most 0.005
  mm, and both arrived by the deadline.
- With 100 times the range errors the boxes still widened when the first 16 updates were
  over. A box left the learned bound in the next update, the error budget of the stored
  plan was too small as well, and no valid plan was left. The frozen arm passed this
  point.

## Analytical comparison of 14 October 2026

The 14 October analytical comparison used two 0.15 m buses, exact feedback and
target preview, and no continuous-flow admission. It is not the current sensed
eight-agent Envisat mission. Six saved cases retained a common independent prior
`e=[0.14,0.19]`, `alpha=[1.5e-7,2.5e-7]`, `beta=[3.5e-7,5.5e-7]`, initial point
`(0.17,1.8e-7,4.2e-7)`, midpoint drag truths and a 550-update limit.

| Truth e | Adaptive / frozen updates | Adaptive / frozen final whole-tube position | Adaptive mean tube-radius change | Physical squared-acceleration effort change |
| --- | --- | --- | --- | --- |
| 0.155 | 373 / 373 | 1.758509 / 1.780966 mm | −19.25% | +0.110% |
| 0.185 | 372 / 373 | 1.802466 / 1.779247 mm | −18.57% | +0.0633% |

These deterministic outcomes support reduced conservatism in that analytical
setting. Eccentricity contracted; neither drag interval contracted. Point fits
were confounded: the previously inspected default case's individual drag errors
were approximately −36% and −16%, while their difference was within 0.6%.
Neither chasers nor dense substeps are independent experimental trials.

The original fixed-bandwidth κ=80 cases stopped after 96 and 5 committed updates.
Both failing problems passed a separate corrected-backend replay; see
[solver acceptance](nonlinear-solver.md). A separate repaired source cohort at
`e=0.155` completed adaptive/fixed arms in 373/374 updates, with final whole-tube
position 1.758499/1.807491 mm and minimum dense clearance 15.224428/15.163048 mm.
Mean tube radius over the common prefix was 0.647093/1.150082 mm, a 43.735%
reduction; the physical squared-acceleration effort ratio was 0.999987575.
The one-update completion difference was 13.524 simulated seconds. Eccentricity
width reached 0.87890625% of its prior width; drag widths did not contract.

Effort used a stated outer-midpoint clock approximation and is not fuel.
Historical timing excluded some model-build/plant work and did not establish
real-time eight-agent execution. The original source-cohort hashes remain
`4ff020ca31ae3d9cacbc297eb0197e3ed5aaa5f30cf43c8a6526f788c22081de`
and `82627f7622eb1418e3a6b81edac1f284abffa66861c631601d52ec2f617bb722`.
External evidence retains six results and 3,194 native attempt archives;
failed runs are retained. These historical results are preserved from the
previous review, not rerun during this review.

## Integral membership estimator

This estimator turned three positions of one chaser into constraints on its drag, gain and
bias parameters. On a closed history of 66 s, five longer arcs gave no certified contraction.
The [identifiability bound](drag-identifiability.md) later showed why, for a thruster bias that
may drift. No mission option selected the estimator, and it was removed when the coast
certificate replaced its purpose. It remains in the Git history.

## Fallback studies of October 2026

These studies used the planner before it followed the planned path. Its tubes and braking
formulas are unchanged.

The initial study qualification used all Envisat components, eight 130 kg
finite bodies at 300 m, real nonlinear interval drift, exact C2 reference bounds,
30 mm/6 m per rad sensing budgets and 300 m per rad squared actuator error. (The
planner itself declares at least 30 mm/6.5 m per rad for every law.) The study
distinguishes the continuous conditional certificate from sampled numerical
propagation and from full mission or physical hardware completion.

A bounded study with `feedback_substeps` set to 32 covered 300 m and 150 m releases,
common inward velocities 1500/2500/3125 m per rad, and initial velocity uncertainty
5/6.5 m per rad: twelve cases per alternative. The smaller tube with the 60000 route
passed ten cases; both 150 m/3125 cases refused target geometry. The 63000 route
passed all twelve and one saved navigation case. Every passing case also completed
six moving feedback blackout holds with a fixed nonzero bounded actuator realization
and independent DOP853 containment checks. These are finite qualification cases;
every actual current or prospective endpoint still needs its complete proof. The same
alternatives with 8 and 16 substeps failed their broader eligibility cases, so this
evidence does not authorize changing the control sampling schedule.

A separate bounded eight-patch study prepared a 0.015 q retreat by 2 m outward
plus a common 0.5 m positive patch-tangent offset, followed by 0.003 q holding.
All eight COMs began 0.85 m above distinct upper-bus patch points with nominal
velocities following 2.4 deg/s body spin. The validated observed pose used
Rxyz(0,0.2,-0.1), 0.001 operator error and 0.0001 rad/s body-rate uncertainty.
The joint proof included every one of the eleven declared solid components,
0.55 m finite vehicle radii and peer separation. With 5 mm/1.75 m per rad
declared sensing, 300 m per rad squared actuator error and maximum hold 1/32000 q,
the higher-gain candidate used lambda=300, omega=0.05 m, phi=12 m per rad,
beta=35000 and Dv=120000 m per rad squared. Its least sliding margin was 6845.9,
and maximum finite route/hold fuel bound was 0.24857 kg per vehicle.
Three injected-failure blackout holds used 4 mm/1.5 m per rad initial enclosures
to retain spare sensing budget. They produced moving numerical states and
nonzero feedback commands without a flow service; independent DOP853 endpoints
remained in the propagated boxes. This finite case does not establish admission
at arbitrary future target attitudes, navigation widths, or a complete mission.

The same joint entry also qualified beta=10000 and Dv=80000 with hold-aligned
0.0001875 q proof windows. Its least sliding margin was 1494.51, least squared
geometry margin was 0.19777 m squared, and maximum complete fuel bound was
0.18638 kg per vehicle. All three moving blackout commits again contained
the independent numerical endpoints. Gains remain declared candidate inputs;
every new observation, reference and finite horizon needs its own admission.
