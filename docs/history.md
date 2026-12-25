# History

Results of earlier versions that the current code no longer reproduces. They explain past
design decisions. They are not evidence for the current mission; that evidence is in
[claims and records](claims.md). The records named here are not part of this repository.

## Timeline

| Date | Change |
|---|---|
| 2025 | The conference paper on adaptive tube MPC for the capture of tumbling objects. |
| 2026-10-14 | Matched analytical comparison of adaptive and frozen estimates (below). |
| October 2026 | The sensed nonlinear mission with eight chasers and a stored fallback plan. Its development comparison v6 has four arms of 22 updates ([readiness](mission-readiness.md#comparisons-and-generalization)). |
| 2026-11-24 | Restructure into layers. The analytical mission and its entry points were removed; they remain in the Git history. |
| 2026-12-23 | First complete approach, from 45 m. Contact is joined to the approach. |
| 2026-12-24 | First complete mission, from 300 m to the 120 km crossing (study v14). |
| 2026-12-25 | The same case completed with thrust that turns with the buses (study v17). A satellite with two chasers and an upper stage with three completed their missions. |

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
