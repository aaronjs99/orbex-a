# Mission readiness

One complete sensed nonlinear mission from the 300 m payload release through
all attachments, detumbling and disposal is still under verification. A safe
prefix, a local contact fixture or a successful coast does not complete it.
The [Mission Studio](https://orbex-a.aaronjs.me/studio/)
keeps recorded outcomes separate from explanatory figures.

## What now works, and what the evidence means

| Part | Implemented behavior | Verified scope |
|---|---|---|
| Independent feedback | A separate process prepares an extended finite backup; the executor owns the current sensing, clock, commands and fuel. Late/stale proposals refuse. | A closed sensed run executes 2,200 fleet holds over 66.09 s, crossing the original policy's expiry with an independently rebuilt extension. It still misses the physical 30 ms timing budget. |
| Bounded navigation | Multiple exact position baselines constrain velocity using the admitted acceleration history; contradictions latch. | Analytic histories, eviction, cache mutation and unsupported-history cases pass. Physical sensor supports and timestamps remain unchanged. |
| Near-target fallback | Held reference-acceleration cancellation reduces a valid error bound; actual near feedback uses the declared shorter hold. Optional longer stopping maneuvers follow the complete original search. | Complete staging/terminal backups and a declared near-target 0.5 m/s closing-speed case pass component, peer, input, entry and fuel gates. These are installations, not executed docking trajectories. |
| Control cadence | Shorter backup holds use proportionally smaller certified nominal-transfer budgets. | Actual nominal flows pass quarter, half and irregular holds; the full-width transfer is unchanged. Invalid widths, negative decay rates, excess defects and excess tube peaks still refuse. This removes one deterministic performance refusal, not every progress obstruction. |
| Mixed fleets | Any close member triggers whole-fleet pose-conditioned geometry, while far/high-speed tracking retains its own law. | A declared mixed case passes where the all-rotation envelope refused. All-far, staging and terminal plan/witness hashes remain unchanged. |
| Contact and lock | Terminal sets enter a target-relative contact chart. Measured adhesive wrench and strain remain correlated through each held prediction. Trial search preserves inherited uncertainty while enclosing new motion. A finite lock carries residual motion before rigid attachment is counted. | Frame, momentum/work, interior-overload, wrench-state, trial-containment and finite-lock component checks pass. Previously refused contact boundaries now prove with the same load limits. Complete attachment and the production handoff remain under investigation. |
| Attached flight | State, geometry, inertia and load enclosures continue between holds. Chaser-carried sensors observe the assembly. | Controlled/coast continuation and whole-set rate/dwell fixtures pass under the declared mechanism and sensor model. |
| Entry crossing | A descending whole-set above-to-below coast bracket is required. A numerical point root is insufficient. | A near-interface uncertain coast qualifies; a full mission's burn, coast and final event still need one closed record. |

Generated scientific artifacts stay in the gitignored `data/` and `results/` folders. Each qualification
retains its exact source/input hashes, outcomes and limits. Source changes do
not retroactively upgrade an older run.

## Identification and timing remain measurable obligations

The linked estimator keeps one persistent affine actuator hypothesis per
chaser, rather than assigning unrelated errors to each hold. Its existing
short mission window still retains every physical drag candidate.

The integral membership estimator (`estimation/membership/integral.py`) is kept
for later identification work; no mission option selects it. It uses streamed
three-position integral constraints and shared drag/gain/bias parameters. Exact
dual-residual certificates authenticate any proposed support contraction or
exclusion. Physical coefficient enclosures must come from an explicit provider.
On the closed 66 s history, five longer arcs still give no certified
parameter-support contraction: all drag-prior corners remain feasible in that
affine outer set. This is not a proof of full nonlinear indistinguishability.
Manufactured informative cases qualify the estimator's arithmetic, not useful
learning on the mission or adaptive superiority.

The [drag identifiability bound](drag-identifiability.md) proves that this
retention is not an estimator defect. For the declared sensors and arc the whole
drag prior is worst-case indistinguishable for 135.6 s at ranges of 30 m or more,
and the 21 s comparison arms are shorter. No estimator can guarantee a
contraction on them. L9 therefore closes as Bounded for the approach; the long attached
and coast arcs are outside the bound and remain the place to identify drag.

Online timing includes current observations, source checks, feedback,
admission, dispatch and resource commitment. Numerical plant integration and
synthetic packet generation are measured separately; durable evidence I/O is
also reported. A faster message transfer, solver or median is insufficient
to establish the complete physical deadline.

## Comparisons and generalization

The closed v6 development comparison has four adaptive/frozen × dynamic/fixed
22-update arms. Each has 704 acknowledged fleet holds and 21.1496 simulated
seconds. All 88 outer updates miss their physical timing budget, and all four
drag candidates remain. Source/native outputs, complete archives, measured
packets, certificate links and exact fuel/effort ledgers are authenticated;
that audit does not rerun every interval differential proof. These cases
informed development and are not held out.

Two distinct synthetic spacecraft with two and three chasers install initial
nonlinear finite backups using their own mass, inertia and propulsion.
Their complete missions remain unverified. [Mission configuration](configuration.md)
describes the explicit geometry, hardware, sensing, deployment and completion
inputs. The near regime now covers the target's complete expanded geometry,
finite chaser and attachment offset; a configurable minimum radius preserves
the Envisat default. Large-target and long-gripper geometry fixtures qualify
that selection, while existing complete Envisat backup certificates stay
identical. They do not establish a different spacecraft's complete mission.
Flexible appendages, physical adhesive/servo qualification and
atmospheric demise are outside the maintained rigid/mechanism model.

See [nonlinear mission theory](nonlinear-mission.md),
[navigation](nonlinear-navigation.md), [finite fallback](fleet-fallback.md),
[finite contact](finite-contact.md) and the [primary-source review](research-review.md).
