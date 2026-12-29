# docs

Guides for the models, proofs and mission stages, and the design record. Start with
[mission readiness](mission-readiness.md) and the [architecture map](architecture.md).
[Control foundations](control-foundations.md) introduces the method step by step.

## File Structure

A hold is a control interval with a constant command.

The last two columns show the links between these guides: the guides that a guide links
to, and the guides that link to it. A cell names at most six guides.

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `superpowers/` | Design specs and implementation plans; the completion plan lists the open work. | `claims.md`, `mission-readiness.md`, `passive-safety.md` | none |
| `architecture.md` | Entry points, package layers, the module that owns each task and the boundaries between them. | `attached-flight.md`, `configuration.md`, `continuous-safety.md`, `drag-identifiability.md`, `envisat.md`, `finite-contact.md`, +10 more | none |
| `arrival-policy.md` | How an approach gets its fixed arrival deadline, and what counts as arrival. | `claims.md`, `fleet-fallback.md`, `nonlinear-navigation.md`, `sensed-tube.md` | `claims.md`, `configuration.md`, `control-foundations.md`, `fleet-fallback.md`, `history.md`, `nonlinear-mission.md`, +3 more |
| `attached-flight.md` | The assembly after attachment: loads on the attachments, detumbling, sensor gaps and orbital lowering. | `configuration.md` | `architecture.md`, `configuration.md`, `mission-readiness.md`, `nonlinear-mission.md` |
| `chaser-attitude.md` | Attitude of each chaser before capture: reference, feedback, nozzle limits and fuel. | `mission-lifecycle.md`, `nonlinear-navigation.md` | `mission-lifecycle.md`, `nonlinear-navigation.md` |
| `claims.md` | Each result that the paper may state, with the record hash and the figure that show it. | `arrival-policy.md`, `control-foundations.md`, `deployment.md`, `drag-identifiability.md`, `finite-contact.md`, `fleet-fallback.md`, +5 more | `arrival-policy.md`, `configuration.md`, `control-foundations.md`, `drag-identifiability.md`, `finite-contact.md`, `fleet-fallback.md`, +9 more |
| `composite-approach.md` | Planning constraints around a target made of several components, patch assignment and staged routes. | none | `fleet-fallback.md`, `mission-readiness.md`, `nonlinear-solver.md` |
| `configuration.md` | How to set up a mission: the three input files, their options, defaults and checks. | `arrival-policy.md`, `attached-flight.md`, `claims.md`, `deployment.md`, `drag-identifiability.md`, `finite-contact.md`, +5 more | `architecture.md`, `attached-flight.md`, `deployment.md`, `fleet-fallback.md`, `mission-readiness.md` |
| `continuous-safety.md` | Bounds on the complete motion of the linear orbital model during a hold. | `fleet-fallback.md` | `architecture.md`, `nonlinear-navigation.md`, `theory.md` |
| `control-foundations.md` | Introduction to the method: motion, braking, MPC, tubes, adaptation, contact and online operation. | `arrival-policy.md`, `claims.md`, `drag-identifiability.md`, `finite-contact.md`, `fleet-fallback.md`, `history.md`, +5 more | `claims.md`, `drag-identifiability.md`, `mission-readiness.md` |
| `deployment.md` | The release cluster, the carrier transfer, the routes to the patches and the matching of chasers to patches. | `configuration.md`, `fleet-fallback.md`, `nonlinear-mission.md` | `claims.md`, `configuration.md`, `fleet-equity.md`, `mission-readiness.md`, `theory.md` |
| `drag-identifiability.md` | The arc duration below which no estimator can guarantee a smaller drag range, and how to compute it. | `claims.md`, `control-foundations.md` | `architecture.md`, `claims.md`, `configuration.md`, `control-foundations.md`, `history.md`, `mission-readiness.md`, +1 more |
| `envisat.md` | Dimensions, mass, inertia, attachment patches and spin of the Envisat model, with sources and assumptions. | none | `architecture.md`, `mission-lifecycle.md` |
| `finite-contact.md` | Contact, adhesion and lock on the target: physical model, parameters, measurements and limits. | `claims.md` | `architecture.md`, `claims.md`, `configuration.md`, `control-foundations.md`, `mission-lifecycle.md`, `mission-readiness.md`, +3 more |
| `fleet-equity.md` | How evenly the chasers share effort and fuel, and what sets the shares. | `deployment.md` | `configuration.md` |
| `fleet-fallback.md` | The stored plan that brings the whole fleet to a holding region when no new command is admitted. | `arrival-policy.md`, `claims.md`, `composite-approach.md`, `configuration.md`, `history.md`, `mission-readiness.md`, +2 more | `architecture.md`, `arrival-policy.md`, `claims.md`, `configuration.md`, `continuous-safety.md`, `control-foundations.md`, +7 more |
| `history.md` | Results of earlier versions that the current code no longer reproduces. | `arrival-policy.md`, `claims.md`, `drag-identifiability.md`, `nonlinear-solver.md` | `claims.md`, `control-foundations.md`, `fleet-fallback.md` |
| `mission-lifecycle.md` | The stages after the approach: attachment, detumbling, disposal burn and entry, with their gates and records. | `chaser-attitude.md`, `claims.md`, `envisat.md`, `finite-contact.md`, `nonlinear-mission.md` | `architecture.md`, `chaser-attitude.md`, `control-foundations.md`, `research-review.md`, `theory.md`, `uncontrolled-target.md` |
| `mission-readiness.md` | The ledger of every obligation, what works and what the recorded evidence shows. | `attached-flight.md`, `claims.md`, `composite-approach.md`, `configuration.md`, `control-foundations.md`, `deployment.md`, +8 more | `claims.md`, `configuration.md`, `control-foundations.md`, `fleet-fallback.md`, `nonlinear-navigation.md`, `research-review.md`, +1 more |
| `nonlinear-mission.md` | The maintained mission: physical model, control, sensing, adaptation, contact and safe continuation. | `arrival-policy.md`, `attached-flight.md`, `finite-contact.md`, `fleet-fallback.md`, `nonlinear-navigation.md`, `sensed-tube.md` | `architecture.md`, `control-foundations.md`, `deployment.md`, `mission-lifecycle.md`, `mission-readiness.md`, `theory.md`, +1 more |
| `nonlinear-navigation.md` | The reference clock, proved motion bounds, sensor models and the bounded state estimate. | `arrival-policy.md`, `chaser-attitude.md`, `claims.md`, `continuous-safety.md`, `mission-readiness.md`, `sensed-tube.md` | `architecture.md`, `arrival-policy.md`, `chaser-attitude.md`, `claims.md`, `configuration.md`, `fleet-fallback.md`, +4 more |
| `nonlinear-solver.md` | When a solver result is accepted, and how failed attempts are handled. | `composite-approach.md`, `fleet-fallback.md` | `architecture.md`, `history.md`, `mission-readiness.md` |
| `orbital-held-flow.md` | Proof of the state that the nominal (planning) model reaches at the end of a hold. | none | `architecture.md`, `theory.md` |
| `passive-safety.md` | How long the fleet is proved clear of the target and of each other when all engines stop. | `arrival-policy.md`, `claims.md`, `drag-identifiability.md`, `fleet-fallback.md` | `architecture.md`, `claims.md`, `configuration.md`, `fleet-fallback.md`, `mission-readiness.md`, `superpowers/` |
| `research-review.md` | What ORBEX-A takes from each work of the primary literature, and which of its assumptions do not hold here. | `claims.md`, `finite-contact.md`, `mission-lifecycle.md`, `mission-readiness.md` | `mission-readiness.md`, `theory.md` |
| `sensed-tube.md` | Tube and input bounds when the feedback uses an observed state with a bounded error. | `claims.md`, `fleet-fallback.md`, `nonlinear-navigation.md` | `architecture.md`, `arrival-policy.md`, `claims.md`, `control-foundations.md`, `nonlinear-mission.md`, `nonlinear-navigation.md`, +1 more |
| `theory.md` | Derivation of the orbital model, the feedback and the tube, and what each result proves. | `arrival-policy.md`, `claims.md`, `continuous-safety.md`, `deployment.md`, `finite-contact.md`, `fleet-fallback.md`, +6 more | `architecture.md`, `control-foundations.md`, `uncontrolled-target.md` |
| `uncontrolled-target.md` | The freely rotating target: equations, frames, docking points and interface. | `mission-lifecycle.md`, `nonlinear-mission.md`, `theory.md` | `architecture.md` |
