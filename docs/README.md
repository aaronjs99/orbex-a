# docs

Guides for the models, proofs and mission stages, and the design record. Start with
[mission readiness](mission-readiness.md) and the [architecture map](architecture.md).
[Control foundations](control-foundations.md) introduces the method step by step.

## File Structure

A hold is a control interval with a constant command. *Optional terminal stage* marks
the guides to a separate stage before contact. The sensed mission does not use this
stage, and no command of the package starts it.

The last two columns show the links between these guides: the guides that a guide links
to, and the guides that link to it. A cell names at most six guides.

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `superpowers/` | Design specs and implementation plans; the completion plan lists the open work. | `drag-identifiability.md`, `mission-readiness.md` | `mission-readiness.md` |
| `adtmpc-design.md` | Assumptions, symbols and tube construction of the controller (ADTMPC), and the limits of its evidence. | `continuous-safety.md`, `fleet-fallback.md`, `mission-lifecycle.md`, `physical-terminal.md`, `research-review.md`, `sensed-tube.md`, +2 more | none |
| `architecture.md` | Entry points, package layers, the module that owns each task and the boundaries between them. | `finite-contact.md`, `mission-lifecycle.md`, `nonlinear-mission.md`, `nonlinear-navigation.md`, `nonlinear-solver.md` | none |
| `arrival-policy.md` | How an approach gets its fixed arrival deadline, and what counts as arrival. | none | `configuration.md`, `nonlinear-mission.md`, `theory.md` |
| `attached-flight.md` | The assembly after attachment: loads on the attachments, detumbling and orbital lowering. | none | `nonlinear-mission.md` |
| `chaser-attitude.md` | Attitude of each chaser before capture: reference, feedback, nozzle limits and fuel. | `mission-lifecycle.md` | `mission-lifecycle.md` |
| `composite-approach.md` | Planning constraints around a target made of several components, patch assignment and staged routes. | none | `nonlinear-solver.md` |
| `composite-continuous-safety.md` | Proof that a chaser stays clear of every target component during a whole hold (optional terminal stage). | none | none |
| `configuration.md` | How to set up a mission: the three input files, their options, defaults and checks. | `arrival-policy.md`, `deployment.md`, `fleet-equity.md`, `fleet-fallback.md`, `mission-readiness.md`, `nonlinear-navigation.md` | `mission-readiness.md` |
| `continuous-safety.md` | Bounds on the complete motion of the linear orbital model during a hold, and a collision check against a cylinder. | none | `adtmpc-design.md`, `terminal-tracking.md`, `theory.md` |
| `control-foundations.md` | Introduction to the method: motion, braking, MPC, tubes, adaptation, contact and online operation. | `finite-contact.md`, `fleet-fallback.md`, `mission-lifecycle.md`, `nonlinear-mission.md`, `sensed-tube.md`, `terminal-handoff.md`, +1 more | none |
| `deployment.md` | The release cluster, the carrier transfer, the routes to the patches and the matching of chasers to patches. | `nonlinear-mission.md` | `configuration.md`, `fleet-equity.md`, `theory.md` |
| `drag-identifiability.md` | The arc duration below which no estimator can guarantee a smaller drag range, and how to compute it. | none | `mission-readiness.md`, `superpowers/` |
| `envisat.md` | Dimensions, mass, inertia, attachment patches and spin of the Envisat model, with sources and assumptions. | none | `mission-lifecycle.md` |
| `finite-contact.md` | Contact, adhesion and lock on the target: physical model, parameters, measurements and limits. | none | `architecture.md`, `control-foundations.md`, `mission-lifecycle.md`, `mission-readiness.md`, `nonlinear-mission.md`, `theory.md` |
| `fleet-equity.md` | How evenly the chasers share effort and fuel, and what sets the shares. | `deployment.md` | `configuration.md` |
| `fleet-fallback.md` | The stored plan that brings the whole fleet to a holding region when no new command is admitted. | none | `adtmpc-design.md`, `configuration.md`, `control-foundations.md`, `mission-readiness.md`, `nonlinear-mission.md`, `terminal-tracking.md`, +1 more |
| `mission-lifecycle.md` | The stages after the approach: attachment, detumbling, disposal burn and entry, with their gates and records. | `chaser-attitude.md`, `envisat.md`, `finite-contact.md`, `nonlinear-mission.md` | `adtmpc-design.md`, `architecture.md`, `chaser-attitude.md`, `control-foundations.md`, `theory.md`, `uncontrolled-target.md` |
| `mission-readiness.md` | What works, what the recorded evidence shows and what is still open. | `configuration.md`, `drag-identifiability.md`, `finite-contact.md`, `fleet-fallback.md`, `nonlinear-mission.md`, `nonlinear-navigation.md`, +2 more | `configuration.md`, `research-review.md`, `superpowers/` |
| `nonlinear-mission.md` | The maintained mission: physical model, control, sensing, adaptation, contact and safe continuation. | `arrival-policy.md`, `attached-flight.md`, `finite-contact.md`, `fleet-fallback.md`, `nonlinear-navigation.md`, `sensed-tube.md` | `architecture.md`, `control-foundations.md`, `deployment.md`, `mission-lifecycle.md`, `mission-readiness.md`, `theory.md`, +1 more |
| `nonlinear-navigation.md` | The reference clock, proved motion bounds, sensor models and the bounded state estimate. | `sensed-tube.md` | `architecture.md`, `configuration.md`, `mission-readiness.md`, `nonlinear-mission.md`, `theory.md` |
| `nonlinear-solver.md` | When a solver result is accepted, and how failed attempts are handled. | `composite-approach.md`, `terminal-tracking.md` | `architecture.md`, `research-review.md` |
| `orbital-held-flow.md` | Proof of the state that the nominal (planning) model reaches at the end of a hold. | none | `theory.md` |
| `physical-terminal.md` | Bounds for the terminal controller at the rotating target over a finite window (optional terminal stage). | `terminal-tracking.md`, `theory.md` | `adtmpc-design.md`, `terminal-tracking.md`, `theory.md` |
| `research-review.md` | Review of the primary literature, design decisions and remaining obligations. | `mission-readiness.md`, `nonlinear-solver.md` | `adtmpc-design.md`, `mission-readiness.md`, `theory.md` |
| `sensed-tube.md` | Tube and input bounds when the feedback uses an observed state with a bounded error. | none | `adtmpc-design.md`, `control-foundations.md`, `nonlinear-mission.md`, `nonlinear-navigation.md`, `theory.md` |
| `terminal-handoff.md` | Transfer of the terminal end state to attachment and fuel accounting (optional terminal stage). | none | `control-foundations.md` |
| `terminal-tracking.md` | Conditions under which the terminal controller keeps a chaser near its docking reference (optional terminal stage). | `continuous-safety.md`, `fleet-fallback.md`, `physical-terminal.md` | `nonlinear-solver.md`, `physical-terminal.md`, `theory.md` |
| `theory-audit.md` | Check of the equations against the code, with the errors that it found and corrected. | `theory.md` | `adtmpc-design.md`, `theory.md` |
| `theory.md` | Derivation of the orbital model, the feedback and the tube, and what each result proves. | `arrival-policy.md`, `continuous-safety.md`, `deployment.md`, `finite-contact.md`, `fleet-fallback.md`, `mission-lifecycle.md`, +8 more | `adtmpc-design.md`, `control-foundations.md`, `physical-terminal.md`, `theory-audit.md`, `uncontrolled-target.md` |
| `uncontrolled-target.md` | The freely rotating target: equations, frames, docking points and interface. | `mission-lifecycle.md`, `nonlinear-mission.md`, `theory.md` | none |
