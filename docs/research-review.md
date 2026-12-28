# Research review

This guide lists the primary literature behind the method. For each work it says what
ORBEX-A takes from it and which of its assumptions do not hold here. The status of
every obligation of the project is in the
[ledger](mission-readiness.md#obligation-ledger).

The review was made in October 2026. It is a focused review of primary sources, not an
exhaustive search for novelty. SciSpace was used for discovery; the links identify the
material that was read. The tables distinguish preprints from published articles and say
where only an abstract was read.

A combination of adaptive tubes, model predictive control (MPC) and several chasers is
not new by itself. A publication needs a sharper comparison, and either a proof or a
scope that is stated as experimental.

## Publication status

The ellipsoidal-tube work of Buerger and Cannon is now published in *IEEE Transactions on
Automatic Control*, according to the
[author's publication record](https://markcannon.github.io/publications/). The work of
Quartullo et al. on rotating targets is published in *Journal of Guidance, Control, and
Dynamics* 49(2), 548–560; the
[author-hosted article](https://www3.diism.unisi.it/~giannibi/research/papers/jgcd26.pdf)
was read directly. The preprint citations below name the version that was read, not its
present publication status.

## What three close works leave open

**Rotating targets.** The guarantee of Quartullo et al. concerns a finite terminal set
under a disturbed discrete Hill–Clohessy–Wiltshire (HCW) model. Its uncertainty still
prevents exact finite-time docking. ORBEX-A therefore treats the entry of the whole set at
the standoff and the finite physical contact as separate phases. The
[handoff to contact](mission-lifecycle.md#current-nonlinear-handoff) carries the flight
uncertainty, the remaining fuel and the actual clock through those phases. A terminal-set
result for that linear guidance model does not certify this nonlinear, sensed, multi-body
contact transition.

**Adaptive nonlinear tubes.** The
[formulation of Sasfi et al.](https://arxiv.org/html/2209.11713v2) assumes exact state and
input observations for its membership update, and a bounded derivative error. The delayed
range and bearing measurements of ORBEX-A have bounded errors, so they need their own
propagation of the observations.

**Fast optimization.** The [AS-RTI implementation](https://arxiv.org/html/2403.07101v2)
(advanced-step real-time iteration) separates preparation from feedback, but its reported
simulation neglects the feedback delay. ORBEX-A measures the complete cycle of an accepted
command. Separate processes or a faster message transfer alone do not establish a physical
deadline.

## Works read in full

Some of these works are also in the next table. For them, this table rests on the later
reading of the full text.

| Primary work | Relevant result and required conditions | Consequence for ORBEX-A |
|---|---|---|
| [Sasfi, Zeilinger and Köhler, Automatica 2023](https://arxiv.org/html/2209.11713v2) | Nonlinear adaptive tube guarantees require a valid contraction metric, nested truth-containing parameter sets and admissible terminal ingredients. Parameter convergence is not automatic. | Membership also uses the observations of the target, and every unresolved hypothesis is retained. A narrower eccentricity range from the first orbit observations is not drag learning. |
| [Buerger and Cannon, March 2026 preprint](https://arxiv.org/html/2603.05029v1) | Feasibility-preserving nonlinear tube optimization needs its parameter-affine model, valid linearization remainder and terminal construction. Reported iteration costs vary substantially. | Another way to compute proposals must pass the same admission as the present one. The time of the proofs counts as well as the time of the solver. |
| [Frey, Nurkanović and Diehl, AS-RTI, 2024](https://arxiv.org/html/2403.07101v2) | Advanced preparation bounds local numerical error under regularity and initialization conditions. It does not certify a global physical deadline. | The complete command cycle is timed, not only the solver. |
| [Quartullo et al., variable-horizon MPC, 2024 preprint](https://arxiv.org/html/2410.08807v1) | Finite-time interception uses a discrete linear system, known target trajectory, bounded disturbances and a finite terminal set. | Entry into an acceptable contact set and progress are separate obligations. A finite safe retreat is not convergence to capture. |
| [Botelho, Rosa and Lemos, EuroGNC 2026](https://eurognc.ceas.org/archive/EuroGNC2026/pdf/CEAS-GNC-2026-069.pdf) | Retained whole-maneuver feedback reduces replanning for a linear time-varying model in relative orbital elements with bounded disturbances. | A stored plan is reused only when it contains the complete endpoint and the present fuel covers it. |
| [Jönsson et al., September 2026 preprint](https://arxiv.org/html/2609.26593v1) | Multi-servicer guidance uses a near-circular relative model and an exact inner-loop stability argument. | A useful comparison. Its stability result does not replace the admission of uncertain sampled actuation, nonconvex component geometry and compliant contact. |

## Related work and its assumptions

| Primary work and access | What it means for ORBEX-A | Assumptions that do not carry over |
| --- | --- | --- |
| [Lopez, Slotine and How, *Dynamic Tube MPC*, 2019 preprint](https://arxiv.org/abs/1907.06553), paper inspected | Optimizing the tube geometry and the bandwidth of the boundary-layer feedback together is established prior work. ORBEX-A keeps this joint formulation and compares it with a fixed bandwidth. In the [held-out comparison](claims.md#held-out-comparison-of-the-four-arms) the dynamic bandwidth neither helped nor harmed. | The uncertainty and sliding-feedback hypotheses still need to hold for the delivered sampled commands. |
| [Morozov et al., *Performance Analysis of Adaptive Dynamic Tube MPC*, 2020 preprint / 2021 SciTech](https://arxiv.org/abs/2012.12403), primary abstract inspected | Comparisons of adaptive dynamic tube MPC (ADTMPC), dynamic tube MPC and tube MPC, and experimental benefits of adaptive tubes, predate ORBEX-A. A benefit has to be shown for this mission under equal conditions. | Its adaptation assumes dynamics that are linear in the uncertain parameters. The orbital parameters enter nonlinearly, so ORBEX-A uses interval membership instead. Pendulum experiments do not establish spacecraft identification, contact or online fleet performance. |
| [Köhler et al., nonlinear robust adaptive MPC](https://arxiv.org/abs/1911.02899), primary paper inspected | Estimator updates, uncertainty descriptions and tube construction need compatible monotonicity conditions. | A smaller parameter box alone does not prove recursive feasibility. |
| [Limon et al., *On the Design of Robust Tube-Based MPC for Tracking*, 2008](https://idus.us.es/bitstreams/18ad8ca8-e9a7-4782-8920-b0899d0cf769/download), primary paper inspected | A terminal cost alone is insufficient. The requested pose accuracy and the admissibility of the tube need explicit conditions. | Admissible references and an invariant terminal set for tracking preserve feasibility in the stated linear-system setting. |
| [Rebollo et al., *MPC for Tracking Applied to Rendezvous with Tumbling Targets*, 2024](https://arxiv.org/abs/2403.10986), full text inspected | Envisat tracking with artificial reference trajectories and terminal ingredients is a close baseline. A comparison should include a strong tracker under the same admission rules. | HCW translational dynamics, realizable chaser attitude and the specified target propagation differ from uncertain nonlinear free flight and contact. |
| [Quartullo et al., variable-horizon robust MPC for moving targets, 2024 preprint / 2025 article](https://arxiv.org/abs/2410.08807), full text inspected | Terminal sequences and horizon adaptation directly address final-distance conservatism and finite-time interception. | The proof is for the stated discrete linear system, bounded disturbances and known moving target. It is not a nonlinear exact-contact theorem. |
| [Quartullo et al., *Robust Variable Horizon MPC for Rendezvous with Rotating Target*, JGCD, online December 2025](https://www3.diism.unisi.it/~giannibi/research/papers/jgcd26.pdf), primary author manuscript inspected | The journal extension includes Envisat and Monte Carlo benchmarks and adaptive terminal constraints for finite completion to a final set. It is a particularly close final-distance comparator. | The normalized HCW/additive-disturbance assumptions and finite acceptable final set must remain explicit. |
| [Wabersich and Zeilinger, predictive safety filtering](https://arxiv.org/abs/1812.05506), primary formulation inspected | ORBEX-A keeps the performance proposal separate from the policy that enforces safety. A complete valid continuation must remain available after every accepted proposal. | A finite backup window does not supply an invariant terminal refuge or infinite viability. |
| [Didier et al., predictive stability filters, 2024](https://arxiv.org/abs/2401.11183), primary abstract/formulation inspected | Safety and convergence need separate conditions, for example the decrease of a value function of an extended state. | A pointwise safety filter or a solved nonlinear program does not prove progress. |
| [Leeman, Köhler and Zeilinger, robust nonlinear MPC via disturbance feedback, 2025 preprint](https://arxiv.org/abs/2509.18760), primary abstract inspected | Joint nominal, feedback and error-bound design via successive convexification is a useful alternative proposal architecture. | Its recursive-feasibility and stability results require its own model, feedback and terminal assumptions. No superiority over the present implementation was measured. |
| [Buerger and Cannon, ellipsoidal-tube adaptive nonlinear MPC, 2026 preprint](https://arxiv.org/abs/2603.05029), primary abstract inspected | Bounded linearization errors and feasibility-preserving search offer a principled route to cheaper nonlinear proposals. | The specified parameter-affine basis model and robust terminal ingredients require a new derivation for ORBEX-A. |
| [Frey, Nurkanović and Diehl, AS-RTI, 2024](https://arxiv.org/abs/2403.07101), primary abstract inspected | A preparation phase can be separated from a short feedback phase. The latency of the complete accepted command is what counts. | Local convergence and error results do not establish global collision or contact safety. |
| [Behrendt et al., time-constrained spacecraft MPC, 2025](https://arxiv.org/abs/2501.13236), primary abstract inspected | Six-degree-of-freedom rendezvous evaluated with space-grade processing is a more relevant timing reference than a desktop solver return alone. | Different plant and constraints prohibit a direct raw-runtime comparison. |
| [Xu et al., distributed cascaded multi-spacecraft capture, *Advances in Space Research*, July 2026](https://www.sciencedirect.com/science/article/abs/pii/S027311772600517X), publisher abstract/introduction/contributions inspected; full paper unavailable | Close prior work already combines multi-spacecraft tumbling-target capture, layers of control Lyapunov and barrier functions, pose control, collision avoidance and deadlock handling. | Its reported accuracy is not a comparison against ORBEX-A's uncertain whole-set contact gates. Its performance and global-optimality claims cannot be adopted without the complete formulation and matched experiments. |
| [Jönsson et al., decentralized multiple-servicer rendezvous and docking, September 2026 preprint](https://arxiv.org/abs/2609.26593), primary abstract inspected | A recent decentralized proof of concept with six-degree-of-freedom MPC includes soft docking and inter-servicer/obstacle constraints. | The stated tractable linear time-invariant formulation and three-servicer MATLAB study with fixed obstacle arrangements do not cover this uncertain nonlinear eight-agent lifecycle. |

Where an assumption of these works does not hold for ORBEX-A, their guarantee does not
apply. That is a missing guarantee, not evidence of a collision or an overload.

## The tube edge is a contact-set issue

Let $\bar d$ be the nominal signed normal distance from a hull patch, and let $r_n>0$
bound the normal error of every admissible state. Before contact, a sufficient condition
that the whole tube does not penetrate is

$$
  \bar d-r_n\geq0.
$$

Placing the nominal point at $\bar d=r_n$ lets the nearest admissible state touch, while
another admissible state can remain at distance $2r_n$. Exact simultaneous point contact
of every state is impossible under that nonzero two-sided uncertainty. Moving the nominal
target does not resolve this geometry.

The mission therefore needs a finite capture set: bounds on the patch footprint, the
approach cone, the penetration, the closing speed and the travel of the compliant pads.
A modeled transition through contact and lock follows. The gates at the start of contact
are sufficient entry conditions only. [Finite contact](finite-contact.md) describes the
bounds on each contact step and on the loads after the lock.

Moving goals and moving obstacles can use a common forecast of the target's pose and
geometry, but they impose different constraints. Tracking asks for entry into a moving
acceptable set. Avoidance asks for exclusion from moving occupied sets throughout the
hold. Their uncertainty and terminal conditions are not interchangeable.
