# Attached flight

Attachment changes the plant. Free-flight adaptive dynamic-tube MPC (ADTMPC)
brings each finite chaser into its contact entry set. By default, a finite
contact and lock model must then finish before the simulator admits a rigid
assembly. Its state, uncertain geometry, remaining propellant and carried
endpoint enclosure become the initial conditions for detumbling and disposal. An
enclosure is a set that contains every state the declared model and its bounds
allow.

## Preserve the common environmental acceleration

For member $i$, let $m_i$ be its current mass, $p_i$ its attachment-frame
position and $M=\sum_i m_i$ the total mass. The assembly center is
$c=\sum_i m_i p_i/M$ and $r_i=p_i-c$ is the member's offset from it. Let
$R$ map assembly axes to inertial axes, and let $a_i$ be that member's
noncentral environmental acceleration at its own position, velocity and fuel.
Choose a virtual reference acceleration $a_0$ using the same typed
environment and uncertain parameters. Then

$$
\sum_i m_i r_i=0,\qquad
\frac{1}{M}\sum_i m_i a_i
=a_0+\frac{1}{M}\sum_i m_i(a_i-a_0),
$$

$$
\tau_{env}
=\sum_i r_i\times m_iR^Ta_i
=\sum_i r_i\times m_iR^T(a_i-a_0).
$$

These are exact identities for every physical member of the uncertain
family. Uniform acceleration changes the assembly's translation but has no
moment about its center. Evaluating the differences first prevents interval
arithmetic from assigning an independent large common acceleration to each
member's torque. Distinct drag laws and member velocities remain distinct;
the reference does not replace them. Both each member and the virtual
reference must satisfy the environment's declared domain.

`AssemblyFlowEncloser` evaluates the assembly motion in this
common-reference form. The attachment-load proof bounds the environmental
force on each member directly.

The identity uses the physical unit-rotation and mass-center graph, rather
than unrelated corners of a rectangular enclosure. The maintained rigid
model freezes mass during each integration segment and applies its declared
half-depletion maps on either side. Those maps reform the center and inertia
at the new masses. This describes that split numerical model; it is not an
exact continuous propellant-slosh or flexible-body model.

## Prove the load for the command that will run

Let $u_0$ be the bounded nozzle command from the allocator, after its fuel limit
and its load scaling at the current state. Let
$\gamma\in\{1,.75,.5,.25,.125,0\}$ be a declared common scale. Before any
motion, the allocator tries $u_\gamma=\gamma u_0$ in order. A candidate can
run only when an enclosure of the whole hold proves that every attachment's
force and moment stay at or below the declared fraction of their capacity, 0.98
by default. The proof uses the same initial uncertainty, geometry, environment,
tank and hardware limits for every candidate.

The proof is repeated for each scale. Smaller commands do not automatically
imply smaller total loads: environmental and residual-motion loads remain.
The zero command also needs its own proof. If every candidate refuses,
propagation refuses. Achieved wrench, residual and propellant flow are
recomputed from the selected command, including any admitted zero command.
The finite search is configurable through
`ThrusterSystem.attachment_backoff_scales`. It takes two to sixteen values. The
first must be one, the last must be zero, and every value must be smaller than
the one before it.

Each hold records the result of its load and flow proofs, the upper bound on the
load ratio and the SHA-256 of the full certificate, not the certificate itself. A
split burn has thousands of holds, and a full certificate repeats the assembly and
nozzle description every time. The start set, the commands and the assembly are
recorded once, so a full certificate can be computed again and compared with its
hash. When every candidate is refused, the last full certificate is kept.

## Finish detumbling with a whole-set dwell

Let $W_k$ enclose angular velocity throughout held interval $k$, let
$\omega_{tol}$ be the configured angular-speed limit and let $T_{quiet}$ be
the configured dwell. Interval $k$ contributes to quiet time only when

$$
\sup_{\omega\in W_k}\|\omega\|_2\le\omega_{tol}.
$$

An interval that is not wholly quiet resets quiet time; a refused
propagation stops the stage. A small numerical endpoint alone cannot finish
detumbling. Disposal starts only after consecutive proved
intervals cover $T_{quiet}$ and the assembly carries their final enclosure.
The descending entry interface likewise needs a whole-set event bracket;
an osculating perigee estimate or a point trajectory crossing is insufficient.

These rules apply to an assembly that carries an enclosure, as after every
finite capture. The simulators also accept an assembly without one, given as one
state. Its dwell then uses only the ends of each interval, and its entry
uses an event root of one trajectory. Neither is a whole-set proof.

## Fly through sensor gaps

The observer intersects each measurement with the state set that the proved motion
carries. A chaser without a measurement narrows nothing. When no chaser delivers one,
the set stays as the motion left it: it still contains every possible state, but it
grows until the next measurement. The feedback uses the center of that set. The rate
and dwell tests keep using the whole set, so a gap can delay the end of detumbling but
cannot make it pass early.

`completion.sensing.outages_s` declares such gaps for a study
([configuration](configuration.md)). The record of each observation keeps the number of
updates that had no measurement.

Detumbling was repeated on 2026-12-24 from the recorded capture of the central mission,
with gaps of 10, 60 and 120 s. 192 of 614 observations had no measurement. Detumbling
took 614 s with and without the gaps, and used 1.2016 kg of fuel in both cases. In the
longest gap the largest position half-width grew from 1.4 to 40 m and the largest rate
half-width from 1.9e-5 to 5.5e-4 rad/s. Both were back at the level of the run without
gaps at the first measurement after it. The true state was inside the set at all 615
recorded samples. A
second repetition had no measurement from 560 to 700 s, which covers the final quiet
interval. Detumbling then ended at 731 s, 30 s after sensing returned. This is one
capture and two sets of gaps; a disposal with gaps was not run.

## Keep the orbital sweep directed

Let $P_0,V_0$ be the initial inertial position and velocity boxes, $h$ the held
duration, and $A$ a proved bound on continuous acceleration. Let $S$ bound the
total variation of the split-depletion jumps of the center-of-mass (COM)
position, and $W$ bound angular speed across every previously proved substep and
the current trial. COM velocity jumps total at most $WS$. Double integration
then gives the componentwise cover

$$
P([0,h])\subseteq P_0+[0,h]V_0+[-d,d]^3,
\qquad d=\frac{Ah^2}{2}+S+hWS.
$$

`AttachmentLoadEncloser` uses this cover to bound where each member can be
during the hold. Its radial and velocity bootstraps, which first assume a bound
and then prove it, must still show that $A$ and $W$ apply throughout the hold.
With no propellant depletion, $S=0$. Retaining the velocity direction avoids
treating a tangential coast as independent maximum-speed travel along every
inertial axis. Member offsets, rotation, attachment loads and the
environment-domain checks remain active. An unresolved bootstrap or a state
outside the domain still refuses; this cover supplies no new physical operating
domain.

## Evidence boundary

Separate runs of the contact, lock, load-allocation and rigid-flow parts support
only their own source version and the initial sets supplied to them. They do not
establish that the 300 m mission reached those sets. Mission completion requires
the source-bound approach, actual contact and lock, detumbling dwell and entry
event in one authenticated chain. Flexible appendages, plume interaction,
physical adhesive and actuator qualification, and atmospheric demise remain
outside the maintained model.
