# Arrival with a fixed deadline

`NonlinearMissionRunner` (`scripts/mission/runner.py`) anchors one arrival
deadline per approach. Each new prediction horizon ends later than the one
before it, so a terminal condition on the last node alone could be postponed by
every plan. A fixed deadline cannot.

## Anchoring

The mission changes from rendezvous to docking when the staged routes have ended
and every chaser passes the staging checks
(`CompositeDeploymentPolicy.select_phase`). The runner anchors the deadline at the
first docking update where every chaser's nominal centre is close enough to its
previewed docking position. The limit is the declared activation distance,
`options.terminal_activation_distance_m` in the study JSON. Let $q_a$ be the observed
exact anomaly at that update, $N$ the number of docking horizon nodes and $h$ the
outer step `anom_step`. The deadline is

$$q_D=q_a+(N-1)h.$$

The time left is only $N-1$ steps, so a large activation distance forces a sprint. The
shipped study uses 0.02 m. Before that, the docking weight on position
(`mission.docking_position_weight_factor` in the configuration) sets how fast the fleet
closes in. With $w_p$ and $w_v$ the scaled position and velocity weights, the nominal
error decays at about $\sqrt{w_p/w_v}$ per radian.

It is stored in `planner.absolute_deadline_q` before that update is planned, so
it does not depend on a plan being accepted. Nothing moves or clears it
afterwards: the mission stays in the docking phase, and neither a refused plan
nor a retreat resets it.

## Terminal constraints in each plan

At exact anomaly $q_0$, `NonlinearMissionPlanner.tube_spec`
(`scripts/mission/planning.py`) finds the node of the deadline

$$k_D=\max\left(0,\left\lceil\frac{q_D-q_0}{h}\right\rceil\right)$$

and the last node that the arrival still needs. With $n_w$ the declared
`terminal_dwell_updates` and $c$ the admissible endpoints in a row so far, this is

$$k_E=\min\left(N-1,\ \max(k_D,\ n_w-c)\right).$$

Every node from $k_D$ through $k_E$ has whole-tube terminal constraints. The
approach ends at $k_E$ if no endpoint is lost, so later nodes carry only the
constraints on clearance, input and speed. In the usual case the deadline is
anchored at $k_D=N-1$ and every later endpoint is admissible. Then $k_E=k_D$: one
node is constrained, and it comes one step closer with every update.

The distance to this node matters because the tube grows along the horizon. Each
update [restarts the tube](sensed-tube.md#the-tube-restarts-from-each-navigation-box)
at the size that navigation proves. A node five steps away asks for the tube after
five steps of growth, and a node one step away for one step. If the nominal path of the
last plan is kept, the restarted tube is no wider than the plan predicted and the goal
forecast has not become worse, then the rest of that path still meets the terminal
constraints. Until 2026-12-26 all nodes from $k_D$ to the end of the horizon were
constrained. The last of them always asked for the full growth, although the approach
would have ended before.

A plan that is made ahead of its start uses $c=0$, because an endpoint can be lost
before the plan starts.

Trials on 2026-12-26 continued the saved state of update 837 of the case `heldout-c`
with larger range and bearing errors, frozen parameters and a fixed bandwidth. The
deadline was the end of update 868.

| Range and bearing errors | All nodes from $k_D$ constrained | Nodes from $k_D$ to $k_E$ constrained |
| --- | --- | --- |
| 6 times | No plan in updates 864 to 868. Deadline missed | No plan in updates 864 and 865. Arrived, contact speed bound 4.7 mm/s |
| 8 times | No plan in updates 864 to 868. Deadline missed | No plan in updates 864 to 867. Arrived, contact speed bound 5.3 mm/s |

An update has a plan only if all eight chasers got one. Without a plan the fleet flew its
stored plan, which kept the endpoints admissible for four updates and lost the fifth. With the usual errors the rule changed
nothing: the contact speed bound was 3.0 mm/s both times.

Let $e_p$ and $e_v$ be the nominal position and velocity errors from the
previewed goal, $\Omega$ the position half widths, $\Phi$ the sliding half widths
and $\Lambda$ the diagonal sliding gain. The constraints bound

$$D_p=\|\,|e_p|+\Omega\,\|_2,\qquad D_v=\|\,|e_v|+\Phi+\Lambda\Omega\,\|_2$$

by the docking position tolerance (m) and velocity tolerance (m/rad), each
reduced by the declared moving-goal error. Planning is refused when nothing
remains of a tolerance. Before the deadline is anchored there are no terminal
constraints, so the moving-goal error refuses no plan. This matters for plans that are
made several updates before they start: the predicted goal error at the end of their
horizon can exceed the position tolerance. A planning context with a contact forecast adds
contact-speed and reach constraints at the same nodes.

At constrained nodes after node zero, the solver uses tolerances multiplied by one
minus `terminal_solve_reserve` ($10^{-6}$ by default). It then rechecks the returned
arrays against the unreduced tolerances, allowing `residual_tolerance` ($10^{-8}$ by
default) on the squared ratio. The reserve leaves room for finite-precision export and
changes no returned state. This is a numerical check of the plan, not an enclosure of the
motion.

## A plan that cannot guarantee the arrival

The terminal constraints ask for more than safety. They ask that the arrival holds for the
worst case that the plan can foresee, with the tube at its full growth. When no plan can
give this guarantee, the fleet can still arrive, because each update
[restarts the tube](sensed-tube.md#the-tube-restarts-from-each-navigation-box) at the size
that navigation proves. Until 2026-12-26 such a program had no solution. The fleet then
flew its stored plan, which leads away from the target, and lost an arrival that was
within its limits.

One variable $\sigma\ge 0$ now relaxes all terminal limits of a program by the same
fraction. With $r$ the solve reserve and $g_i$ the left side of limit $i$ divided by its
right side, the program is

$$
\min\ J+\rho\,\sigma\qquad\text{subject to}\qquad g_i\le 1-r+\sigma .
$$

The cost of $\sigma$ is linear, so it is an exact penalty. If the limits can be met and
$\rho$ exceeds the sum of their multipliers, then $\sigma=0$ and the plan is the one that
the hard limits give. Otherwise the plan comes as close to the guarantee as the weight
allows. All other constraints stay hard: clearance, spacing, inputs, speed and the tube
equations. The arrival itself is still decided by the [observed sets](#entry-and-dwell),
never by a plan.

The solver option `terminal_shortfall_weight` is $\rho$, 100 by default. The saved programs
of earlier runs were solved again on 2026-12-26 to choose it:

| Saved programs with terminal limits | Hard limits | One shortfall, $\rho=100$ |
| --- | --- | --- |
| 110 of four runs with the usual errors | 110 solved | 110 solved, $\sigma<10^{-10}$, the same cost within $10^{-7}$ |
| 96 of three trials with 8 to 18 times the errors | None solved. Median of 118 to 258 iterations in each trial | 89 solved. Median of 55 to 99 iterations |

In nine of these programs the limits were then tightened to 0.1% above the smallest value
that the program can reach. The multipliers stayed below 4.

@@trials

The record of each solve holds `terminal_shortfall`: the value of $\sigma$, its weight, and
whether the plan met the unrelaxed limits.

## Entry and dwell

After each committed update, the runner evaluates $D_p$ and $D_v$ at the endpoint
against the observed goal and adds that goal's error bounds. The endpoint is
admissible when the deadline is anchored, the navigation estimate is valid, both
sums are within the docking tolerances, the anomaly-rate bound times their total
is at most 0.01 m/s, and the contact-speed and reach checks pass.

The first admissible endpoint is the whole-set entry, which must come by $q_D$.
The approach completes after `terminal_dwell_updates` consecutive admissible
endpoints. This can be before the deadline when that count is smaller than $N-1$.
The shipped study uses $N=6$ and a count of 5, so its earliest completion is at
$q_D$ itself. An endpoint lost before $q_D$ only restarts the count. A late entry,
or an inadmissible endpoint at or after $q_D$, records `ARRIVAL_DEADLINE_MISSED`
and ends the run as a failure.

## Records and limits

The result metadata keeps `arrival_state`: the exact deadline, the first admitted
anomaly, the dwell counts, whether the deadline was missed, and the `ANCHORED`,
`WHOLE_SET_ENTRY` and `DEADLINE_MISSED` events. `verify_nonlinear_arrival`
(`scripts/mission/lifecycle/nonlinear/arrival.py`) checks this record against
the saved clock and endpoint history before contact can start.

A fixed deadline does not prove that the nonlinear problem stays feasible, and
it does not provide a fallback.
