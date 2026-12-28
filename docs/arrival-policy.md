# Arrival with a fixed deadline

`NonlinearMissionRunner` (`scripts/mission/runner.py`) anchors one arrival
deadline per attempt to arrive. A mission has one attempt unless its study
[allows more](#further-attempts). Each new prediction horizon ends later than the one
before it, so a terminal condition on the last node alone could be postponed by
every plan. A fixed deadline cannot.

## Anchoring

The mission changes from rendezvous to docking when the staged routes have ended
and every chaser passes the staging checks
(`CompositeDeploymentPolicy.select_phase`). The runner anchors the deadline at the
first docking update where every chaser's nominal center is close enough to its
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

`ArrivalAttempts` (`scripts/mission/arrival.py`) stores it before that update is
planned, so it does not depend on a plan being accepted. Nothing moves it
afterwards: the mission stays in the docking phase, and neither a refused plan
nor a retreat resets it.

## Terminal constraints in each plan

At exact anomaly $q_0$, `NonlinearMissionPlanner.tube_spec`
(`scripts/mission/planning.py`) finds the node of the deadline

$$k_D=\max\left(0,\left\lceil\frac{q_D-q_0}{h}\right\rceil\right)$$

and the last node that the arrival still needs. With $n_w$ the declared
`terminal_dwell_updates` and $c$ the admissible endpoints in a row so far, this is

$$k_E=\min\left(N-1,\ \max(k_D,\ n_w-c)\right).$$

Every node from $k_D$ through $k_E$ has terminal limits. The approach ends at $k_E$ if no
endpoint is lost, so later nodes carry only the constraints on clearance, input and speed.
In the usual case the deadline is anchored at $k_D=N-1$ and every later endpoint is
admissible. Then $k_E=k_D$: one node has limits, and it comes one step closer with every
update. A plan that is made ahead of its start uses $c=0$, because an endpoint can be lost
before the plan starts.

### The limits forecast the arrival check

The tube of a plan grows along the horizon, because it covers the worst errors of all steps
ahead. The arrival check does not see that growth. Each update
[restarts the tube](sensed-tube.md#the-tube-restarts-from-each-navigation-box) at the size
that navigation proves, and the check follows directly after the restart. The limits at every
node $k$ therefore use the nominal path at that node and the tube at the start of the plan.

Let $e_{p,k}$ and $e_{v,k}$ be the nominal position and velocity errors from the previewed
goal, $\Omega_0$ the position half widths at the start, $\Phi_0$ the sliding half widths there
and $\Lambda$ the diagonal sliding gain. The limits bound

$$D_p=\|\,|e_{p,k}|+\Omega_0\,\|_2,\qquad D_v=\|\,|e_{v,k}|+\Phi_0+\Lambda\Omega_0\,\|_2$$

by the docking position tolerance (m) and velocity tolerance (m/rad), each
reduced by the declared moving-goal error. Planning is refused when nothing
remains of a tolerance. Before the deadline is anchored there are no terminal
limits, so the moving-goal error refuses no plan. This matters for plans that are
made several updates before they start: the predicted goal error at the end of their
horizon can exceed the position tolerance. A planning context with a contact forecast adds
limits on the contact speed and the reach at the same nodes.

If the fleet keeps the nominal path of the last plan, and neither the restarted tube nor the
goal error has become wider, then the rest of that path still meets the limits. This is a
forecast, not a guarantee. When navigation gets worse, the check sees a wider tube than the
plan assumed. Safety does not depend on the forecast: clearance, spacing, inputs and the
stored retreat use the tube with its growth, and the [observed sets](#entry-and-dwell) decide
about the arrival.

Limits on the grown tube would ask for an arrival in the worst case of the whole horizon. In
trials from a saved state near the target, hard limits of that kind lost the arrival at 8 and
at 18 times the usual range errors, although the fleet could have arrived within its limits.
With limits that a plan [may exceed at a cost](#a-plan-that-cannot-meet-the-limits), the plans
still hurried toward the goal to win back the growth. At 18 times the errors the bound on the
contact speed then exceeded its limit at three endpoints.

At nodes after node zero, the solver uses limits multiplied by one minus
`terminal_solve_reserve` ($10^{-6}$ by default). It then rechecks the returned arrays against
the unreduced limits. The reserve leaves room for finite-precision export and changes no
returned state. This is a numerical check of the plan, not an enclosure of the motion.

### A plan that cannot meet the limits

A safe plan must not be refused because its arrival is in doubt. One variable
$\sigma\ge 0$ relaxes all terminal limits of a program by the same fraction. With $r$ the
solve reserve and $g_i$ the left side of limit $i$ divided by its right side, the program is

$$
\min\ J+\rho\,\sigma\qquad\text{subject to}\qquad g_i\le 1-r+\sigma .
$$

The cost of $\sigma$ is linear, so it is an exact penalty. If the limits can be met and
$\rho$ exceeds the sum of their multipliers, then $\sigma=0$ and the plan is the one that
hard limits give. Otherwise the plan comes as close to the limits as the weight allows. All
other constraints stay hard. The record of each solve holds `terminal_shortfall`: the value
of $\sigma$, its weight, and whether the plan met the unrelaxed limits.

The solver option `terminal_shortfall_weight` is $\rho$, 100 by default. In saved programs
whose limits could only just be met, the multipliers stayed below 4. In 110 saved programs
with the usual errors, $\sigma$ stayed below $10^{-10}$ and the cost equaled that of hard
limits within $10^{-7}$.

### Larger range errors

These results are for a fleet without measurements between the chasers. The trials continued
the saved state of update 819 of the reference case of the robustness study, with larger range
errors than the study declares. The deadline was the end of update 868. The fleet arrived by
the deadline with up to 30 times the range errors and missed it with 40 times. At 30 times the
errors the bound on the contact speed was 9.73 mm/s, and 10 mm/s are allowed. This arrival
needs the filter to
[cancel the constant part of the range error](nonlinear-navigation.md#sensor-products-and-state-estimation)
in its velocity bound. Without that, the same trial missed the deadline.

The trials start with the narrow navigation boxes of a mission with the usual errors. One
mission therefore flew from the release with 18 times the errors, before the filter canceled
the constant part. It also arrived by the deadline, with 8.58 mm/s, and was stopped after the
arrival.

### Directions instead of distances

With [links between the chasers](nonlinear-navigation.md#directions-from-several-chasers-replace-the-distance)
every chaser also measures its two nearest peers, and the directions of the whole fleet
replace the distance. The same trials were flown with such links, whose errors are up to 1 mm
and 0.001 in each direction component. The errors of the directions to the target keep their
usual size of 3e-5. The first four trials have frozen parameters and a fixed bandwidth, the
last one adapted parameters and a dynamic bandwidth. In the second row each measured vector
is only added to the box of the peer. The third column gives the half-width of the widest
position box in the last updates.

| Range errors | Links | Widest box | Arrival |
| --- | --- | --- | --- |
| 40 times | None | 10 mm | Deadline missed, 10.5 to 18.0 mm/s |
| 40 times | Added to the box of the peer | 5.4 mm, growing | By the deadline, 7.44 mm/s |
| 40 times | Directions of all chasers | 1.2 mm | By the deadline, 3.68 mm/s |
| 100 times | Directions of all chasers | 1.2 mm | By the deadline, 3.71 mm/s |
| 1000 times | Directions of all chasers | 1.3 mm | By the deadline, 3.78 mm/s |

With 1000 times the errors a single distance is wrong by up to 1 m, and yet the arrival is
as slow as with 40 times the errors. A
[complete mission](claims.md#a-mission-with-100-times-the-range-errors) with 100 times the
errors, adapted parameters and a dynamic bandwidth also arrived by the deadline, with
3.78 mm/s. The plans need the
[forecast of the navigation error](sensed-tube.md#where-the-bound-comes-from) for this. With
the bound for a chaser on its own and 100 times the errors, no plan was found from update
820 on.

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
or an inadmissible endpoint at or after $q_D$, misses the deadline. The run then
ends as a failure with `ARRIVAL_DEADLINE_MISSED`, unless it has an attempt left.

### Further attempts

A missed deadline is not a loss of safety: the fleet still has a proved plan and is near its
docking points. The study option `arrival_attempts` (1 by default) therefore
allows more than one attempt. After a miss the deadline is cleared, and the plans have no
terminal limits. The next attempt begins with a new deadline at the first docking update
where every nominal center is within the activation distance. This can be the next update.
The entry and the dwell of the missed attempt do not count.

Within an attempt nothing changes: its deadline is fixed, and no plan can postpone it. The
number of attempts is declared before the flight, so the arrival cannot be postponed
without end either.

Two missions of `config/outage-study.json` lose every sensor near the arrival, and one of them
needs a further attempt. Without an outage their arrival is due 835.6 s after the release.

- **No sensor from 815 to 900 s, case `blind-arrival`.** The mission has
  [completed](claims.md#an-arrival-without-any-sensor). The fleet
  arrives on time, after 835.6 s, in its only attempt. The bound on the contact speed is at
  most 6.8 mm/s, and 10 mm/s are allowed. In a trial of the last updates with this outage, the
  check that every chaser reaches its patch had 5.6 mm left at the last endpoint.
- **No sensor from 800 to 845 s, case `late-arrival`.** The mission has
  [completed](claims.md#an-arrival-in-the-second-attempt-after-a-loss-of-all-sensors). The
  fleet misses its first deadline. When the sensors come back it returns, and it arrives in
  the second of six allowed attempts, 962.6 s after the release.

An outage of the second kind lasts too long to wait beside the docking points. In a trial, no
new plan was proved to its end without measurements from 32 s after the last measurement on.
The fleet then flies its stored retreat
([new plans during an outage](fleet-fallback.md#new-plans-during-an-outage)).

## Records and limits

The result metadata keeps `arrival_state`: the number of attempts allowed, the exact
deadline and the first admitted anomaly of the last attempt, the dwell counts, whether the
last allowed deadline was missed, and the `ANCHORED`, `WHOLE_SET_ENTRY` and
`DEADLINE_MISSED` events of all attempts. `verify_nonlinear_arrival`
(`scripts/mission/lifecycle/nonlinear/arrival.py`) takes from it only the updates at which
attempts began. It judges every saved endpoint again, and the whole record must follow from
that before contact can start.

A fixed deadline does not prove that the nonlinear problem stays feasible, and
it does not provide a fallback.
