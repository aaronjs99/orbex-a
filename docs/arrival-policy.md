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

The solver option `terminal_shortfall_weight` is $\rho$, 100 by default. Saved programs of
earlier runs were solved again on 2026-12-26 to choose it. They have the earlier limits with
the grown tube.

| Saved programs with terminal limits | Hard limits | One shortfall, $\rho=100$ |
| --- | --- | --- |
| 110 of four runs with the usual errors | 110 solved | 110 solved, $\sigma<10^{-10}$, the same cost within $10^{-7}$ |
| 96 of three trials with 8 to 18 times the errors | None solved. Median of 118 to 258 iterations in each trial | 89 solved. Median of 55 to 99 iterations |

In nine of these programs the limits were then tightened to 0.1% above the smallest value
that the program can reach. The multipliers stayed below 4.

### Why the earlier limits were replaced

Until 2026-12-26 the limits were hard and used the grown tube of node $k$. They asked for an
arrival in the worst case of the whole horizon. With large navigation errors no plan can give
that. The fleet then flew its stored plan, which leads away from the target, and lost an
arrival that was within its limits. Trials continued the saved state of update 819 of the
robustness reference case for up to 52 updates, with larger range errors, frozen parameters
and a fixed bandwidth. The deadline was the end of update 868. An arrival that is ready by the
deadline has its five admitted endpoints in updates 864 to 868. The speeds are the largest
contact speed bound of these endpoints; the limit is 10 mm/s.

| Range errors | Hard limits, grown tube | One shortfall, grown tube | One shortfall, start tube |
| --- | --- | --- | --- |
| Usual | Arrived by the deadline, 3.4 mm/s | Arrived by the deadline, 3.4 mm/s | Arrived by the deadline, 3.4 mm/s |
| 8 times | No plan after update 864, deadline missed | Arrived by the deadline, 9.6 mm/s | Arrived by the deadline, 5.5 mm/s |
| 18 times | Deadline missed | Three endpoints over the limit, up to 11.7 mm/s. First admitted endpoint in update 867 | Arrived by the deadline, 7.9 mm/s |

The shortfall alone is not enough. With the grown tube the plans hurry toward the goal to win
back room that the check never asks for, and the speed takes the fleet close to its limit or
over it. With the start tube no plan of these trials needed a shortfall, and the speeds agree
within 0.01 mm/s with trials that had no arrival limits at all. With the usual errors the
three versions agree in every printed digit.

### Larger range errors

The same trials were flown with the merged limits and still larger errors. Then the filter
learned to [cancel the constant part of the range error](nonlinear-navigation.md#sensor-products-and-state-estimation)
in its velocity bound, and three of them were flown again. All have frozen parameters and a
fixed bandwidth, except the one with the usual errors, which flew with the adaptive options
of its mission. The speeds are the largest contact speed bound of the last five endpoints.

| Range errors | Constant part counted twice | Constant part cancelled |
| --- | --- | --- |
| Usual | Arrived by the deadline, 3.38 mm/s | Arrived by the deadline, 3.26 mm/s |
| 24 times | Arrived by the deadline, 9.17 mm/s | Not flown |
| 30 times | Deadline missed. First admitted endpoint in update 868, up to 10.5 mm/s before | Arrived by the deadline, 9.73 mm/s |
| 40 times | Deadline missed, 11.0 to 16.3 mm/s | Deadline missed, 10.5 to 18.0 mm/s |

With the usual errors the sliding tube at the start of the last plan is 23% smaller. With 18,
24, 30 and 40 times the errors, arms that learned the navigation error, an option that has
since been [removed](control-foundations.md#what-adaptation-can-improve), and used a dynamic
bandwidth gave the same outcome as the frozen ones, with speeds within 1%.

The trials start with the narrow navigation boxes of a mission with the usual errors. Two
missions therefore flew from the release with 18 times the errors, before the constant part
was cancelled. One had frozen parameters and a fixed bandwidth, the other learned its error
and had a dynamic bandwidth. The largest half-width of their position boxes was 22 mm shortly
after the release and stayed between 9 and 13 mm in the last 370 updates. Both arrived by the deadline, with
8.58 and 8.54 mm/s. The trials had given 7.89 and 7.87 mm/s. The missions were stopped after
the arrival.

### Directions instead of distances

The same trials were flown with
[links between the chasers](nonlinear-navigation.md#directions-from-several-chasers-replace-the-distance).
Every chaser measures its two nearest peers with errors of up to 1 mm and 0.001 in each
direction component. The errors of the directions to the target keep their usual size of
3e-5. The first four trials have frozen parameters and a fixed bandwidth, the last one
adapted parameters and a dynamic bandwidth. The third column gives the half-width of the
widest position box in the last updates.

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

A missed deadline is not a loss of safety: the fleet still has a proved plan and stands
beside its docking points. The study option `arrival_attempts` (1 by default) therefore
allows more than one attempt. After a miss the deadline is cleared, and the plans have no
terminal limits. The next attempt begins with a new deadline at the first docking update
where every nominal center is within the activation distance. This can be the next update.
The entry and the dwell of the missed attempt do not count.

Within an attempt nothing changes: its deadline is fixed, and no plan can postpone it. The
number of attempts is declared before the flight, so the arrival cannot be postponed
without end either.

Three trials show what this is for. Each continues the saved state of update 819 of the
reference mission, whose arrival is due at 835.6 s, with frozen parameters and a fixed
bandwidth. No chaser gets any measurement during the outage.

| Outage of all sensors | Half-width of the widest position box at the first deadline | Attempts used | Result |
| --- | --- | --- | --- |
| From 812.5 s to the end | 9.7 mm | 1 | Arrives on time, 23 s after the last measurement, 8.51 mm/s |
| 799.5 s to 844.5 s | 18.2 mm | 4 | Misses three deadlines and arrives at 852 s, 2.72 mm/s |
| From 790.5 s to the end | 27.5 mm | 1 allowed | Misses the only deadline, 45 s after the last measurement |

In the first trial the check that every chaser reaches its patch had 0.2 mm left at the last
endpoint, so an outage before the arrival can hardly be longer. In the second trial the
fleet flew a new plan in 66 of 67 updates and its stored plan in the other one. The sensors
came back 7.5 s before the arrival. The third attempt had an admissible endpoint by its
deadline, but lost it afterwards: the new measurements showed how far the chasers had
drifted, and they corrected their positions. In the third trial the position error reached
27.5 mm after 45 s. A plan stored near the target starts with a limit of 30 mm, or 1.1 times
the present error if that is larger, so new plans end at some point of a long outage
([how long a stored plan lasts](fleet-fallback.md#how-long-a-stored-plan-lasts-without-measurements)).

Since these trials navigation has a
[tighter bound of the position](nonlinear-navigation.md#interval-propagation-and-regional-residuals),
and new plans are [rehearsed during an outage](fleet-fallback.md#new-plans-during-an-outage).
Two outages were then flown from the same saved state:

- **From 815 s to the end.** The fleet arrives on time, as it does without the two changes.
  At the last endpoint the bound of the contact speed fell from 7.65 to 6.79 mm/s, and the
  check of the reach had 5.6 mm left instead of 3.2 mm.
- **799.5 s to 844.5 s.** From 832 s on, 32 s after the last measurement, no new plan is
  proved to its end without measurements. The fleet therefore flies its stored retreat instead
  of waiting near the docking points. When the sensors come back it is up to 1.9 m from them. It then
  returns and closes 4% of the distance in each update. The trial ended after 90 updates,
  0.6 m from the docking points and before an arrival. Before the change the fleet waited near
  the docking points and arrived at 852 s, with plans that were not checked for a longer
  outage.

These are trials of the last updates, not missions. `config/outage-study.json` declares
complete missions with such outages. They have not been flown to the end yet. Its third
mission, with an outage after the release,
[completed](claims.md#a-mission-without-any-sensor-after-the-release).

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
