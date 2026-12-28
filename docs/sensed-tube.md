# ADTMPC with bounded observation error

ADTMPC is adaptive dynamic tube model predictive control. It plans a nominal path for
each chaser and a tube around that path which must contain the true state. The
feedback that keeps the state in the tube uses an observed state, and the observation
has a bounded error. This guide gives the tube and input bounds for that case.
Section 5 of `theory.md` derives the bounds for an exactly known state. The code is in
`scripts/control/tubes/`: the feedback law is in `model.py`, the bounds are in
`sample_hold.py` and the check of a solved plan is in `sensed.py`.

The performance controller flies the chasers while all checks pass. Otherwise the
stored plan that `fleet-fallback.md` describes flies them. The performance controller
solves a multiple-shooting problem with IPOPT, through GEKKO or CasADi. In multiple shooting the
states at the planning nodes are unknowns besides the inputs, and the dynamics link each
node to the next one. Only the first node is given: it is the current nominal center.

The nominal dynamics are linear in the relative state, with coefficients that depend on
the scheduled reference anomaly. A separate proof bounds the difference between the
nonlinear and the nominal acceleration over the planned region. This residual bound
enters the tube as acceleration forcing. The reference clock and the coordinate frame
are explicit. The true anomaly of an orbit that is integrated in nonlinear Cartesian
form need not equal the scheduled reference anomaly.

Let the true error from the nominal center be `e=(ep,ev)`, with a position part in m
and a velocity part in m/rad. The feedback uses the observation `e+n`. The observation
error has the component bounds `|n| <= N`, with `N=(Np,Nv)`. Let `s=ev+Lambda ep` be
the sliding error. The tube is given by `|ep|<=Omega` and `|s|<=Phi`. Inside it
`|ev|<=V` with `V=Phi+Lambda Omega`, so `R=(Omega,V)` bounds the complete error.
`A` is the nominal acceleration matrix, and `deltaA` bounds its uncertainty. `Lambda`
is the sliding gain and `alpha` is the feedback bandwidth, both in 1/rad. The
nonlinear mission planner sets `deltaA` to zero, because its residual bound contains
the whole difference between the two accelerations. All products and inequalities
below are componentwise except matrix-vector products. The ancillary law is the
feedback that is added to the nominal input. As implemented, it is

```
ua(e) = -A e - Lambda ev
        -(deltaA |e| + alpha Phi) sat(s/Phi).
```

`sat` limits each component to [-1, 1]. At a zero component of `Phi`, the
implementation uses `sign(s)` for that component. The term `alpha Phi sat(s/Phi)` is
exactly `alpha clip(s,-Phi,Phi)`, so it vanishes there. No proof step divides an
observation error by `Phi`.

The feedback is sampled and then held. Evaluated on the observation, it satisfies

```
|ua(e+n)| <= (|A|+deltaA)(R+N) + Lambda(V+Nv) + alpha Phi.
```

The right side is the reserved ancillary input. The planner keeps this much of the
input limits free for the feedback, and it keeps the declared actuator error free as
well. If it reserved only the ideal feedback `ua(e)`, the actuator could saturate and
the tube bound would not hold.

The observation error also acts as an extra forcing. Its bound uses three facts:
`||e+n|-|e||<=N`, `|sat(a)-sat(b)|<=2`, and clipping never increases the distance
between two values:

```
|ua(e+n)-ua(e)| <= (|A|+deltaA)N + Lambda Nv
                  +2 deltaA R + alpha(Nv+Lambda Np) = Fobs.
```

This inequality holds even at `Phi=0`. It is conservative, because it lets the
uncertain saturation term use its full two-sided range. The held-feedback comparison of
`theory.md` bounds how much the error can grow while the feedback is held. `Fobs` is
added to its forcing, and the larger input reserve enters its bounds on the error
derivatives. The first-exit argument then applies with these larger bounds. It shows
that there is no first time at which the error leaves the tube. It is valid only if the
declarations of the complete state, coefficients, residual, observation, input and
maximum hold cover the executed interval.

The resulting positive systems are `Phi'=-alpha Phi+Ftotal` and
`Omega'=-Lambda Omega+Phi`. `Ftotal` is the sum of four bounds: the model error, the
disturbance, the change during a hold, and `Fobs`. The disturbance bound includes the
actuator error and a small numerical reserve.

Each planning stage has a peak value of `Phi` and of `Omega`, at least as large as the
values at both ends of the stage. Within a stage the gains, the forcing and the peak of
`Phi` that drives `Omega` are constant. Each solution therefore moves in one direction
only, and the peak also covers the values between the ends. The reserve and the forcing
are computed from these peaks, so the planner solves for all of them together.

The field `measurement_error_abs` of `DynamicTubeSpec` (`specification.py`) declares `N`
and is optional. If it is absent or zero in every component, the code uses the
expressions for an exactly known state, and both cases give identical bounds. Solver
records then contain the version `held-ancillary-bounded-v1`. With a nonzero vector
they contain `held-ancillary-observation-bounded-v2`. The nonlinear mission accepts
only plans of this second version.

### Where the bound comes from

The mission runner sets `N` for each plan with `NavigationAllowance`
(`estimation/navigation/allowance.py`). The position part is 1.5 times the error that the
measurements of one instant leave, plus the drift until the next ones are used. It is never
less than 1.5 times the half-width of the present observation boxes, or than the study option
`observation_position_floor_m` (0.0015 m by default). The velocity part is 1.5 times the
present half-width and at least `observation_velocity_floor_m_per_rad` (0.5 m/rad).

For a chaser on its own, the error of one instant is the error of the measured distance plus
the error of the direction times the distance. With
[links between the chasers](nonlinear-navigation.md#directions-from-several-chasers-replace-the-distance)
the runner also forecasts what the directions of several chasers leave. It runs the
calculation of the filter (`locate`) on the measurements that the sensor model expects at the
present positions, and takes the length of the vector of half-widths. That length changes
when the fleet turns during a plan, by up to about 30% in samples near the target; a factor
of 1.5 covers this. The smaller of the two errors counts.

`N` is a forecast and not a proof about later errors. A lost link or a hidden target can
make a box wider. The check before each hold, described below, finds that before the command
is used. The fallback plan then commands the rest of the update, and the next plan uses the
wider boxes. The fallback plan has a [larger budget of its own](fleet-fallback.md#order-of-the-routes).

### How the executor uses it

The executor uses the first stage of a plan. It recomputes the bounds of that stage and
refuses a plan whose stored values differ by more than a small tolerance. It then
raises the reserve and the forcing to at least their exact rational values. Before each
hold it checks, among other conditions, that

- the state starts inside the tube: the proof of the previous performance hold shows
  this, and without such a proof the whole observation box must lie in the tube;
- the whole observation box lies within `N` of the observed state;
- the feedback lies within the reserve, and the command needs no clipping.

`nonlinear-navigation.md` describes the complete checks. If one fails, the executor
refuses the performance command, and the fallback plan commands the rest of the current
controller update.

### The tube restarts from each navigation box

The comparison carries the worst errors of all past holds from plan to plan. Its widths
settle near the values that the declared `N` forces, however well navigation does.
Navigation proves a second set at the same time: the box $\mathcal N_k$ of the present
state. Around the nominal center $z=(z_p,z_v)$ this box proves the widths

$$
\Omega^{\mathcal N}=\max_{x\in\mathcal N_k}|x_p-z_p|,\qquad
\Phi^{\mathcal N}=\max_{x\in\mathcal N_k}|x_v-z_v+\Lambda(x_p-z_p)|.
$$

Each maximum is taken per axis. It lies at an end of the position interval and of the
velocity interval, so it is exact. After each controller update the runner replaces
$(\Phi,\Omega)$ of a chaser by $(\Phi^{\mathcal N},\Omega^{\mathcal N})$, rounded up, if
neither is larger on any axis (`restart_tube` in `sensed.py`). The nominal center does not
move, so the restart asks for no command.

Two properties follow.

- **The true state stays in the tube.** It lies in $\mathcal N_k$, and the new tube
  contains all of $\mathcal N_k$. The first hold of the next plan therefore passes the
  check of the whole box and needs no proof from an earlier hold.
- **No plan is lost.** $\Phi'=-\alpha\Phi+F$ and $\Omega'=-\Lambda\Omega+\Phi$ have
  nonnegative couplings, and `F` and the input reserve do not decrease with $\Phi$ and
  $\Omega$. With the same nominal path and bandwidth, smaller starting widths give
  smaller widths, a smaller reserve and larger distances at every later time. A path that
  meets the constraints from the carried widths also meets them from the restarted ones.

The restart does not lower the declared `N`. The tube grows again within a plan, and over
a long horizon it tends to the same widths as before. The gain is in the first updates of
each plan and in the arrival check, which uses the widths of the present moment.

Two trials on 2026-12-26 continued a saved state of a held-out mission for its last 32
updates. The saved state is that of update 837 of the case `heldout-c`, flown with the
adaptive arm and a dynamic bandwidth. The table gives the largest value of the eight
chasers at the end of the last update.

| | Usual errors, as recorded | Usual errors, restart | Four times the errors, restart |
| --- | --- | --- | --- |
| Position width $\Omega$, mm | 9.4 | 0.8 | 2.8 |
| Sliding width $\Phi$, m/rad | 1.41 | 0.27 | 0.71 |
| Position bound at arrival, of 40 mm | 33.0 | 19.7 | 22.0 |
| Velocity bound at arrival, of 9 m/rad | 5.8 | 1.5 | 2.4 |
| Contact speed bound, of 10 mm/s | 8.2 | 3.0 | 4.1 |
| Reserve in the reach of the mechanism, mm | 6.7 | 22.0 | 19.7 |

The last column was flown with frozen parameters and a fixed bandwidth. Without the
restart the same trial missed its arrival deadline. The first
[complete mission with the restart](claims.md#robustness-study-first-missions) repeated an
earlier one. The largest radius of a position tube fell from 90 to 16 mm, and the path, the
fuel and the arrival stayed the same.

These expressions prove a conditional result: the tube contains the error if the
declared bounds hold. Actual navigation coverage, nonlinear residual bounds, swept
geometry, fallback entry and finite contact are separate admission requirements.

A single check on 2026-10-16 compared the code with its earlier exact-state version. It
checked 1,200 cases without observation error for exact equality. It also checked
18,000 finite samples of the feedback at the tube boundary and with observation noise,
including zero sliding widths. A local GEKKO installation solved the problem without
and with observation error and returned the corresponding version and forcing fields.
The records of this check are not part of the repository. The samples exercise the
implementation. The inequalities above state the sufficient bound and its assumptions.

## Shorter execution holds

For each performance hold the executor computes a new nominal center for the end of the
hold (`scripts/mission/execution/nominal.py`). It encloses the nominal endpoint in a
small certified box and takes the midpoint of the box as the new center. The endpoint
defect is the largest distance, in each component, from this midpoint to the edge of
the box. It bounds the numerical error of the new center. Let $\delta_p$ and
$\delta_v$ be its position and velocity parts, $\lambda$ a component of `Lambda`
and $\alpha$ a component of `alpha`. The executor adds the defect to the tube:
`Omega` grows by $\delta_p$ and `Phi` by $\delta_v+\lambda\delta_p$. This step is
the center transfer.

The planner reserves this numerical error in advance. It assumes the hold width
$H>0$, which is one controller update (`anom_step`) divided by `feedback_substeps`;
both values are in the mission YAML. Let $\epsilon_p$ and $\epsilon_v$ be the
componentwise position and velocity error budgets of one transfer. They are numerical
enclosure allowances, separate from physical disturbance and sensing bounds. The study
options `nominal_position_transfer_budget_m` (1e-9 m by default) and
`nominal_velocity_transfer_budget_m_per_rad` (1e-8 m/rad) set them.

The actual hold $h$, with $0<h\le H$, can be shorter. A segment of the installed
fallback plan may end earlier, or its controllers may allow only shorter holds. Shorter
holds mean more center transfers in the same time. With the full budget at every
transfer, the plan would understate the accumulated error. Requiring $h=H$ would
reject every shortened hold, even one that is otherwise admissible.

For a nonnegative decay rate $a$, define its positive comparison weight

$$
w_a(t)=\begin{cases}(1-e^{-at})/a,&a>0,\\t,&a=0.\end{cases}
$$

It is the value that a constant unit forcing builds up from zero over a hold of width
$t$ in a system with decay rate $a$. The planner treats each center transfer as a
constant forcing over the hold and adds it to the two positive systems above. Component
by component, this reset forcing is $\epsilon_p/w_\lambda(H)$ for `Omega` and
$(\epsilon_v+\lambda\epsilon_p)/w_\alpha(H)$ for `Phi`. The weight is concave and
$w_a(0)=0$, so $w_a(h)/w_a(H)\ge h/H$. The executor therefore requires its
independently certified endpoint defects to satisfy the stricter rational budgets

$$
\delta_p\le\frac hH\epsilon_p,\qquad
\delta_v\le\frac hH\epsilon_v.
$$

With these budgets both resets stay within the value that the planned forcing builds up
over the actual hold. This includes the coupled jump $\delta_v+\lambda\delta_p$ of the
sliding error. The executor refuses a hold that is not positive or is longer than
$H$. It also refuses a certified defect above its budget. The transfer record contains
the budget that was used. For a shortened hold, its entry
`nominal_endpoint_budget_origin` adds the planned budget and the exact scale $h/H$.
At $h=H$ the full budget applies and the record has no such entry. Stage peaks,
observation coverage, physical flow, geometry, continuation and resource admission are
still checked independently. The scaling lets a shortened hold be admitted. It does not
establish mission convergence.
