# Nonlinear solver acceptance and failure handling

Adaptive dynamic-tube model predictive control (ADTMPC) optimizes the nominal path
of a chaser, its tube and its feedback bandwidth together in one nonlinear
program. IPOPT solves it, through GEKKO or through CasADi. A success flag
from this backend is necessary but insufficient. Every equation and inequality of the model
(dynamics, tube, epigraph, geometry, input, state and terminal constraints) is
recorded by name, and its residual is read back for the returned candidate. An
epigraph constraint keeps an auxiliary variable above an absolute value or a norm.
Python then recomputes the composite support margins, the terminal suffix, the
tube and bandwidth bounds and, for docking, the exact contact speed and reach
limits. A violation above `1e-8` is rejected. The contact limits get no tolerance.
The eight largest named residuals and their stage/component context are saved in
`solver_info` as `largest_constraint_residuals`.

## Backends

`solver.backend` in the mission configuration selects how the program reaches IPOPT.
`config/envisat.yaml` and `config/stage.yaml` name `casadi`; a configuration without the
option uses `gekko`.

- `gekko` writes a model file and starts APMonitor, a separate program
  that reads the file and calls its own IPOPT.
- `casadi` builds the same expressions in memory, derives exact first and second
  derivatives and calls IPOPT in the mission process. It needs the `casadi` extra.

`solvers/tube/program.py` states the equations, the acceptance checks and the retries
once for both. The IPOPT options below apply to both, and every candidate passes the
same residual check. The records name the backend, and a run directory keeps every
program that was solved: the APMonitor files, or the CasADi program with its starting
values, bounds and solution. `casadi.Function.deserialize` reads the decompressed text of
`program.casadi.gz` as a function of the variables that returns the cost and the
constraint residuals.

The two were compared on 25 December 2026 by solving each program of two recorded
missions twice. The programs had 165 or 231 variables and 370 to 588 constraints.

| Mission | Solves | Largest cost difference | Largest position difference | Mean time, GEKKO | Mean time, CasADi |
|---|---|---|---|---|---|
| Eight chasers in transfer, updates 44 and 45 | 16 | 3.2e-7 | 7.2e-8 m | 15.7 s | 1.2 s |
| Two chasers in transfer and deployment, updates 538 to 540 | 6 | 3.5e-7 | 2.5e-7 m | 2.8 s | 1.0 s |
| Two chasers in docking, from update 642 | 12 | 3.3e-7 | 3.7e-7 m | 1.8 s | 0.7 s |

Both backends solved every program. The programs of the last row include the contact
limits. The times are wall-clock times on a four-core machine that was flying other
missions as well. One CasADi solve used 0.3 to 0.4 s of processor time, and 0.2 s in
docking. CasADi expressions are not safe across threads, so its solves run one after
another, while GEKKO solves of different chasers run side by side.

## Hard bounds and fixed bandwidth

IPOPT normally relaxes user variable bounds before optimization. Its final
reported constraint violation can exclude violations of the original unrelaxed
bounds. Both maintained backends therefore set native
`bound_relax_factor 0` on every attempt and record that option. This preserves
the intended hard bounds; it does not weaken the independent residual gate.
See the [official IPOPT option definition](https://coin-or.github.io/Ipopt/OPTIONS.html#OPT_bound_relax_factor).

Every attempt also sets `mu_max 1e3`, which caps IPOPT's barrier parameter.
Without it the parameter could rise to about 1e12 in the first iterations and
throw a nearly feasible initial iterate across a neighbouring chaser. The solve
then ended at a point where the spacing constraint between the two chasers was
locally infeasible, although a valid plan existed. The cap changes the path to the
optimum, not the problem or its tolerances. All 12 failed solves of the 140-update
central adaptive/dynamic run recorded on 10 December 2026 had this cause. In a replay
with the cap, all 12 solved. On 22 problems that already solved, it gave the same
objective within 3e-9 relative.

Every attempt sets `tol 1e-8` and `constr_viol_tol 1e-9` as well. Once the docking
constraints apply, IPOPT's optimality error can level off just above the 1e-9 that
APMonitor requests, on a plan that meets every constraint to about 1e-11. IPOPT then
reports an acceptable level and APMonitor discards the plan. In two docking replays
recorded on 23 December 2026, 10 of the failed solves ended this way, with errors from
1.0e-9 to 6.4e-9. The first option accepts such a plan. The second keeps the
constraints at 1e-9, and the independent residual gate is unchanged.

In one chaser MPC subproblem reconstructed from an eight-chaser sequential run,
a backend without `bound_relax_factor 0` returned success
while the normalized terminal-velocity constraint had residual approximately
`5.22233e-6`. Tightening only the outer GEKKO convergence settings did not repair
it. Disabling native bound relaxation solved the same problem with maximum
retained residual approximately `2.08e-14`. This is evidence about that saved
problem, not a guarantee of success on every future nonlinear program.

When bandwidth is fixed by equal bounds or zero permitted change, its values
are parameters, rather than equal-bound optimization variables with
redundant zero-rate inequalities. The initial bandwidth must satisfy the declared
bounds; it is never clipped to make an inconsistent initial tube appear feasible.
Adaptive bandwidth remains an optimization variable.

The prescribed initial nominal state and initial `Phi`/`Omega` box are also
parameters. Their finite values, nonnegative tube components and complete
initial state-box bounds are validated before construction. Future states,
tubes and adaptive bandwidths remain decisions with the same objective and
hard constraints. This removes redundant initial equalities and the artificial
optimization direction through the norm of a fixed zero position box. In an
exact reconstructed Envisat problem, a representation with decision variables and
initial equalities exhausted 1200 iterations despite a numerically feasible
initial physical iterate. The parameter representation passed the same retained
residual gate on its first attempt, with maximum residual approximately
`1.52e-12`. This qualifies that numerical problem; it does not establish a
complete Envisat mission or universal solver convergence.

For composite spacecraft, `solver.composite_geometry_mode` defaults to `free`.
`config/envisat.yaml` selects the other mode, `reference_corridor`. It fixes one
initial-iterate support witness (a supporting plane) per component and node. It
keeps every component, the original finite-body/tube and uncertainty supports,
the normalized component-margin postcheck and the continuous-flow guard. It
removes free normal/absolute-value decision variables and retains their
restricted objective constants. It is a stricter feasible set, so a safe detour
using another component face may be rejected. Invalid modes and an initial iterate
that is not outside a component are refused; there is no automatic mode fallback. See the
[support equations, trapping example and same-problem timing
evidence](composite-approach.md#optional-reference-support-corridor).

This corridor is constructed from a nominal RK4 rollout of the guessed held
controls, starting at the prescribed current state. A supplied state hint is
validated but does not replace that rollout in this mode. A previous optimized
trajectory may not have been executed: the independent admission guard can
select a stored fallback instead. The initialization diagnostic records the
rollout policy and the maximum displacement from the supplied state hint. In the
`free` mode a supplied state hint is the initial iterate, and each normal starts
from the reference position at its node.

Planes chosen around the moving goal can impose incompatible constant
constraints on a current state on another side of the spacecraft. In one retained
native attempt with such planes, ten of eleven node-zero component inequalities
were negative; the worst was approximately −18.224 m. IPOPT could not alter the
prescribed initial state to repair those inequalities. This diagnoses the
selected numerical corridor, rather than physical unreachability. The rollout
seed prevents that goal/current-state mismatch; its geometry check still does
not establish feasibility of the complete horizon. All original support,
dynamics, input, terminal and independent execution gates remain active.

Solver diagnostics record the selected mode, including failed numerical
attempts. A resumed study (`python run.py --resume`) keeps the source, inputs and
solver settings frozen in its run directory. A run with other solver settings is a
new run. It is not part of a matched comparison and cannot replace the original
failed result.

A separate retained fixed-bandwidth problem failed its warm and cold attempts
without the parameter representation and the hard-bound option. With both, that
identical problem solved with residual below `1e-14`. A full mission comparison
after a backend repair must use a separate matched source cohort, which is a set of
runs with the same frozen source. Replacing a failed baseline with one successful
re-solve would confound the scientific study.

## Bounded attempts and cleanup

APMonitor is the program through which GEKKO calls IPOPT. Its `MAX_MEMORY` option
is a base-ten exponent for the sparsity storage available per equation. It is
**not a number of megabytes**: the maintained default `4` means `10**4` sparsity
elements. Every public setting accepts an integer from `2` through `10`, rejecting
booleans, floats and values such as `512`. See the [official APMonitor option definition](https://apmonitor.com/wiki/index.php/Main/OptionApmMaxMemory).

A retained Envisat study failed during model allocation with `MAX_MEMORY=1024`,
before any fleet update or safety admission. A memory-only replay with `512`
reproduced the allocation failure before writing a result. Replaying that exact
archived nonlinear model with only this setting changed to `4` reached native IPOPT
success with an unscaled constraint residual of `1.46e-11`. The other model
input bytes were identical. This isolates the allocation failure for that
problem; numerical solution and subsequent mission admission are separate
checks. Historical raw inputs retain the invalid setting, and follow-up runs
use a separately frozen source cohort.

One solve makes at most three attempts. The first uses the supplied warm start, or
a rollout of the nominal dynamics when there is none. If an attempt with a warm
start fails, one cold retry drops the supplied guesses. If the last attempt
returned a candidate that failed the acceptance checks, one refinement takes that
candidate as its warm start, with convergence tolerances of `1e-12` and scaling
disabled. Physical constraints, the acceptance tolerance, uncertainty and
actuator limits remain unchanged. `solver_info["attempts"]` lists every attempt.

Ordinary direct backend calls clean their temporary local models after success or
failure. The instrumented nonlinear study and live-service controller deliberately
retain the working directories of every attempt under the run's `native/` archive,
including failures and cold retries. The attempt journal `native-attempts.jsonl`
records the outcome of each attempt and the SHA-256 digest of every file in its
directory. The source and input digests of the run are in `source-manifest.json`
for a study and in `source-inputs.json` for a live job. This changes cleanup
policy, not the equations or acceptance gates.

An optimization failure is an **unknown numerical outcome**, not a proof that
the requested motion is impossible. The mission keeps the failed solve's
diagnostics. It does not apply an unverified zero input, arbitrary brake or
fabricated trajectory. Physical time continues, and the fleet follows the
fallback feedback that was admitted before the attempt. If no admitted hold
remains, the run stops and records the failure. See
[the fleet fallback](fleet-fallback.md) for the
conditions under which the stored plan stays admissible.
