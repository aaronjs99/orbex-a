# `solvers`

Solver backends for the model predictive control (MPC) problem. GEKKO is the default
and CasADi is the alternative. Both solve the coupled path and tube program of the
mission with IPOPT, a nonlinear optimizer. SciPy takes only bounds and affine
constraints. A backend refuses a problem that declares more than it implements. See
[the solver guide](../../docs/nonlinear-solver.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `tube/` | The coupled path and tube program, target geometry, IPOPT iteration counts, and the GEKKO and CasADi models that solve it. | `casadi`, `common`, `control/terminal`, `control/tubes`, `gekko`, `models/dynamics`, +4 more | `casadi_solver`, `evidence`, `gekko_solver` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `base.py` | Base class of the backends; it refuses a problem that declares a constraint the backend does not implement. | `common`, `constraints` | `casadi_solver`, `gekko_solver`, `proposal_seed`, `registry`, `scipy_solver`, `solvers/tube` |
| `casadi_solver.py` | CasADi backend, an optional dependency: solves a plain MPC problem and passes a problem with a tube to `tube/`. One thread at a time uses it. | `base`, `casadi`, `common`, `constraints`, `numpy`, `proposals`, `solvers/tube` | `registry` |
| `constraints.py` | Reads the constraints that an MPC problem declares, for all backends. | `common/geometry`, `numpy` | `base`, `casadi_solver`, `gekko_solver`, `scipy_solver`, `solvers/tube` |
| `controller.py` | Builds the MPC problem of one planning update and solves it with the chosen backend. | `common`, `control/mpc`, `numpy`, `proposal_seed`, `registry` | `evidence`, `mission/approach` |
| `gekko_solver.py` | GEKKO backend: solves a plain MPC problem and passes a problem with a tube to `tube/`. | `base`, `common`, `constraints`, `gekko`, `numpy`, `proposals`, `solvers/tube` | `registry` |
| `proposal_seed.py` | Wraps a backend to give it an optional initial guess, without changing the problem it solves. | `base`, `numpy`, `proposals` | `controller` |
| `proposals.py` | Affine maps of the state over each prediction interval; the backends use them as the dynamics of a problem without a tube, and initial guesses follow them. | `numpy` | `casadi_solver`, `gekko_solver`, `proposal_seed`, `scipy_solver` |
| `registry.py` | Backends by name: `gekko`, `scipy` and, when installed, `casadi`. | `base`, `casadi_solver`, `gekko_solver`, `scipy_solver` | `controller` |
| `scipy_solver.py` | SciPy backend; it takes bounds and affine constraints only. | `base`, `common`, `constraints`, `numpy`, `proposals`, `scipy` | `registry` |
