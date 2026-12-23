# `solvers`

Solver backends for the model predictive control (MPC) problem. GEKKO with IPOPT, a
nonlinear optimizer, is the default. SciPy and CasADi take only bounds and affine
constraints and refuse a problem that declares more. See
[the solver guide](../../docs/nonlinear-solver.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `gekko/` | GEKKO backend: the coupled path and tube program, target geometry and IPOPT iteration counts. | `common`, `control/terminal`, `control/tubes`, `gekko`, `models/dynamics`, `models/geometry`, +3 more | `evidence`, `solvers` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `base.py` | Base class of the backends; it refuses a problem that declares a constraint the backend does not implement. | `common`, `constraints` | `casadi_solver`, `proposal_seed`, `registry`, `scipy_solver`, `solvers/gekko` |
| `casadi_solver.py` | CasADi backend, an optional dependency; it takes bounds and affine constraints only. | `base`, `casadi`, `common`, `constraints`, `numpy`, `proposals` | `registry` |
| `constraints.py` | Reads the constraints that an MPC problem declares, for all backends. | `common/geometry`, `numpy` | `base`, `casadi_solver`, `scipy_solver`, `solvers/gekko` |
| `controller.py` | Builds the MPC problem of one planning update and solves it with the chosen backend. | `common`, `control/mpc`, `numpy`, `proposal_seed`, `registry` | `evidence`, `mission/approach` |
| `proposal_seed.py` | Wraps a backend to give it an optional initial guess, without changing the problem it solves. | `base`, `numpy`, `proposals` | `controller` |
| `proposals.py` | Affine maps of the state over each prediction interval; the backends use them as the dynamics of a problem without a tube, and initial guesses follow them. | `numpy` | `casadi_solver`, `proposal_seed`, `scipy_solver`, `solvers/gekko` |
| `registry.py` | Backends by name: `gekko`, `scipy` and, when installed, `casadi`. | `base`, `casadi_solver`, `scipy_solver`, `solvers/gekko` | `controller` |
| `scipy_solver.py` | SciPy backend; it takes bounds and affine constraints only. | `base`, `common`, `constraints`, `numpy`, `proposals`, `scipy` | `registry` |
