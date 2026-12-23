# `solvers`

ORBEX-A Solvers Module.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `gekko/` | solvers.gekko package. | `common`, `control/terminal`, `control/tubes`, `gekko`, `models/dynamics`, `models/geometry`, +3 more | `evidence`, `solvers` |
| `base.py` | Abstract base classes and data structures for MPC solvers. | `common`, `constraints` | `casadi_solver`, `proposal_seed`, `registry`, `scipy_solver`, `solvers/gekko` |
| `casadi_solver.py` | CasADi solver backend for MPC optimization. | `base`, `casadi`, `common`, `constraints`, `numpy`, `proposals` | `registry` |
| `constraints.py` | Readers of the constraints an MPC problem declares, shared by the solver backends. | `common/geometry`, `numpy` | `base`, `casadi_solver`, `scipy_solver`, `solvers/gekko` |
| `controller.py` | ORBEX-A MPC Controller Module. | `common`, `control/mpc`, `numpy`, `proposal_seed`, `registry` | `evidence`, `mission/approach` |
| `proposal_seed.py` | Optional warm-start decorator preserving the authoritative solver boundary. | `base`, `numpy`, `proposals` | `controller` |
| `proposals.py` | One-interval maps of an MPC problem and the initial guesses that follow them. | `numpy` | `casadi_solver`, `proposal_seed`, `scipy_solver`, `solvers/gekko` |
| `registry.py` | Available MPC solver backends and their construction by name. | `base`, `casadi_solver`, `scipy_solver`, `solvers/gekko` | `controller` |
| `scipy_solver.py` | SciPy solver backend for MPC optimization. | `base`, `common`, `constraints`, `numpy`, `proposals`, `scipy` | `registry` |
