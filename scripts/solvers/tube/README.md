# `solvers/tube`

The coupled path and tube program of the mission. It optimizes the nominal path and its
tube together. The tube is a set around the path that contains the true state while the
declared error bounds hold. `program.py` states the equations once, through the interface
in `model.py`. GEKKO and CasADi implement that interface and solve the program with
IPOPT, a nonlinear optimizer. See
[the solver guide](../../../docs/nonlinear-solver.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `casadi_model.py` | The program in CasADi, with exact derivatives and IPOPT in the same process. | `casadi`, `model`, `numpy` | `casadi_solver` |
| `gekko_model.py` | The program in GEKKO, which runs IPOPT through the APMonitor program. | `common`, `gekko`, `model`, `numpy` | `gekko_solver` |
| `geometry.py` | Keeps a chaser outside every box of the target with one separating plane for each box and prediction node. | `common`, `models/geometry`, `numpy` | `program` |
| `iterations.py` | Reads the iteration count of one solve from the IPOPT log and never fills in a missing count. | none | `program` |
| `model.py` | Interface of a modelling backend: variables, constraints, objective, solve and readback. | none | `casadi_model`, `evidence`, `gekko_model`, `program` |
| `program.py` | Coupled nominal path and tube as one nonlinear program, its acceptance checks and its retries. | `common`, `control/terminal`, `control/tubes`, `geometry`, `iterations`, `model`, +4 more | `casadi_solver`, `evidence`, `gekko_solver` |
