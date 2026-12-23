# `control/mpc`

Builds the optimization problem of model predictive control (MPC) that a solver backend
receives: dynamics, weights, bounds, references and terminal cost. No module here
imports a solver backend.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `cost.py` | Terminal cost of the horizon from a local linear-quadratic regulator (discrete Riccati equation); it does not prove that later updates stay feasible. | `numpy`, `scipy` | `mission/approach` |
| `problem.py` | Builds the MPC problem of one planning update from dynamics, weights, bounds and constraints, for any backend. | `common`, `numpy` | `solvers` |
| `references.py` | Samples a moving goal and the input that balances the nominal dynamics along it, one input per prediction interval. | `numpy` | `mission/approach/deployment`, `mission/approach/references` |
