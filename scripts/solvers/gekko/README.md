# `solvers/gekko`

The GEKKO backend. The mission uses the program in `tube.py`. It optimizes the nominal
path and its tube together, with IPOPT, a nonlinear optimizer. The tube is a set around
the path that contains the true state while the declared error bounds hold. See
[the solver guide](../../../docs/nonlinear-solver.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `geometry.py` | Keeps a chaser outside every box of the target with one separating plane for each box and prediction node. | `common`, `models/geometry`, `numpy` | `tube` |
| `iterations.py` | Reads the iteration count of one solve from the IPOPT log and never fills in a missing count. | none | `tube` |
| `solver.py` | GEKKO backend: solves a plain MPC problem and passes a problem with a tube to `tube.py`. | `common`, `gekko`, `numpy`, `solvers`, `tube` | `solvers` |
| `tube.py` | Coupled nominal path and tube as one nonlinear program for GEKKO and IPOPT. | `common`, `control/terminal`, `control/tubes`, `gekko`, `geometry`, `iterations`, +4 more | `evidence`, `solver` |
