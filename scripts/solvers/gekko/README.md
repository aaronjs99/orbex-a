# `solvers/gekko`

solvers.gekko package.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `geometry.py` | Nonlinear support-plane exclusion of every declared spacecraft component. | `common`, `models/geometry`, `numpy` | `tube` |
| `iterations.py` | Read authoritative per-attempt IPOPT iterations without zero defaults. | none | `tube` |
| `solver.py` | GEKKO solver backend for MPC optimization. | `common`, `gekko`, `numpy`, `solvers`, `tube` | `solvers` |
| `tube.py` | Coupled nominal and dynamic-tube multiple shooting for GEKKO/IPOPT. | `common`, `control/terminal`, `control/tubes`, `gekko`, `geometry`, `iterations`, +4 more | `evidence`, `solver` |
