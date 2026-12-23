# `control/terminal`

Limits on contact speed and arm reach at the end of the approach. The controller, the
tube and the arrival check use the same functions.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `contact.py` | Upper bounds on contact speed and arm reach, compared with the capture limits. Their inputs are the planned state, the tube widths and the navigation bounds, never the true state. | `common`, `models/dynamics` | `control/tubes`, `mission`, `mission/lifecycle/nonlinear`, `solvers/gekko` |
