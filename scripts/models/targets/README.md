# `models/targets`

Models of the uncontrolled target: where it is, how it turns and where a chaser can
dock. See [the uncontrolled target](../../../docs/uncontrolled-target.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `contracts.py` | Target interface of the approach scenario and its safety service. | `models/geometry`, `numpy` | `mission/approach` |
| `nonlinear.py` | Target motion under the nonlinear plant: the simulated truth, and a preview that starts from a navigation estimate. | `models/dynamics`, `numpy`, `scipy` | `mission` |
| `spacecraft.py` | Free rigid-body target made of the declared parts and attachment patches. | `models/dynamics`, `models/geometry`, `numpy` | `mission/lifecycle/configuration` |
