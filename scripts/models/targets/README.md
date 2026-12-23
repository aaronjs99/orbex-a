# `models/targets`

Models of the uncontrolled target: where it is, how it turns and where a chaser can
dock. The mission uses `spacecraft.py` and `nonlinear.py`; no command selects a cylinder
target. See [the uncontrolled target](../../../docs/uncontrolled-target.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `cylinder.py` | Free rigid-body target with a cylinder as collision shape. | `models/configuration`, `models/dynamics`, `models/geometry`, `numpy`, `prescribed` | `snapshot` |
| `docking.py` | Assigns each chaser a docking point on the side of a cylinder target, from its approach direction. | `numpy`, `prescribed`, `scipy` | `prescribed` |
| `nonlinear.py` | Target motion under the nonlinear plant: the simulated truth, and a preview that starts from a navigation estimate. | `models/dynamics`, `models/geometry`, `numpy`, `scipy` | `mission` |
| `prescribed.py` | Cylinder target whose Euler angles change at constant rates per radian of orbit angle, and the target interface of the fleet, reference and safety services. | `common/geometry`, `docking`, `models/configuration`, `models/geometry`, `numpy` | `cylinder`, `docking`, `mission/approach`, `mission/approach/references` |
| `snapshot.py` | Rebuilds a target from a recorded snapshot and lists the fields that identify it. | `cylinder`, `spacecraft` | `mission/approach/terminal` |
| `spacecraft.py` | Free rigid-body target made of the declared parts and attachment patches. | `models/dynamics`, `models/geometry`, `numpy` | `mission/lifecycle/configuration`, `snapshot` |
