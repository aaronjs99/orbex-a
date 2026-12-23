# `mission/safety`

Builds the fallback plan of the fleet and its proofs. The plan leads each chaser to its
refuge, a region around one fixed holding point. The modules that propose a reference
prove nothing. A proposed route becomes the plan only after every proof and check has
passed. See [the fallback guide](../../../docs/fleet-fallback.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `braking.py` | Proposes references that first stop the motion of the chasers relative to each other and then the motion they share. | `common`, `control/fallback`, `reference` | `contingency`, `planner` |
| `candidates.py` | Builds and checks fallback candidates that end in a refuge, and searches a bounded number of them. | `common`, `control/fallback`, `drift`, `reference`, `resources` | `mission/online`, `planner` |
| `contingency.py` | Proposes references that keep a given acceleration for a short time and then brake to rest. | `braking`, `common`, `control/fallback`, `reference` | `mission`, `planner` |
| `drift.py` | Proved bounds on the drift of a chaser, its relative acceleration without input, for a refuge controller whose own drift model is zero. | `common`, `control/fallback`, `models/dynamics`, `proofs`, `python-flint` | `candidates`, `mission/execution`, `mission/online`, `planner` |
| `geometry.py` | Proved boxes around the target's components, from bounds on the target's attitude and position. | `common`, `control/fallback`, `proofs`, `python-flint` | `mission/online`, `planner` |
| `planner.py` | Builds the fallback plan of the fleet and its proofs, from a navigation estimate or from the proved end of a hold (the interval in which every chaser keeps one command). | `braking`, `candidates`, `common`, `contingency`, `control/fallback`, `drift`, +9 more | `mission`, `mission/execution` |
| `providers.py` | Returns one stored proof on every call. Unlike a local function, this object can be sent to a separate planning process; the receiver still checks the scope of the proof. | none | `mission/online`, `planner` |
| `proximity.py` | Radius around the target, never smaller than its occupied size. The planner uses its near-target proposals when every chaser is inside this radius; the radius proves no clearance. | `models/geometry` | `planner` |
| `reference.py` | Exact piecewise polynomial references with continuous acceleration that end at rest at a fixed point, and their bounds. | `common`, `control/fallback` | `braking`, `candidates`, `contingency`, `mission/online`, `planner` |
| `resources.py` | Force margin and fuel bound of a command from the declared study propulsion. | `common`, `control/fallback`, `proofs` | `candidates`, `planner` |
| `target_bounds.py` | Proved bounds on the error between each moving docking goal and its numerical preview. | `common`, `models/dynamics`, `numpy`, `proofs`, `python-flint`, `scipy` | `mission`, `mission/lifecycle/nonlinear` |
