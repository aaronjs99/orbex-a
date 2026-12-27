# `mission/safety`

Builds the fallback plan of the fleet and its proofs. The plan leads each chaser to its
refuge, a region around one fixed holding point. The modules that propose a reference
prove nothing. A proposed route becomes the plan only after every proof and check has
passed. See [the fallback guide](../../../docs/fleet-fallback.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `braking.py` | Proposes references that first stop the motion of the chasers relative to each other and then the motion they share, while the fleet spreads out. | `common`, `control/fallback` | `routes` |
| `construction.py` | Proves one proposed route window by window, halves a window whose proof fails and lets the tubes grow. | `control/fallback`, `drift` | `search` |
| `drift.py` | Proved bounds on the drift of a chaser, its relative acceleration without input, for a refuge controller whose own drift model is zero. | `common`, `control/fallback`, `models/dynamics`, `proofs`, `python-flint` | `construction`, `forecast`, `mission/execution`, `reuse`, `setting` |
| `endpoint.py` | The fleet states from which a fallback route starts: an estimate, the proved end of a performance hold, or a later state of the stored plan. | `common`, `control/fallback`, `estimation/navigation`, `models/dynamics`, `proofs` | `mission`, `mission/execution`, `planner`, `witness` |
| `forecast.py` | Proves the target motion and attitude, the occupied volume and the drift that a search needs. | `control/fallback`, `drift`, `geometry`, `models/dynamics`, `proofs`, `providers` | `planner`, `search` |
| `geometry.py` | Proved boxes around the target's components, from a proved attitude flow or for every attitude. | `common`, `control/fallback`, `proofs`, `python-flint` | `forecast` |
| `limits.py` | Limits that let a stored plan follow the planned paths: the room between them, the room to the target and the acceleration that a law can track. | `models/geometry`, `numpy` | `mission`, `routes` |
| `path.py` | The planned states that a fallback route follows before it retreats. | `common`, `control/fallback`, `reference` | `mission`, `mission/execution`, `routes` |
| `planner.py` | Prepares fallback plans of the fleet from an estimate, from the end of a hold or for a later start. | `control/fallback`, `endpoint`, `forecast`, `models/dynamics`, `numpy`, `reuse`, +3 more | `mission` |
| `providers.py` | Returns one stored proof on every call. Unlike a local function, this object can be sent to a separate planning process; the receiver still checks the scope of the proof. | none | `forecast` |
| `proximity.py` | Radius around the target, never smaller than its occupied size. It selects the near routes and the geometry from the observed attitude; the radius proves no clearance. | `models/geometry` | `setting`, `tracking` |
| `reference.py` | Exact piecewise polynomial references with continuous acceleration that end at rest at a fixed point, and their bounds. | `common`, `control/fallback`, `numpy` | `mission/approach/references`, `path`, `routes`, `turning` |
| `resources.py` | Force margin and fuel bound of a command from the declared study propulsion. | `common`, `control/fallback` | `setting` |
| `reuse.py` | Checks that an installed plan still covers the next update. | `control/fallback`, `drift`, `models/dynamics` | `planner` |
| `routes.py` | Proposes the near and far fallback routes in a fixed order, and those that leave a near target when measurements are missing. | `braking`, `limits`, `numpy`, `path`, `reference`, `tracking`, +1 more | `planner`, `search` |
| `search.py` | Chooses when the tubes of a proposed route can grow and tries the routes until one has a complete proof and passes an additional condition, if there is one. | `construction`, `control/fallback`, `forecast`, `numpy`, `routes`, `tracking` | `mission/execution`, `planner`, `witness` |
| `setting.py` | The plant, hardware, geometry and limits that every fallback proof of a mission shares. | `common`, `control/fallback`, `drift`, `estimation/navigation`, `models/dynamics`, `proximity`, +1 more | `mission`, `witness` |
| `target_bounds.py` | Proved bounds on the error between each moving docking goal and its numerical preview. | `common`, `models/dynamics`, `proofs`, `python-flint` | `mission`, `mission/lifecycle/nonlinear` |
| `tracking.py` | Tube sizes and gains of the tracking laws, and their scaling to wider tubes. | `common`, `control/fallback`, `proximity` | `routes`, `search` |
| `turning.py` | Predicts how the target turns and proposes references that turn with it. | `models/dynamics`, `numpy`, `reference`, `scipy` | `routes` |
| `witness.py` | The compact record and the complete archived witness of a prepared plan. | `control/fallback`, `endpoint`, `estimation/navigation`, `search`, `setting` | `planner` |
