# `mission/execution`

Executes each hold, a short interval in which every chaser keeps one command. A hold is
admitted when it passes every check. Admission comes before the simulated truth moves;
sensing and records follow.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `bindings.py` | Checks that each optimized tube stage matches independently recomputed source values. | `common`, `control/fallback`, `models/dynamics`, `numpy`, `proofs` | `coordinator` |
| `blackout.py` | Carries the observation boxes through a blackout and narrows them when sensing returns. In the mission a blackout starts when a motion proof for a fallback hold is missing, because navigation needs that proof before it can use new packets. | `common`, `control/fallback`, `mission/safety` | `coordinator`, `rehearsal` |
| `collection.py` | Lets Python search for unused cycles of objects only between updates, so that no command waits for it. | none | `mission` |
| `contracts.py` | Records of an execution step, a blackout estimate and an execution failure. | `common`, `estimation/navigation`, `mission/approach` | `coordinator` |
| `coordinator.py` | Runs the holds of one planning update: admission of the plan or the fallback, truth motion, sensing and archiving. | `bindings`, `blackout`, `common`, `contracts`, `control`, `control/fallback`, +13 more | `mission` |
| `nominal.py` | Proves the endpoint of the nominal (Carter-Humi) motion over one hold and transfers the tube to it. | `common`, `control/tubes`, `estimation/navigation`, `models/dynamics`, `numpy`, `proofs` | `coordinator` |
| `plant.py` | Integrates the numerical truth of each chaser over one hold without committing it. | `common`, `numpy`, `scipy` | `coordinator` |
| `rehearsal.py` | Computes how long the stored plan is proved if all sensors fail now: it flies the plan in advance from the last navigation boxes. It accepts a new stored plan only if that plan is proved to its end, or as long as the caller needs, for every chaser that gets no measurements. | `blackout`, `common`, `control/fallback`, `mission/safety`, `models/dynamics` | `mission` |
| `sensing.py` | Takes sensor packets from truth and delivers them after their delay, with an audit record. | `models/dynamics` | `coordinator` |
| `stages.py` | Measures the wall time of an update in each stage of its execution, the part of it that a spacecraft would have to compute and the part that only one spacecraft needs, and compares every command with the start of its hold. | none | `coordinator` |
