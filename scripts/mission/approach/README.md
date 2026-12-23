# `mission/approach`

The approach: from the release of the chasers to their docking positions at the target.
See [the composite approach guide](../../../docs/composite-approach.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `deployment/` | Release of the chasers as a cluster, their routes and the staged schedule. | `control/mpc`, `mission/approach`, `mission/approach/references`, `mission/rendezvous`, `numpy` | `mission` |
| `physical/` | Attitude of the chasers during the approach. | `mission/attached/assembly`, `mission/contact`, `models/dynamics`, `models/geometry`, `numpy`, `scipy` | `mission/lifecycle`, `mission/lifecycle/configuration`, `studies` |
| `references/` | Phase selection, reference states and horizon lengths. | `control/mpc`, `mission/approach`, `models/configuration`, `models/dynamics`, `models/targets`, `numpy` | `mission/approach`, `mission/approach/deployment` |
| `terminal/` | Certified terminal stage after a saved approach, and the check of its record. | `common`, `control/terminal`, `evidence/records`, `mission/contact`, `models/geometry`, `models/targets`, +3 more | `mission/contact`, `mission/lifecycle` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `execution.py` | `ExecutionStep`: the outcome of one fleet interval on the shared clock. | `numpy` | `mission/execution` |
| `fleet.py` | Initial states and docking assignments of the chasers. | `models`, `models/configuration`, `models/targets`, `numpy` | `mission/approach/deployment`, `scenario` |
| `models.py` | Records of a chaser's assignment and of the controller phase. | `numpy` | `fleet`, `mission/approach/deployment`, `mission/approach/references`, `mission/records`, `planning`, `safety`, +1 more |
| `planning.py` | Base planner: plans the chasers in order, each against the newest paths of the others, and then checks the planned separations. | `common`, `control/mpc`, `control/tubes`, `estimation/adaptation`, `models`, `models/dynamics`, +3 more | `mission`, `mission/records` |
| `safety.py` | Physical target margins, chaser spacing and input limits, measured separately from the tube margins. | `models`, `models/configuration`, `models/geometry`, `models/targets`, `numpy` | `mission`, `mission/execution`, `scenario` |
| `scenario.py` | The parts of a mission (target, fleet, references, safety, estimator, controller factory) in one object, with defaults for omitted ones. | `estimation/adaptation`, `fleet`, `mission/approach/references`, `models/configuration`, `models/dynamics`, `models/targets`, +3 more | `mission/approach/deployment`, `mission/records`, `planning` |
| `state.py` | State of the fleet at one shared orbit angle: each chaser's state, nominal center, tube widths and bandwidth. | `models`, `models/configuration`, `numpy` | `mission`, `mission/approach/references`, `mission/records`, `planning` |
