# `models`

Physical models of the simulation and of the controller: orbit and clock, relative
motion, attitude, target shape and scenario configuration. See
[the Envisat model](../../docs/envisat.md) and
[the uncontrolled target](../../docs/uncontrolled-target.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `configuration/` | Configuration classes of a scenario and the YAML loader. | `common`, `common/io`, `numpy` | `cli`, `mission/approach`, `mission/approach/references`, `models/dynamics`, `models/targets`, `service/jobs`, +1 more |
| `dynamics/` | Relative motion, attitude and rigid-body motion, with their clocks and frames. | `common`, `common/geometry`, `models/configuration`, `numpy`, `python-flint`, `scipy` | `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, `estimation/membership`, +23 more |
| `geometry/` | Target shape as a union of boxes, attachment patches, keep-out margins and the mounting frame. | `common`, `common/geometry`, `models/dynamics`, `numpy`, `scipy` | `estimation/navigation`, `mission/approach`, `mission/approach/physical`, `mission/approach/terminal`, `mission/contact`, `mission/lifecycle/configuration`, +5 more |
| `targets/` | Target motion: the simulated truth, the preview from navigation and simpler targets. | `common/geometry`, `models/configuration`, `models/dynamics`, `models/geometry`, `numpy`, `scipy` | `mission`, `mission/approach`, `mission/approach/references`, `mission/approach/terminal`, `mission/lifecycle/configuration` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
