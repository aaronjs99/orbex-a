# `models/configuration`

The scenario configuration: one class per section of the YAML file, and the loader. See
[the configuration guide](../../../docs/configuration.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `loader.py` | Reads a scenario YAML file into the configuration classes and refuses unknown settings. | `common`, `common/io`, `model`, `numpy`, `types` | `model` |
| `model.py` | `SimulationConfig`: the whole scenario, made of the section classes in `types.py`. | `loader`, `numpy`, `types` | `cli`, `loader`, `mission/approach`, `mission/approach/references`, `models/dynamics`, `models/targets`, +2 more |
| `types.py` | Settings of orbit, MPC, target, tube, mission policy and solver, each with its checks. | `common`, `numpy` | `loader`, `model` |
