# `mission/approach/references`

Phase references and horizon lengths for the planner.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `policy.py` | Selects the phase and gives its reference states, horizon length and weights. | `control/mpc`, `mission/approach`, `models/configuration`, `models/dynamics`, `models/targets`, `numpy` | `mission/approach`, `mission/approach/deployment` |
| `returning.py` | Fades the distance of a displaced fleet from its reference to zero within speed and acceleration limits. | `mission/safety`, `numpy` | `mission/approach/deployment` |
