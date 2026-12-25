# `mission/approach/physical`

Attitude of the chasers during the approach. See
[chaser attitude](../../../../docs/chaser-attitude.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `attitude.py` | Simulates, along a saved approach, how each chaser turns to its mounting attitude with limited nozzle torque; it does not change the translation. It also checks the limits charged for the thrust direction. | `control`, `mission/attached/assembly`, `mission/contact`, `models/dynamics`, `models/geometry`, `numpy`, `scipy` | `mission/lifecycle`, `mission/lifecycle/configuration`, `studies` |
| `flight.py` | Flies the attitude of every chaser bus while the approach is simulated and gives the rotation of the thrust that follows from it. | `common`, `mission/attached/assembly`, `models/geometry`, `numpy`, `scipy` | `mission` |
