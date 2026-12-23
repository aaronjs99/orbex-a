# `mission/attached/assembly`

The rigid body that the target and the attached chasers form: its model, proved bounds
on its motion, and its navigation.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `flow.py` | Proved boxes around the whole assembly state, carried from one held command to the next. | `common`, `mission/contact/dynamics`, `mission/lifecycle/environment`, `model`, `numpy`, `proofs/numerics`, +1 more | `mission/attached/disposal`, `mission/contact`, `model`, `observation` |
| `model.py` | Rigid assembly after capture: mass properties with fuel use, state, equations of motion and joint loads (SI units, inertial frame). | `common`, `flow`, `mission/attached`, `mission/contact`, `models/dynamics`, `numpy`, +1 more | `flow`, `mission/approach/physical`, `mission/attached`, `mission/attached/disposal`, `mission/contact`, `mission/contact/dynamics`, +4 more |
| `observation.py` | Navigation of the captured assembly from sensors carried by the chasers, with bounded errors. | `common`, `flow`, `mission/contact`, `model`, `numpy`, `proofs/numerics`, +2 more | `mission/attached`, `mission/attached/disposal` |
