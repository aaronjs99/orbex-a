# `mission/contact/control`

Commands during contact and the checks of each step. A positioner is the movable arm of
a chaser that carries its adhesive pad. See
[finite contact](../../../../docs/finite-contact.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `controller.py` | Station-keeping force and torque of each chaser, and positioner accelerations with limited speed and bandwidth, from the observed states. | `models/dynamics`, `numpy`, `scipy` | `mission/contact` |
| `guards.py` | Checks positioner limits, pad loads and clearances in each step and records the extreme values. | `numpy` | `mission/contact` |
