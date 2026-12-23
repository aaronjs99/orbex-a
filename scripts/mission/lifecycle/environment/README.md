# `mission/lifecycle/environment`

Accelerations that act on each body after the approach, in addition to central gravity:
J2 (Earth's oblateness) and air drag.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `enclosure.py` | Interval bounds on the acceleration that `point.py` computes. | `common`, `models/dynamics`, `point`, `proofs/numerics` | `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/lock` |
| `point.py` | J2 and drag acceleration of each body, added to central gravity. | `mission/attached/assembly`, `mission/contact`, `mission/lifecycle/nonlinear`, `models/dynamics`, `numpy` | `enclosure`, `mission/lifecycle/nonlinear` |
