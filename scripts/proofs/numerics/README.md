# `proofs/numerics`

Interval arithmetic for rigid bodies. The proofs of contact, lock and attached flight in
`mission/` share it.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `rigid_interval.py` | Vector, matrix, quaternion and rotation-vector operations on intervals. | `common` | `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/dynamics`, `mission/contact/lock`, `mission/contact/sensing`, +1 more |
