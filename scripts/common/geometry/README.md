# `common/geometry`

Small vector helpers that several layers share: the distance between two points, the
skew-symmetric matrix of a vector, and the rotation matrix of three angles.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `algebra.py` | Point distance, skew-symmetric matrix and Tait-Bryan rotation matrix. | `numpy` | `evidence/projections`, `mission/coordination/allocation/policies`, `models/dynamics`, `models/geometry`, `models/targets`, `solvers` |
