# `evidence/projections`

Views of mission records for the Studio and its live service. No module here runs a
mission.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `samples.py` | Aligns the recorded samples of all chasers and the target orientation, and notes every cut or reconstruction. | `common/geometry`, `evidence/records`, `numpy` | `studio` |
| `studio.py` | Builds the Studio data from a mission result, and the part of it that a client does not have yet. | `numpy`, `samples` | `figures/publishing`, `mission/records`, `service` |
