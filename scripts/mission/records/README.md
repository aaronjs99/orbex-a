# `mission/records`

Records collected in memory during a run. The modules in `evidence/` write them to
files.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `arrays.py` | Per-chaser history and diagnostics of every planning attempt and committed interval. | `control/tubes`, `estimation/adaptation`, `mission/approach`, `numpy` | `recorder` |
| `recorder.py` | Mission record that keeps truth, navigation and controller data apart. | `arrays`, `control/fallback`, `control/tubes`, `evidence/projections`, `evidence/records`, `models/dynamics`, +1 more | `mission` |
