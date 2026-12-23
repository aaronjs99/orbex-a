# `evidence/records`

The mission result and the archive of hold proofs. A hold is the interval in which every
chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `archive.py` | Compressed archive that writes each hold event to disk before it returns, and a view that reads the completed holds back with all hashes checked. | `common`, `control/fallback`, `numpy`, `zstandard` | `figures/plots`, `mission/lifecycle`, `mission/lifecycle/nonlinear`, `mission/records`, `service/jobs`, `studies` |
| `results.py` | Result record of a mission and its file `mission_data.json`. | `common`, `common/io` | `evidence/projections`, `figures/plots`, `figures/publishing`, `figures/renderers`, `mission/approach/terminal`, `mission/lifecycle`, +3 more |
