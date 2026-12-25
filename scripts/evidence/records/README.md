# `evidence/records`

The mission result, the lifecycle of the stages after it and the archive of hold proofs. A
hold is the interval in which every chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `archive.py` | Compressed archive that writes each hold event to disk before it returns, and a view that reads the completed holds back with all hashes checked. | `common`, `control/fallback`, `numpy`, `zstandard` | `figures/plots`, `mission/lifecycle`, `mission/lifecycle/nonlinear`, `mission/records`, `service/jobs`, `studies` |
| `lifecycle.py` | File `lifecycle_data.json` of the stages after the approach. It names the approach file by its hash instead of repeating it, and the states of the captured assembly are joined from the stage records. | `common`, `common/io` | `cli`, `figures/plots`, `figures/renderers`, `mission/lifecycle` |
| `results.py` | Result record of a mission and its file `mission_data.json`. | `common`, `common/io` | `evidence/projections`, `figures/plots`, `figures/publishing`, `figures/renderers`, `mission/lifecycle`, `mission/records`, +2 more |
