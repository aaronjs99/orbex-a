# `evidence`

Records of a run that stay on disk when its process stops: hold proofs, solver
transcripts, snapshots, source copies and results. A later process can resume a run from
them, and figures are made from them. A hold in the table is the interval in which every
chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `projections/` | Views of a recorded mission: aligned samples and the data of the Studio. | `common/geometry`, `evidence/records`, `numpy` | `figures/publishing`, `mission/records`, `service` |
| `records/` | Mission result record and the compressed archive of hold proofs. | `common`, `common/io`, `control/fallback`, `numpy`, `zstandard` | `evidence/projections`, `figures/plots`, `figures/publishing`, `figures/renderers`, `mission/lifecycle`, `mission/lifecycle/nonlinear`, +3 more |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `artifacts.py` | Writes JSON records atomically and flushes files and folders to disk. | none | `native`, `service`, `service/jobs`, `snapshots`, `studies` |
| `computations.py` | Keeps the result of every step after the capture, so that a resumed run does not compute it again. A record is a pickle, which can run code when it loads, so continue only runs that your own machine wrote. | `common`, `numpy`, `zstandard` | `studies` |
| `journal.py` | Sends each hold event to the archive before the run counts the hold as completed, and keeps the records of completed holds. | none | `mission/execution` |
| `native.py` | Keeps the working folder of every GEKKO tube solve and logs its outcome and file hashes in `native-attempts.jsonl`. | `artifacts`, `common`, `gekko`, `solvers`, `solvers/gekko` | `service/jobs`, `studies` |
| `snapshots.py` | Saves the mission state so that a later process can continue the run; it keeps the newest two by default. A snapshot is a pickle, which can run code when it loads, so continue only runs that your own machine wrote. | `artifacts`, `common`, `zstandard` | `studies` |
| `source.py` | Copies the package source and the inputs into the run folder, records versions and hashes, and lets one process write a run folder at a time. | `common` | `studies` |
