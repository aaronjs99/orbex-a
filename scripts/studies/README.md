# `studies`

Runs one arm (variant) of a declared study from a frozen copy of the source, and resumes
it after an interruption. It also indexes and compares the recorded runs. See
[the nonlinear mission guide](../../docs/nonlinear-mission.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `api.py` | Copies the source into the run folder and runs one arm from that copy, or resumes an interrupted arm from the copy in its run folder; a process serves one arm. | `common`, `evidence`, `execution`, `request` | `cli` |
| `batch.py` | Starts or resumes the open arms of a study, each in its own process, and stops retrying an arm that gets no further. | `catalog` | `cli` |
| `catalog.py` | Reads the manifests and results of recorded runs into one entry each: status, host, solver versions, update times, deadline misses and fallback coverage. | `common`, `evidence` | `batch`, `cli` |
| `coasts.py` | Certifies drag identification on the arcs between the disposal burns of a saved mission. | `estimation/membership`, `proofs`, `numpy` | `cli` |
| `execution.py` | Runs the approach of one arm and then the stages after it, saves snapshots in about 5% of the run time and one after the last update, and records a failure together with the approach flown so far. | `common`, `estimation/navigation`, `evidence`, `evidence/records`, `metrics`, `mission`, +8 more | `api` |
| `metrics.py` | Metrics of one arm: status, safety, tubes, effort, sensor gaps, fuel, the main numbers of detumbling and disposal, and every refusal, also when the arm failed. | `common`, `numpy` | `execution` |
| `passive.py` | Proves from the navigation states of a saved approach how long the fleet stays clear when all its engines stop, without or after a small last burn. | `common`, `control`, `mission`, `models/dynamics`, `numpy`, `proofs`, `solvers` | `cli` |
| `records.py` | Writes JSON records atomically, and publishes progress only after the proof archive is flushed to disk. | `evidence`, `numpy` | `execution` |
| `relevance.py` | Compares the drag uncertainty of a study with the bound that drives the tubes of a recorded approach. | `control/tubes`, `numpy` | `cli` |
| `request.py` | Inputs of one arm and the options that a case changes, checked before any numerical module is loaded. | `common` | `api`, `execution` |
| `table.py` | Puts the main numbers of several recorded runs side by side in one Markdown table. | none | `cli`, `figures/data` |
