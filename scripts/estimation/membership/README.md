# `estimation/membership`

Set membership keeps every parameter value that the observed motion cannot exclude. A
hold is the interval in which a chaser keeps one command. An arc is a stretch of flight.

The study option `membership_policy` selects the test. The default
`independent-holds-v1` uses `nonlinear.py`. `linked-affine-window-v1` uses `linked.py`,
and the study in `config/nonlinear-study.json` declares it. See
[drag identifiability](../../../docs/drag-identifiability.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `coast.py` | Certified drag range from satellite navigation on a coast, and the largest drag difference that a record can hide there. | `common`, `python-flint`, `numpy`, `scipy` | `studies` |
| `distinguishability.py` | Certified time span over which no estimator can guarantee to separate drag candidates. | `common`, `models/dynamics`, `python-flint` | `cli`, `nuisance` |
| `integral.py` | Bounds on drag and actuator parameters from three positions along an arc; no mission option selects it. | `common`, `models/dynamics` | none |
| `linked.py` | Candidate test over a window of holds with one fixed unknown actuator matrix and bias per chaser. | `common`, `control`, `estimation/navigation`, `models/dynamics`, `nonlinear`, `proofs` | `estimation/adaptation` |
| `nonlinear.py` | Candidate test over single holds; it removes a candidate only when predicted and observed boxes are proved disjoint. | `common`, `control`, `models/dynamics`, `proofs` | `estimation/adaptation`, `linked`, `mission/execution` |
| `nuisance.py` | The same time span when a thruster bias that may drift can hide the drag difference. | `common`, `distinguishability`, `models/dynamics` | `cli` |
