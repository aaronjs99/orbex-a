# `estimation`

Turns sensor packets into bounds that the controller can use: boxes around the states,
and intervals for the orbit and drag parameters. A packet is one measurement with its
error bound and times. A hold is the interval in which a chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `adaptation/` | The controller's parameter intervals and how accepted packets and observed holds narrow them. | `common`, `estimation/membership`, `estimation/navigation`, `models/dynamics`, `numpy`, `python-flint` | `mission`, `mission/approach`, `mission/records` |
| `membership/` | Set membership: removes drag candidates that contradict observed holds, and computes a flight time up to which no estimator can guarantee to separate them. | `common`, `control`, `estimation/navigation`, `models/dynamics`, `proofs`, `python-flint` | `cli`, `estimation/adaptation`, `mission/execution` |
| `navigation/` | Simulated sensors, their delayed packets and the bounded navigation filter. | `common`, `control/fallback`, `models/dynamics`, `models/geometry`, `numpy`, `proofs`, +2 more | `cli`, `estimation/adaptation`, `estimation/membership`, `mission`, `mission/execution`, `mission/online`, +2 more |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
