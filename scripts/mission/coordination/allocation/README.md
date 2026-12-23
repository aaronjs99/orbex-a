# `mission/coordination/allocation`

Optional demonstration in which agents share out goals.
`python -m orbexa.mission.coordination.allocation` runs it. No mission module uses it.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `policies/` | Greedy, Hungarian and auction assignment policies. | `common/geometry`, `mission/coordination/allocation`, `numpy`, `scipy` | `mission/coordination/allocation` |
| `__init__.py` | Marks the folder as a Python package and creates its `logger`. | none | `mission/coordination/allocation/policies` |
| `__main__.py` | Runs the demonstration: `python -m orbexa.mission.coordination.allocation`. | `demo` | none |
| `contracts.py` | Agent state and the interfaces of a network and a policy. | `numpy` | `demo`, `mission/coordination/allocation/policies`, `networks`, `system` |
| `demo.py` | Runs the greedy and auction policies on a fixed example of ten agents and plots both. | `contracts`, `matplotlib`, `mission/coordination/allocation/policies`, `networks`, `numpy`, `system` | `__main__` |
| `networks.py` | Communication networks: fixed neighbor lists, nearest neighbors and a radius. | `contracts`, `numpy` | `demo` |
| `system.py` | Builds agents and steps a policy over them. | `contracts`, `numpy` | `demo` |
