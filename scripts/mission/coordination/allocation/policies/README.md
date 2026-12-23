# `mission/coordination/allocation/policies`

Assignment policies for the agents. The caller chooses which agent takes the next step.
The demonstration runs the greedy and the auction policy; no module uses
`hungarian.py`.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `auction.py` | Distributed auction that updates one agent per step, in the order the caller chooses. | `mission/coordination/allocation`, `numpy` | `mission/coordination/allocation` |
| `greedy.py` | Swaps goals between neighbors when the swap shortens the paths. | `common/geometry`, `mission/coordination/allocation` | `mission/coordination/allocation` |
| `hungarian.py` | Reassigns the goals of an agent and its neighbors to minimize the total distance (Hungarian method). | `mission/coordination/allocation`, `numpy`, `scipy` | none |
