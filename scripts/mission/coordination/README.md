# `mission/coordination`

A demonstration of how tasks can be shared between agents. No mission module uses it. The
mission itself matches chasers to attachment patches in
[`mission/rendezvous`](../rendezvous/README.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `allocation/` | Optional task-allocation demonstration: contracts, networks and policies; no mission module uses it. | `common/geometry`, `matplotlib`, `numpy`, `scipy` | none |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
