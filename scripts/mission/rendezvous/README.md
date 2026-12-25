# `mission/rendezvous`

Which chaser goes to which attachment patch of the target, and on which route. See
[deployment](../../../docs/deployment.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `carrier.py` | Transfer of the release cluster from the carrier position to the proximity references. | `numpy`, `routes` | `mission/approach/deployment` |
| `routes.py` | Matches chasers to patches and searches a route around all target components for a chaser of finite size, with room for the fallback tubes of standing chasers where possible; it does not check dynamics. | `models/geometry`, `numpy`, `scipy` | `carrier`, `mission/approach/deployment` |
