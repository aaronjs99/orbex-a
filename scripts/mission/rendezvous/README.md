# `mission/rendezvous`

Rendezvous routes around the target.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `carrier.py` | A parallel carrier-centred transfer into rotating proximity references. | `numpy`, `routes` | `mission/approach/deployment` |
| `matching.py` | Chaser-to-patch matching policies and route-burden equity measures. | `numpy`, `scipy` | `routes` |
| `routes.py` | Component-aware attachment assignment and finite-bus reference routes. | `matching`, `models/geometry`, `numpy` | `carrier`, `mission/approach/deployment` |
