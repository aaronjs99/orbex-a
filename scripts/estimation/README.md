# `estimation`

Sensing, bounded navigation, membership and parameter adaptation.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `adaptation/` | estimation.adaptation package. | `common`, `estimation/membership`, `estimation/navigation`, `models/dynamics`, `numpy`, `python-flint` | `mission`, `mission/approach`, `mission/records` |
| `membership/` | estimation.membership package. | `common`, `control`, `estimation/navigation`, `models/dynamics`, `proofs`, `python-flint` | `cli`, `estimation/adaptation`, `mission/execution` |
| `navigation/` | Sensor sampling, delivered packets and bounded navigation filtering. | `common`, `control/fallback`, `models/dynamics`, `models/geometry`, `numpy`, `proofs`, +2 more | `cli`, `estimation/adaptation`, `estimation/membership`, `mission`, `mission/execution`, `mission/online`, +2 more |
