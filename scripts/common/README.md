# `common`

Shared paths, exact intervals, serialization, IO and geometry helpers.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `geometry/` | Shared distance, skew-matrix and rotation-matrix helpers. | `numpy` | `evidence/projections`, `mission/coordination/allocation/policies`, `models/dynamics`, `models/geometry`, `models/targets`, `solvers` |
| `io/` | Explicit configuration and data file IO. | `common`, `numpy`, `pyyaml` | `evidence/records`, `figures/renderers`, `mission/lifecycle`, `models/configuration` |
| `contracts.py` | Backend-neutral optimization records and the mission result schema name. | `numpy` | `control/mpc`, `evidence/records`, `mission`, `mission/approach`, `solvers`, `solvers/gekko` |
| `encoding.py` | Exact-record encoding of rationals, records and containers for certificate dictionaries. | none | `control/terminal`, `mission/approach/terminal` |
| `equity.py` | Measures of how evenly a burden is shared among agents. | `numpy` | `studies` |
| `host.py` | Tell a failure of the computer from an outcome of the mission. | none | `mission`, `studies` |
| `immutability.py` | Objects whose attributes are written once. | none | `control/fallback`, `mission/safety` |
| `intervals.py` | exact rational interval boxes and Arb ball arithmetic shared by every layer. | `serialization` | `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, `estimation/membership`, +20 more |
| `layout.py` | dependency-free paths for the checkout, package and generated outputs. | none | `cli`, `common/io`, `figures/publishing`, `mission/attached`, `mission/contact`, `mission/contact/lock`, +8 more |
| `pickling.py` | Pickling of trusted project records with named process-bound objects. | none | `evidence`, `mission/online` |
| `serialization.py` | Canonical JSON text and SHA-256 digests of records and files. | `numpy` | `cli`, `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/membership`, +29 more |
| `solver_options.py` | Backend option contracts that do not import an optimization runtime. | none | `models/configuration`, `solvers/gekko` |
