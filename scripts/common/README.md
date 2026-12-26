# `common`

Helpers that the other layers share: paths, exact intervals, serialization, file access
and vector algebra. This is the lowest layer: it imports no other layer of `orbexa`.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `geometry/` | Point distance, skew-symmetric matrix and Tait-Bryan rotation matrix. | `numpy` | `evidence/projections`, `mission/coordination/allocation/policies`, `models/dynamics`, `models/geometry`, `models/targets`, `solvers` |
| `io/` | Reads YAML configuration files, and reads and writes JSON data files. | `common`, `numpy`, `pyyaml` | `evidence/records`, `figures/renderers`, `mission/lifecycle`, `models/configuration` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `computation.py` | How a stage calls its expensive pure computations; the default calls them directly and keeps nothing. | none | `mission/attached`, `mission/attached/disposal`, `mission/lifecycle`, `mission/lifecycle/configuration`, `mission/lifecycle/nonlinear` |
| `contracts.py` | MPC problem and solver result records that every backend shares, and the mission result schema name. | `numpy` | `control/mpc`, `evidence/records`, `mission`, `mission/approach`, `solvers` |
| `equity.py` | Measures how evenly a burden is shared among agents: total, largest share, spread and Jain index (1 when all shares are equal). | `numpy` | `studies` |
| `host.py` | Tells a failure of the computer from an outcome of the mission. | none | `mission`, `studies` |
| `immutability.py` | Base class for objects whose attributes are assigned once. | none | `control/fallback`, `mission/safety` |
| `intervals.py` | Exact rational interval boxes and outward-rounded Arb ball arithmetic. | `serialization` | `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, `estimation/membership`, +18 more |
| `layout.py` | Paths of the checkout, the package and generated outputs, from the standard library only; `ORBEXA_DATA` and `ORBEXA_RESULTS` move the outputs. | none | `cli`, `common/io`, `figures/publishing`, `mission/attached`, `mission/contact`, `mission/contact/lock`, +8 more |
| `metering.py` | A meter that measures nothing. A mission replaces it to learn which computing time only one spacecraft needs. | none | `control/fallback`, `estimation/navigation` |
| `pickling.py` | Pickles trusted project records; an object that belongs to one process is stored only as a name. | none | `evidence` |
| `serialization.py` | Canonical JSON text and SHA-256 digests of records and files. | `numpy` | `cli`, `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/membership`, +27 more |
| `solver_options.py` | Checks of backend options that need no optimization library: target geometry mode and GEKKO memory. | none | `models/configuration`, `solvers`, `solvers/tube` |
