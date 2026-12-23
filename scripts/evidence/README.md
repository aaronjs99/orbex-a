# `evidence`

Durable journals, native solver evidence, records and accounting.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `projections/` | Projections of recorded mission data into sample tables and Studio views. | `common/geometry`, `evidence/records`, `numpy` | `figures/publishing`, `mission/records`, `service` |
| `records/` | Mission records, results and proof archives. | `common`, `common/io`, `control/fallback`, `numpy`, `zstandard` | `evidence/projections`, `figures/plots`, `figures/publishing`, `figures/renderers`, `mission/approach/terminal`, `mission/lifecycle`, +4 more |
| `artifacts.py` | Atomic JSON records and flushed files and directories. | none | `native`, `service`, `service/jobs`, `snapshots`, `studies` |
| `journal.py` | Durable publication and acknowledged completed-hold retention. | none | `mission/execution` |
| `native.py` | Shared native solver transcript retention for isolated study and live jobs. | `artifacts`, `common`, `gekko`, `solvers`, `solvers/gekko` | `service/jobs`, `studies` |
| `snapshots.py` | Durable mission-state snapshots a later process can continue from. | `artifacts`, `common`, `zstandard` | `studies` |
| `source.py` | Freeze coherent study source, explicit inputs, and runtime identities. | `common` | `studies` |
