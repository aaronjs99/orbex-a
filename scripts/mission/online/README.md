# `mission/online`

Independent online execution: clocks, worker planning and observation.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `clock.py` | Explicit process-comparable wall-clock domains for online receipts. | none | `execution`, `worker` |
| `execution.py` | Executor-owned finite feedback while a separate planning process runs. | `clock`, `common`, `control/fallback`, `observation` | none |
| `observation.py` | Bounded delayed sensing using the installed feedback proof only. | `common`, `control/fallback`, `estimation/navigation`, `mission/safety` | `execution` |
| `planning.py` | Detached finite-backup renewal with complete new nonlinear proofs. | `common`, `control/fallback`, `estimation/navigation`, `mission/safety`, `proofs` | none |
| `worker.py` | One bounded, spawned planning process; polling never waits for its work. | `clock`, `common` | none |
