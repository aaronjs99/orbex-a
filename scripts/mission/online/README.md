# `mission/online`

Optional online execution; the mission runner does not use it. The fleet flies its
installed fallback plan, which is already proved, while a separate process prepares a
longer one. The longer plan takes over only if it is ready in time and passes its
checks. A hold is the interval in which every chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `clock.py` | Names the two wall clocks that processes may compare and reads them in nanoseconds. | none | `execution`, `worker` |
| `execution.py` | Applies proved feedback holds on a wall-clock schedule while a separate process plans. | `clock`, `common`, `control/fallback`, `observation` | none |
| `observation.py` | Keeps state boxes between delayed packets using only the installed proof. | `common`, `control/fallback`, `estimation/navigation`, `mission/safety` | `execution` |
| `planning.py` | Lengthens the time that the chasers stay at their refuges at the end of the installed fallback, with new proofs; it runs in the separate process. | `common`, `control/fallback`, `estimation/navigation`, `mission/safety`, `proofs` | none |
| `worker.py` | One planning process at a time; asking for its result never waits. | `clock`, `common` | none |
