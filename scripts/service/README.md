# `service`

Live simulation service for the Studio. It listens only on this computer (127.0.0.1) and
runs one job at a time in a worker process.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `jobs/` | The mission job that the worker process runs. | `common`, `evidence`, `evidence/records`, `figures/renderers`, `mission`, `mission/lifecycle`, +4 more | `service` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `contracts.py` | Protocol version, allowed browser origins, parameter limits and service settings. | `common` | `cli`, `http`, `session` |
| `http.py` | HTTP adapter on 127.0.0.1: GET `/health` and `/state`, POST `/run`, `/pause` and `/stop` with a JSON body of at most 16384 bytes. | `contracts`, `session` | `cli` |
| `process.py` | Runs the worker from the source that `snapshot.py` copied and, on cancel, stops it together with the solver processes it started. The worker also ends when the service ends (not on Windows). | `evidence`, `service/jobs` | `session` |
| `records.py` | Live mission records and the part of them that a client still lacks. | `evidence/projections` | `session` |
| `session.py` | Runs one job at a time, keeps every job folder and numbers each state change. A new job or a stop cancels the running one. | `contracts`, `evidence`, `process`, `records`, `snapshot` | `cli`, `http` |
| `snapshot.py` | Copies the package source and both input files into the job folder before the job starts. | `common`, `evidence` | `session` |
