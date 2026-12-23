# `service/jobs`

The mission job that the live service runs in its worker process.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `nonlinear.py` | Runs the nonlinear mission with eight chasers and the chosen live parameters, and sends its progress to the session. | `common`, `evidence`, `evidence/records`, `figures/renderers`, `mission`, `mission/lifecycle`, +4 more | `service` |
