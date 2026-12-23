# `mission/approach/terminal`

Runs a certified terminal stage after a saved approach, and checks its record before its
endpoint is used. A hold is a short interval in which every chaser keeps one command.
The stage is optional: no command starts it, and the sensed nonlinear mission does not
use it. In this version the check refuses every recorded approach, because no module
writes the endpoint boxes that it needs. See
[terminal handoff](../../../../docs/terminal-handoff.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `execution.py` | Runs a certified terminal stage offline from the real approach endpoint and proves each hold before it is applied. | `common`, `control/terminal`, `models/geometry`, `numpy`, `proofs`, `scipy` | `handoff` |
| `handoff.py` | Checks the saved approach and terminal records together before their endpoint is used. | `common`, `control/terminal`, `evidence/records`, `execution`, `mission/contact`, `models/geometry`, +3 more | `mission/contact`, `mission/lifecycle` |
