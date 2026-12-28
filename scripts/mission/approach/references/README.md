# `mission/approach/references`

Reference of a fleet that returns to its schedule.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `returning.py` | Leads a displaced fleet back to its reference within speed and acceleration limits: the distance fades to zero, or widely spread chasers fly straight to their places. | `mission/safety`, `numpy` | `mission/approach/deployment` |
