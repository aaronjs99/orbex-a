# `figures/data`

Compares the arms of a declared study: adaptive or frozen parameters with a dynamic or
fixed tube bandwidth.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `comparison.py` | Checks that every case and arm comes from the same source and declared inputs, and writes a report of every mismatch. It draws no plot if one is found. Otherwise it plots all recorded outcomes, failures included. | `common`, `figures`, `figures/plots`, `matplotlib`, `numpy` | `cli` |
