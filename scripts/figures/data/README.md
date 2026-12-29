# `figures/data`

Compares the arms of a declared study: adaptive or frozen parameters with a dynamic or
fixed tube bandwidth. Also draws the cases of a sweep side by side and the drift of a fleet
whose engines stop.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `cases.py` | One dot per run for the smallest distances, the largest tube, the fuel and the pad load, each beside its limit if it has one. A run that did not complete has an open dot. | `figures`, `figures/plots`, `matplotlib`, `studies/table` | `cli` |
| `comparison.py` | Checks that every case and arm comes from the same source and declared inputs, and writes a report of every mismatch. It draws no plot if one is found. Otherwise it plots all recorded outcomes, failures included. | `common`, `effects`, `figures`, `figures/plots`, `matplotlib`, `numpy` | `cli` |
| `drift.py` | Draws for each stop of the engines the times in which contact between two spacecraft is not excluded, and the largest last burn that ends them. | `figures`, `figures/plots`, `matplotlib`, `numpy`, `proofs` | `cli` |
| `effects.py` | Measures how much each factor changes the flown approach: the bandwidth of every arm, and the largest position difference between two arms that differ in one factor. It also splits the bound that drives the tubes into its sources and finds the bandwidth at which the tubes would be smallest. | `control/tubes`, `numpy` | `comparison` |
