# `models/geometry`

Target shape, attachment patches and the mounting frame. Distances computed here are
plain numerical values. They select candidates and measure margins; they are not proofs
of clearance.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `composite.py` | Spacecraft as a union of boxes with uncertainty, and candidate attachment patches on surfaces without a docking fixture; it says nothing about their strength. | `common`, `numpy` | `estimation/navigation`, `mission/contact`, `mission/lifecycle/configuration`, `mission/rendezvous`, `mission/safety`, `models/targets`, +1 more |
| `mounting.py` | Frame that points a chaser's +x axis along the outward normal of a surface; attitude replay and capture share it. | `models/dynamics`, `numpy` | `mission/approach/physical`, `mission/contact` |
