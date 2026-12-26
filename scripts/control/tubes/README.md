# `control/tubes`

The dynamic tube is a set around the nominal path that contains the true state while the
declared error bounds hold. Its width changes along the horizon and is part of the
optimization. A feedback that is added to the planned input keeps the true state in the
tube. It is called the ancillary feedback. A hold is the interval in which a chaser
keeps one command. See [the sensed tube guide](../../../docs/sensed-tube.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `model.py` | Tube growth over one step, the ancillary feedback and the stage values that seed the solver. | `numpy`, `sample_hold` | `mission/approach`, `mission/execution`, `mission/records`, `solvers/tube` |
| `sample_hold.py` | Bounds for feedback that is held between samples: the error in the tube, the input reserved for the feedback, and the extra disturbance that the hold and the measurement error cause. | `numpy` | `mission/approach`, `mission/records`, `model`, `sensed`, `solvers/tube` |
| `sensed.py` | Checks the first stage of a solved plan, the held command and the navigation box against the tube, encloses the tube widths at the end of a hold, and gives the smaller tube that a navigation box proves. | `common`, `control/fallback`, `models/dynamics`, `numpy`, `python-flint`, `sample_hold` | `mission/execution` |
| `steady.py` | Estimates the tube size at constant errors and gives the bandwidth that makes it smallest. It explains recorded tubes and is no safety bound. | `numpy` | `figures/data`, `studies` |
| `specification.py` | Validated tube data of one horizon and future contact-speed limits, as passed to the solver. | `common`, `control/terminal`, `models/dynamics`, `numpy` | `mission`, `mission/approach`, `solvers/tube` |
