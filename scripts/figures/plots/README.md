# `figures/plots`

Static figures of one recorded mission, written as PNG files. A hold is the interval in
which every chaser keeps one command.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `canvas.py` | Matplotlib figures that need no display and leave the global backend unchanged. | `matplotlib` | `figures/data`, `nonlinear` |
| `nonlinear.py` | Plots navigation error, the navigation error that the plans allowed for, tubes, parameter intervals, the timeline of the holds (the source of each command and the computing time of each update), the time to spare of the commands and of plans made ahead, and contact of one run; a figure without complete records is skipped and named in the manifest. | `canvas`, `common`, `evidence/records`, `figures`, `matplotlib`, `models/dynamics`, +1 more | `cli`, `figures/data` |
