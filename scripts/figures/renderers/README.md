# `figures/renderers`

Plots and replay data of a recorded lifecycle, the part of the mission after the
approach.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `lifecycle.py` | Writes a saved lifecycle as `replay-data.json` for the browser and as a plot, `mission-lifecycle.png`. On request it also writes a GIF and, if the encoder succeeds, an MP4. | `common`, `common/io`, `evidence/records`, `imageio-ffmpeg`, `matplotlib`, `numpy`, +1 more | `cli`, `service/jobs` |
