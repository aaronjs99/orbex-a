# `figures`

Makes figures, replay data and the Studio from recorded missions. No module here runs a
mission. Generated images belong in `results/`.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `data/` | Check, report and plots of the four arms of a 2-by-2 study, one figure for the cases of a sweep and one for the drift without engines. | `common`, `figures`, `figures/plots`, `matplotlib`, `numpy`, +2 more | `cli` |
| `plots/` | Static figures of one recorded mission. | `common`, `evidence/records`, `figures`, `matplotlib`, `models/dynamics`, `numpy` | `cli`, `figures/data` |
| `publishing/` | Exports the Mission Studio as a local folder of web pages and data. | `common`, `evidence/projections`, `evidence/records`, `mistune` | `cli` |
| `renderers/` | Plots, replay data and an optional animation of a recorded lifecycle. | `common`, `common/io`, `evidence/records`, `imageio-ffmpeg`, `matplotlib`, `numpy`, +1 more | `cli`, `service/jobs` |
| `studio/` | Browser front end of the Studio: pages, scripts, styles and local copies of Three.js and KaTeX. | `service` | `figures/publishing`, `setup.py` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `style.py` | Shared chaser colors and plot styles as plain values; it does not import Matplotlib. | none | `figures/data`, `figures/plots` |
