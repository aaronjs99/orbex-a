# `figures`

Figures, renderers and Studio export from recorded mission data.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `data/` | Projections of recorded data for figures and the Studio. | `common`, `figures`, `figures/plots`, `matplotlib`, `numpy` | `cli` |
| `plots/` | Static mission figures. | `common`, `evidence/records`, `figures`, `matplotlib`, `models/dynamics`, `numpy` | `cli`, `figures/data` |
| `publishing/` | Studio export and publishing. | `common`, `evidence/projections`, `evidence/records`, `mistune` | `cli` |
| `renderers/` | Lifecycle and replay renderers. | `common`, `common/io`, `evidence/records`, `imageio-ffmpeg`, `matplotlib`, `numpy`, +1 more | `cli`, `service/jobs` |
| `studio/` | Browser front end of the Studio: pages, scripts, styles and vendored Three.js and KaTeX. | `service` | `figures/publishing`, `setup.py` |
| `style.py` | Lightweight, consistent identity and plot styles; no Matplotlib setup. | none | `figures/data`, `figures/plots` |
