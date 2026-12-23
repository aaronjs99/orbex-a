# `figures/publishing`

Exports the Mission Studio: a folder of web pages that replays a recorded mission. The
pages, scripts and libraries are all in the export, so a replay needs no internet
connection. A theory page can still load a figure from the project site when its guide
links one there.

The pages read their data with `fetch`, so open them through a web server on this
computer, as `cli/serve_studio.py` does, and not as files. That command exports an empty
Studio for live runs. To export recorded runs, pass one `StudioEntry` per run to
`MissionStudio.export`; the page shows the first entry.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `studio.py` | Checks that each saved record equals the result it is exported with, copies `figures/studio`, and writes the mission data, the catalog and the theory pages. | `common`, `evidence/projections`, `evidence/records`, `mistune` | `cli` |
