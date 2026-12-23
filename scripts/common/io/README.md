# `common/io`

Reads configuration files, and reads and writes data files.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `configuration.py` | Loads a YAML configuration file; without a path it reads the checkout's `config/envisat.yaml`. | `common`, `pyyaml` | `models/configuration` |
| `data.py` | Saves a JSON file atomically (a reader finds the old file or the new one, never a part), loads it, and turns NumPy arrays and numbers into plain Python lists and numbers. | `numpy` | `evidence/records`, `figures/renderers`, `mission/lifecycle` |
