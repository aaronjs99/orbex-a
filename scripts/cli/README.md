# `cli`

Command-line entrypoints for ORBEX-A.

Python imports `__init__.py` before an entrypoint loads NumPy, so this file sets
`OPENBLAS_NUM_THREADS=1` unless the environment already defines it. The missions factor
matrices of a few rows. In OpenBLAS 0.3.34 with four threads on a busy four-core
computer, one 12 by 12 matrix exponential took about 36 ms. One thread needed 0.05 ms and
returned the same bits. A program that imports `orbexa` directly has to set the variable
itself.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Set the number of linear-algebra threads for every entrypoint. | none | none |
| `figures.py` | command line that renders figures from recorded runs into results/. | `common`, `figures/data`, `figures/plots`, `figures/renderers` | none |
| `identifiability.py` | command line that bounds drag identifiability for a study. | `common`, `estimation/membership`, `estimation/navigation`, `evidence`, `mission`, `models/configuration` | none |
| `run_nonlinear.py` | Run or resume one explicit arm of a sensed nonlinear 2-by-2 study. | `common`, `studies` | none |
| `serve_studio.py` | Serve the local Studio at127.0.0.1:8881/studio/ and real API at127.0.0.1:8882. | `common`, `figures/publishing`, `service` | none |
