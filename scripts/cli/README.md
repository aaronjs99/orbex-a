# `cli`

Command-line programs. Each module except `__init__.py` is an installed command. From a
checkout, `run.py` starts `run_nonlinear.py` and `serve.py` starts `serve_studio.py`.

Python imports `__init__.py` before a command loads NumPy, so this file sets
`OPENBLAS_NUM_THREADS=1` unless the environment already defines it. The missions factor
matrices of a few rows, and several threads can slow such small work down. With four
threads on a busy four-core computer, one 12 by 12 matrix exponential took about 36 ms.
One thread needed 0.05 ms and returned the same bits. SciPy 1.18.1 computes this
exponential with its own copy of OpenBLAS (0.3.31.dev). A program that imports other
`orbexa` modules directly has to set the variable itself, before it loads NumPy or
SciPy.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Sets `OPENBLAS_NUM_THREADS=1` for every command unless the environment already defines it. | none | none |
| `figures.py` | `orbexa-figures`: renders the figures of one recorded run, compares the arms of a study, or draws the cases of a sweep side by side; it writes below `results/` by default. | `common`, `evidence/records`, `figures/data`, `figures/plots`, `figures/renderers`, +1 more | none |
| `identifiability.py` | `orbexa-identifiability`: computes, for each range to the target, the flight time up to which no estimator can guarantee to separate any two drag candidates of a study's prior (its declared drag intervals), with equal thruster inputs, with a drifting thruster bias and for a coast of the captured assembly; with a saved mission it also certifies the drag range that its coasts give and compares the drag uncertainty with what drives the tubes of its approach. It writes below `results/` by default. | `common`, `estimation/membership`, `estimation/navigation`, `mission`, `models/configuration`, `studies` | none |
| `passive_safety.py` | `orbexa-passive-safety`: takes all engines of a recorded mission to stop at chosen updates and proves in which time windows no two spacecraft can touch, with `--last-burn` also after small last burns; it writes a record and a figure below `results/passive-safety/` by default. | `common`, `figures/data`, `mission/lifecycle`, `studies` | none |
| `results.py` | `orbexa-results`: indexes the runs below `data/` in `results/index.jsonl`, shows the outcome, host and deadline misses of one run, prints several runs side by side, and deletes named runs. | `common`, `studies` | none |
| `run_batch.py` | `orbexa-run-batch`: runs every selected arm of a study, several at a time, and continues the interrupted ones when it is started again; it writes below `data/nonlinear/<study id>/` by default. | `common`, `studies` | none |
| `run_nonlinear.py` | `orbexa-run-nonlinear`: runs one declared arm (variant) of a 2-by-2 study, or resumes an interrupted one; it writes below `data/nonlinear/` by default. | `common`, `studies` | `run.py` |
| `serve_studio.py` | `orbexa-serve-studio`: serves the Studio at `http://127.0.0.1:8881/studio/` and the live API on port 8882 by default; its missions write below `data/live-jobs/` by default. | `common`, `figures/publishing`, `service` | `serve.py` |
