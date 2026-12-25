# ORBEX-A installation

Use Python 3.10 or newer. `scripts/` is the `orbexa` package; `run.py` and
`serve.py` launch it from the checkout.

```bash
python -m pip install -e ".[all]"
```

- **Base install:** NumPy, SciPy, GEKKO, Matplotlib and PyYAML.
- **`certification`:** python-flint/Arb for the held-motion enclosures and zstandard for the proof archive and the snapshots. A mission run needs both. Without python-flint every certified step refuses.
- **`studio`:** the local theory renderer.
- **`video`:** a packaged local video encoder for `orbexa-figures mission --animate`.
- **`casadi`:** the solver backend that `config/envisat.yaml` and `config/stage.yaml` name. It solves the same program as GEKKO in less time ([comparison](docs/nonlinear-solver.md#backends)). Without this extra, set `solver.backend: gekko`.
- **`all`:** the four extras above.

## Run a mission arm

```bash
python run.py --case central --adaptation adaptive --bandwidth dynamic
```

The launcher supplies `config/envisat.yaml`, `config/spacecraft/envisat.json`
and `config/nonlinear-study.json`. The installed command is `orbexa-run-nonlinear`.
It has no default input files, so pass `--config`, `--spacecraft` and `--study`.

Each run writes its records to a new
`data/nonlinear/<case>/<adaptation>-<bandwidth>/<UTC run id>/` directory. The
`ORBEXA_DATA` and `ORBEXA_RESULTS` environment variables move the record and
result roots, and `--output-dir` chooses one run's directory.

`--steps` caps the number of executed updates. A capped or refused run returns a
nonzero status and keeps its recorded prefix; a cap never means completion.

## Live Studio

```bash
python serve.py
```

Open the printed Studio URL. Jobs go to `data/live-jobs/` and viewers to
`results/studio/`. If the default ports are taken, run
`python serve.py --ui-port 8893 --api-port 8894`. The installed command is
`orbexa-serve-studio`; pass it `--config` and `--spacecraft`.

## Figures

```bash
orbexa-figures mission data/nonlinear/central/adaptive-dynamic/<run id>
```

This writes plots for one recorded run to
`results/missions/central/adaptive-dynamic/<run id>/plots/`. When the run
recorded a successful attachment, the lifecycle plot and replay data go to
`lifecycle/` beside them, also if a later stage failed. `--animate` adds a GIF
and an MP4 there. The MP4 needs `ffmpeg` on the path or the `video` extra;
without both it is reported as skipped.

`orbexa-figures comparison NAME ARM...` renders a matched comparison of study
arms into `results/comparisons/NAME/`. It refuses arms whose sources,
declarations or grid do not match. `nonlinear-comparison-effects.json` holds the
tube bandwidth of every arm, the shares of measurement, thruster, held command and
model error in the bound that drives its tubes, and the largest position difference
between two arms that differ in one factor. It also gives the bandwidth at which the
tubes would be smallest. Figures are always regenerated from recorded data and never
committed.

## ROS 2

`package.xml` declares `ament_python`, so the package builds with colcon:

```bash
python3 -m pip install gekko casadi "python-flint>=0.8,<0.10" "zstandard==0.25.0"
colcon build --packages-select orbexa --symlink-install
source install/setup.bash
ros2 run orbexa orbexa-run-nonlinear --help
```

rosdep resolves NumPy, SciPy, Matplotlib and PyYAML. It has no key for GEKKO,
CasADi, python-flint or zstandard, and colcon installs without dependencies, so the
`pip` line above is required before building. Without GEKKO the solver cannot
load. Without CasADi a configuration that names it, such as `config/envisat.yaml`, is
refused. Without python-flint every certified step refuses. Without zstandard a run
cannot write its proof archive. Add `mistune` for the theory renderer and
`imageio-ffmpeg` for video.

All package metadata is in `setup.py`, because colcon's build directory does
not link `pyproject.toml`.
