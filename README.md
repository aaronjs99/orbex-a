# ORBEX-A

## Overview

Adaptive dynamic tube model predictive control (MPC) for a configurable fleet of
chasers that captures an uncontrolled, tumbling spacecraft. The chasers start as
one compact cluster. The default study releases eight of them 300 m from the
target. The mission sequence is approach, finite attachment, assembly detumbling
and orbital lowering to a descending 120 km interface. The default target uses
Envisat bus, solar-wing and appendage geometry. Other solid-component targets,
patch layouts and vehicle designs enter through
[explicit mission configuration](docs/configuration.md).

**Start with [mission readiness](docs/mission-readiness.md).** It says what works,
what the recorded evidence shows and what it does not show. Complete simulated
missions are recorded for the central study case and for two other spacecraft.
Three of them kept every command and every flown plan of the approach in time: the central
case if each spacecraft has a computer like the one used, the two others with one such
computer for the whole fleet. One of the two others, a small satellite, was also flown in
22 random missions in which every property changed at once, and all of them completed. All
of this is simulation; no flight hardware was used.

[Nonlinear mission theory](docs/nonlinear-mission.md) connects the equations and
assumptions. The commanded reference orbit frame has a fixed clock; it is not
the perturbed local-vertical, local-horizontal (LVLH) frame of the target. The
optimizer uses Carter–Humi dynamics as its nominal surrogate. Separate bounds on
the nonlinear residual and on the physical motion connect that surrogate to the
declared truth model. The uncertainty tube around each chaser's center of mass
(COM) stays outside the target's hull. A finite carried mechanism closes the
remaining gap after the whole terminal tube meets the position and
physical-speed gates.

## Responsibilities

| Component | Implementation | Package |
| --- | --- | --- |
| Physical translation | Cartesian central gravity, inclined J2 and co-rotating vector quadratic drag | `models` |
| Target rotation | Quaternion/Euler rigid-body dynamics with gravity-gradient torque | `models` |
| Validated enclosures | Arb Picard flows, held-input proofs, rotation and attitude bounds | `proofs` |
| ADTMPC | Nominal motion in IPOPT (through GEKKO or CasADi), dynamic tube and feedback bandwidth; sensing-aware held-input reserve | `control`, `solvers` |
| Navigation | Bounded range/bearing, pose/rate and own-GNSS products with bias, acquisition time, latency and dropout | `estimation` |
| Adaptation | Initial osculating eccentricity inference and nonlinear set-membership parameter exclusion | `estimation` |
| Drag identifiability | Certified bound on when no estimator can separate drag candidates from an arc, and a certificate of when a coast identifies drag (`orbexa-identifiability`) | `estimation`, `cli` |
| Drift without engines | Certified time windows in which no two spacecraft can touch when all engines stop, and small last burns that keep them clear (`orbexa-passive-safety`) | `proofs`, `control`, `studies` |
| Sensor visibility | Target-occlusion and field-of-view gating of range/bearing samples, with outage records | `estimation` |
| Fleet equity | Equal-burden release layout and effort and fuel-sharing measures | `mission`, `common` |
| Motion admission | Independent interval flows, every spacecraft component and peer, finite backup and fuel reservation | `control`, `mission` |
| Attachment | Finite positioners, compliant pad contact, friction, finite bonds and settling/load gates | `mission` |
| Post-contact flight | Actual assembled mass/inertia, external thrusters, propellant and environmental dynamics | `mission` |
| Records | Durable journals, proof archives, snapshots and result records | `evidence` |
| Studies | Matched adaptive/frozen by dynamic/fixed arms | `studies` |
| Figures and Studio | Plots, replay and browser Studio from recorded data | `figures`, `service` |

Source lives in `scripts/`, installed as the `orbexa` package. Each package imports
only from itself and from the packages before it in this order: `common`, `models`,
`proofs`, `control`, `estimation`, `solvers`, `evidence`, `mission`, `studies`,
`figures`, `service`, `cli`. See the [architecture map](docs/architecture.md).

## Requirements

- Python 3.10 or later.
- NumPy, SciPy, GEKKO (with IPOPT), Matplotlib and PyYAML.
- `certification` extra: python-flint (Arb) and zstandard. A mission run needs both. Without python-flint every certified step refuses; without zstandard the proof archive cannot be written.
- `casadi` extra: CasADi, through which `config/envisat.yaml` and `config/stage.yaml` solve the planning problem. A configuration can name GEKKO instead with `solver.backend`.
- `studio` extra: the theory renderer. `video` extra: a local video encoder. `all` installs the four extras.
- ROS 2 is optional. `package.xml` makes the package an `ament_python` package.

## Installation

```bash
python -m pip install -e ".[all]"
```

[INSTALL.md](INSTALL.md) covers the extras, the colcon build and the packages
rosdep cannot provide.

## Usage

```bash
python run.py --case central --adaptation adaptive --bandwidth dynamic
```

The launcher supplies `config/envisat.yaml`, `config/spacecraft/envisat.json`
and `config/nonlinear-study.json`; override them explicitly when needed. The
installed command is `orbexa-run-nonlinear`. It has no default input files, so
pass `--config`, `--spacecraft` and `--study`. `python -S run.py --help` needs
no scientific packages. Each invocation runs one declared case and arm. A matched
study runs all four arms, adaptive or frozen adaptation crossed with dynamic or
fixed bandwidth, for each case.

Each run writes its records to a new
`data/nonlinear/<case>/<adaptation>-<bandwidth>/<UTC run id>/` directory. Rendered
output goes to `results/`. Both folders are gitignored. `ORBEXA_DATA` and
`ORBEXA_RESULTS` move the roots, and `--output-dir` chooses one run's directory.
`--steps` caps the number of executed updates. A capped or refused run returns a
nonzero status and keeps its recorded prefix; a cap never means completion.

A run saves its mission state in `snapshots/` as it goes and after its last update.
Saving takes about 5% of the run time. If its process or machine stops, another process
can continue it:

```bash
python run.py --resume data/nonlinear/central/adaptive-dynamic/<run id>
```

The resumed run uses its own frozen source and inputs. It drops what was recorded
after the last snapshot, computes it again and adds an entry to
`resumptions.json`. After the capture, it takes the recorded results of the finished steps
and continues with the next one. It refuses a finished run, a run that another process is
still writing, and different Python, package or solver versions. Snapshots are
pickled, so resume only directories your own machine wrote. A full disk or missing
memory also stops a run without a result once it has a snapshot, so it can be
resumed when there is room. Before the first snapshot, such a failure is the
run's result.

To run many arms, use the installed command `orbexa-run-batch`. It takes the arms of a
study in their declared order and keeps `--jobs` of them running:

```bash
orbexa-run-batch --config config/envisat.yaml --spacecraft config/spacecraft/envisat.json --study config/heldout-study.json --jobs 2
```

Every arm writes to `data/nonlinear/<study id>/<case>/<adaptation>-<bandwidth>/`, with
its printed output in the `.log` file beside it. Start the same command again after an
interruption: it leaves every arm with a result alone, resumes the interrupted ones and
starts the rest. An arm that was stopped before it saved its first state starts again; its
old directory gets a name that ends with `.incomplete-1`. `--cases` and `--arms` select a
part of the study, for example to share it between computers. New arms use the source of the checkout, so do not change the
checkout before all arms have started. An Envisat mission needs up to about 4.5 GB of
memory near its end.

Before motion, each new run copies its Python source to `runtime/` and its three
input files to `inputs/`, and records their hashes in `source-manifest.json`. It
also writes the resolved study declaration to `study-manifest.json`. A resumed run
checks the copies against those hashes. The run streams a complete admission
witness before each applied hold, then records completion or an assumption
violation. Its directory also holds `nonlinear-certificates.jsonl.zst` with those
witnesses, `approach/`, `completion/`, `study-metrics.json` and
`run-result.json`. A run is finished when `run-result.json` exists.

```bash
orbexa-figures mission data/nonlinear/central/adaptive-dynamic/<run id>
orbexa-identifiability --config config/envisat.yaml --study config/nonlinear-study.json --spacecraft config/spacecraft/envisat.json
orbexa-passive-safety data/nonlinear/central/adaptive-dynamic/<run id>
orbexa-results list
orbexa-results show data/nonlinear/central/adaptive-dynamic/<run id>
orbexa-results table <run> <another run>
python serve.py
```

`orbexa-figures` renders a run's plots into `results/`. Its `comparison` subcommand draws
a matched comparison of study arms, and `cases` puts the main numbers of several runs
beside their limits. `orbexa-identifiability` writes the drag
distinguishability bound for a study to `results/identifiability/`, with the
method in [drag identifiability](docs/drag-identifiability.md). `orbexa-passive-safety`
proves for a recorded run how long the fleet stays clear if all its engines stop, and writes
to `results/passive-safety/` ([method](docs/passive-safety.md)). With `--last-burn` it also
finds a small last burn that keeps the fleet clear. `orbexa-results list`
indexes every study run below `data/` in `results/index.jsonl`. Runs started in the Studio
are in `data/live-jobs/`; they are not listed and are deleted by hand. `show` prints one run with its
host, solver versions and deadline misses. `table` prints the main numbers of several runs
side by side, for example the cases of a sweep. `clean --yes` deletes the runs that you
name and refuses a run that is still being written.

`python serve.py` starts the local Studio at `http://127.0.0.1:8881/studio/`. Its
start distance, chaser spacing and target spin set the next run. Run starts a fresh
native solver run through a loopback API. Pause waits for the running step and Resume
goes on. Stop ends the solver at once and keeps the files of the run. The browser is a
viewer; it does not run the solver. The solver also ends when the service ends.

## Validation

This repository keeps no test or validation infrastructure. Evidence is the
recorded output of real runs, each bound to its source and input hashes:

- every run's manifests, certificate journal and metrics under `data/`;
- the matched study comparison, which refuses unmatched sources, declarations or
  grids, and reports failed and capped arms;
- [mission readiness](docs/mission-readiness.md), which separates what is
  verified, what is only a component check, and what is closed by a limit
  instead of a demonstration;
- the drag identifiability bound, which is computed from the declared plant and
  sensor supports, not simulated, and states its own limits.

The [obligation ledger](docs/mission-readiness.md#obligation-ledger) gives the status
and the evidence of every obligation. Hardware qualification, flexible appendages,
atmospheric demise and regulatory approval are outside this simulation. The
[research review](docs/research-review.md) compares the primary literature.

## File Structure

| File | Relevance | Dependencies | Used by |
| --- | --- | --- | --- |
| `scripts/` | The `orbexa` package: layered models, proofs, control, mission stages, evidence, studies, figures, service and command lines. | `numpy`, `scipy`, `gekko`, `matplotlib`, `pyyaml`, `python-flint`, `zstandard` | `run.py`, `serve.py`, installed commands |
| `config/` | Scenario inputs: orbit and controller YAML, target geometry and the study declaration. | none | `run.py`, `serve.py` |
| `docs/` | Guides for the models, proofs and stages, and the design record. | none | readers, `serve.py` |
| `run.py` | Checkout launcher for one study arm. | `scripts/cli/run_nonlinear.py`, `config/` | users |
| `serve.py` | Checkout launcher for the local Studio service. | `scripts/cli/serve_studio.py`, `config/` | users |
| `setup.py` | Package metadata, the `scripts/` to `orbexa` mapping and the ament data files. | `setuptools`, `scripts/__init__.py` (version), `README.md`, `package.xml`, `resource/` | `pip`, `colcon` |
| `setup.cfg` | Console-script install directory for ROS 2. | none | `colcon` |
| `pyproject.toml` | Build system and `ruff` settings. | `setuptools` | `pip`, `ruff` |
| `package.xml`, `resource/` | ROS 2 `ament_python` package manifest and resource marker. | none | `colcon`, `setup.py` |
| `INSTALL.md` | Installation, extras, ROS 2 build and figure commands. | none | readers |
| `AGENTS.md` | Standing rules for code, documentation and workflow. | none | maintainers |
| `CLAUDE.md` | General rules for app screens and code. Loads `AGENTS.md`, which wins where they differ. | `AGENTS.md` | maintainers |
| `CITATION.cff` | Machine-readable citation: the software (version 3.0.0) and the IEEE Aerospace Conference paper. | none | readers |
| `LICENSE`, `THIRD_PARTY_NOTICES.md` | Project license and the notice for adapted third-party ideas. | none | readers |

## License

GPL-2.0-only. See `LICENSE`.

### Citation

```bibtex
@inproceedings{johnsabu2025orbexa,
  title={Capturing Tumbling Objects in Orbit with Adaptive Tube Model Predictive Control},
  author={Aaron John Sabu and Brett T. Lopez},
  booktitle={IEEE Aerospace Conference},
  year={2025},
  doi={10.1109/AERO63441.2025.11068695}
}
```

[`CITATION.cff`](CITATION.cff) holds the same paper and the software version in
machine-readable form.
