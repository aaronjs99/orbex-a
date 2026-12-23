# scripts (the `orbexa` package)

This folder is the `orbexa` Python package. It simulates a mission in which several
chaser spacecraft approach, capture and dispose of a tumbling target. Adaptive
dynamic-tube model predictive control (MPC) steers the chasers during the approach.

The layers are, from lowest to highest: `common`, `models`, `proofs`, `control`,
`estimation`, `solvers`, `evidence`, `mission`, `studies`, `figures`, `service`, `cli`.
A module imports only from its own layer or from a lower one. The design is in
[the restructure spec](../docs/superpowers/specs/2026-11-24-restructure-design.md).
[The architecture guide](../docs/architecture.md) describes how the parts work together.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `cli/` | Command-line programs: run or resume one arm (variant) of a study, serve the Studio (the browser viewer), render figures and bound drag identifiability. | `common`, `estimation/membership`, `estimation/navigation`, `figures/data`, `figures/plots`, `figures/publishing`, +5 more | none |
| `common/` | Helpers that the other layers share: paths, exact intervals, serialization, file access and vector algebra. | `numpy`, `pyyaml` | `cli`, `control`, `control/fallback`, `control/mpc`, `control/terminal`, `control/tubes`, +37 more |
| `control/` | Dynamic tubes, the MPC problem, the fallback plan of the fleet, terminal bounds and bounds on the applied input. | `common`, `models/dynamics`, `numpy`, `proofs`, `python-flint`, `scipy` | `estimation/membership`, `estimation/navigation`, `evidence/records`, `mission`, `mission/approach`, `mission/approach/deployment`, +9 more |
| `estimation/` | Simulated sensors, bounded navigation, set membership and parameter adaptation. | `common`, `control`, `control/fallback`, `models/dynamics`, `models/geometry`, `numpy`, +3 more | `cli`, `mission`, `mission/approach`, `mission/execution`, `mission/records`, `mission/safety`, +1 more |
| `evidence/` | Records of a run that stay on disk when its process stops: the archive of executed commands with their proofs, solver transcripts, snapshots, source copies and results. | `common`, `common/geometry`, `common/io`, `control/fallback`, `gekko`, `numpy`, +3 more | `figures/plots`, `figures/publishing`, `figures/renderers`, `mission/approach/terminal`, `mission/execution`, `mission/lifecycle`, +5 more |
| `figures/` | Figures, lifecycle plots and the Studio export, made from recorded mission data. | `common`, `common/io`, `evidence/projections`, `evidence/records`, `imageio-ffmpeg`, `matplotlib`, +4 more | `cli`, `service/jobs` |
| `mission/` | Mission stages and the runner: approach, contact, attached flight and lifecycle. | `common`, `common/geometry`, `common/io`, `control`, `control/fallback`, `control/mpc`, +19 more | `cli`, `service/jobs`, `studies` |
| `models/` | Physical models: clocks and frames, dynamics, geometry, targets and configuration. | `common`, `common/geometry`, `common/io`, `numpy`, `python-flint`, `scipy` | `cli`, `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, +27 more |
| `proofs/` | Proofs with outward-rounded interval arithmetic: motion over a held command, target attitude and clearance between bodies. | `common`, `models/dynamics`, `models/geometry`, `numpy`, `python-flint`, `scipy` | `control/fallback`, `control/terminal`, `estimation/membership`, `estimation/navigation`, `mission`, `mission/approach/terminal`, +10 more |
| `service/` | Live simulation service for the Studio, reachable only from this computer. | `common`, `evidence`, `evidence/projections`, `evidence/records`, `figures/renderers`, `mission`, +5 more | `cli` |
| `solvers/` | Solver backends for the MPC problem: GEKKO with IPOPT, SciPy and optional CasADi. | `casadi`, `common`, `common/geometry`, `control/mpc`, `control/terminal`, `control/tubes`, +5 more | `evidence`, `mission/approach` |
| `studies/` | Runs one arm of a declared study from a copy of the source: progress records, resume and metrics. | `common`, `estimation/navigation`, `evidence`, `evidence/records`, `mission`, `mission/approach/physical`, +5 more | `cli` |
| `__init__.py` | Package docstring and the version number `__version__`. | none | none |
