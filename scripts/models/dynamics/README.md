# `models/dynamics`

Translational, attitude and rigid-body dynamics with their clocks and frames.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `anomaly.py` | Orbital radius and its anomaly derivative under quadratic drag. | `numpy` | `mission/contact`, `orbital`, `rigid_motion` |
| `attitude.py` | Standalone rigid-body attitude dynamics, separate from prescribed mission motion. | `numpy`, `scipy` | `mission/approach/physical`, `mission/attached`, `mission/attached/assembly`, `mission/attached/disposal`, `mission/contact`, `mission/contact/control`, +6 more |
| `orbital.py` | Continuous elliptical relative dynamics with quadratic drag. | `anomaly`, `numpy` | `mission/approach`, `mission/approach/references`, `mission/execution` |
| `parameters.py` | Fixed plant parameters, independent of mission orchestration and estimators. | `models/configuration`, `numpy` | `estimation/adaptation`, `mission/approach` |
| `reference_frame.py` | Immutable commanded orbit coordinates; these are not the perturbed LVLH. | `common`, `numpy`, `python-flint` | `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, `estimation/membership`, +14 more |
| `relative.py` | Declared Cartesian forces and exact motion in commanded orbit coordinates. | `common`, `numpy`, `reference_frame` | `estimation/adaptation`, `estimation/membership`, `estimation/navigation`, `mission`, `mission/execution`, `mission/lifecycle/environment`, +4 more |
| `rigid_motion.py` | Shape-independent unactuated quaternion/Euler motion on a declared orbital clock. | `anomaly`, `attitude`, `common/geometry`, `numpy`, `scipy` | `models/targets` |
