# `models/dynamics`

Equations of motion with their clocks and frames. The orbit and relative-motion models
use the unwrapped true anomaly q (rad), the angle along the orbit, as independent
variable instead of time. See [the theory guide](../../../docs/theory.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `anomaly.py` | Orbital radius and its anomaly derivative under quadratic drag. | `numpy` | `orbital`, `rigid_motion` |
| `attitude.py` | Quaternion, Euler-angle and body-rate functions and Euler's equation of one rigid body. | `numpy`, `scipy` | `mission/approach/physical`, `mission/attached`, `mission/attached/assembly`, `mission/attached/disposal`, `mission/contact`, `mission/contact/control`, +6 more |
| `elements.py` | Unpowered orbital motion in modified equinoctial elements, in which a set of nearby orbits hardly bends. | `relative` | `proofs` |
| `orbital.py` | Relative motion on an elliptical orbit with quadratic drag, `x' = A(q) x + B u + d(q)`: the controller's prediction model. | `anomaly`, `numpy` | `mission/approach`, `mission/execution` |
| `parameters.py` | Fixed orbit and drag parameters of the analytical orbit model, and the names of the three that the controller keeps as intervals. | `models/configuration`, `numpy` | `estimation/adaptation`, `mission/approach` |
| `reference_frame.py` | Reference orbit frame and its clock, as floats or proved intervals; this is not the LVLH (local vertical, local horizontal) frame of the perturbed orbit. | `common`, `numpy`, `python-flint` | `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, `estimation/membership`, +14 more |
| `relative.py` | Nonlinear plant: gravity with J2 (Earth's oblateness) and drag on target and chaser, and the chaser's motion relative to the target; the simulation and the proofs share these equations. | `common`, `numpy`, `reference_frame` | `elements`, `estimation/adaptation`, `estimation/membership`, `estimation/navigation`, `mission`, `mission/execution`, +5 more |
| `rigid_motion.py` | Attitude motion of a free rigid body over the orbit, shared by the rigid-body target classes. | `anomaly`, `attitude`, `common/geometry`, `numpy`, `scipy` | `models/targets` |
