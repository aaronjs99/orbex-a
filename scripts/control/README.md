# `control`

The control law and its guarantees: the tube around the nominal path, the model
predictive control (MPC) problem, the fallback plan and the terminal bounds. Each
guarantee is valid for a finite time and under declared bounds. A hold in the table is
the interval in which every chaser keeps one command. See
[control foundations](../../docs/control-foundations.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `fallback/` | Fallback plan of the whole fleet, valid for a finite time: refuges (regions around fixed holding points), plans, admission of each hold and fuel accounting. | `common`, `models/dynamics`, `proofs` | `control/tubes`, `estimation/navigation`, `evidence/records`, `mission`, `mission/execution`, `mission/lifecycle/nonlinear`, +1 more |
| `mpc/` | Builds the MPC problem, its terminal cost and its moving references. | `common`, `numpy`, `scipy` | `mission/approach`, `mission/approach/deployment`, `solvers` |
| `terminal/` | Bounds and controller for the final approach to a docking port, and contact-speed limits. | `common`, `models/dynamics` | `control/tubes`, `mission`, `mission/lifecycle/nonlinear`, `solvers/tube` |
| `tubes/` | Dynamic tube: growth, sample-and-hold bounds, checks with sensed states and the data passed to the solver. | `common`, `control/fallback`, `control/terminal`, `models/dynamics`, `numpy`, `python-flint` | `figures/data`, `mission`, `mission/approach`, `mission/execution`, `mission/records`, `solvers/tube` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `actuation.py` | Bounds on how far the applied input may differ from the command, and the affine map (gain, axis and bias) from command to applied input that the simulation uses. The map is fixed or turns with the simulated bus. | `common`, `models/dynamics`, `numpy` | `estimation/membership`, `mission`, `mission/execution` |
| `last_burn.py` | Finds one small burn of every chaser after which the fleet is proved to drift without contact. | `common`, `numpy`, `proofs` | `mission`, `studies` |
| `pointing.py` | Bound on the thrust direction error of body-fixed nozzles while the bus turns during a hold. | `models/dynamics` | `mission`, `mission/approach/physical`, `mission/lifecycle/nonlinear` |
