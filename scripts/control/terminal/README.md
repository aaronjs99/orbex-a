# `control/terminal`

Bounds for the last part of the approach, when a chaser tracks a moving docking port on
the tumbling target. They hold for a finite time and under declared assumptions. The
controller adds a feedforward input, which is the input that the motion of the port
itself needs. It is evaluated at the start or at the midpoint of each hold. A hold is a
short interval in which every chaser keeps one command.

This terminal stage is optional, and no command starts it. The sensed nonlinear mission
uses only `contact.py` from this folder. See
[physical terminal bounds](../../../docs/physical-terminal.md) and
[terminal tracking](../../../docs/terminal-tracking.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `body_jets.py` | Bounds on the velocity, acceleration and jerk of a fixed point on the rotating body, from its full inertia. | `common`, `physical`, `python-flint` | `componentwise` |
| `componentwise.py` | Terminal bounds for a target of several parts with midpoint feedforward, from the bounds in `body_jets.py`. | `body_jets`, `common`, `composite`, `physical`, `tracking` | `mission/approach/terminal` |
| `composite.py` | Terminal bounds for a target declared as a union of parts, with clearance proved against every part. | `physical`, `proofs` | `componentwise`, `mission/approach/terminal` |
| `contact.py` | Upper bounds on contact speed and arm reach, compared with the capture limits. Their inputs are the planned state, the tube widths and the navigation bounds, never the true state. | `common`, `models/dynamics` | `control/tubes`, `mission`, `mission/lifecycle/nonlinear`, `solvers/gekko` |
| `physical.py` | Derives bounds for one docking port over a finite range of the orbit angle, certifies them, and gives the controller and the fleet admission. | `common`, `proofs`, `python-flint`, `tracking` | `body_jets`, `componentwise`, `composite`, `mission/approach/terminal`, `mission/lifecycle` |
| `tracking.py` | Exact rational check of the terminal tracking inequalities for start and midpoint feedforward. | `common`, `proofs` | `componentwise`, `mission/approach/terminal`, `physical` |
