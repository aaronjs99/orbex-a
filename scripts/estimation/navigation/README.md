# `estimation/navigation`

Simulated sensors, their packets and the filter that keeps a box around each state. A
packet is one measurement with its error bound and the times at which it was taken and
delivered. The boxes contain the true state while the declared noise and motion bounds
are valid. A hold is the interval in which a chaser keeps one command. See
[nonlinear navigation](../../../docs/nonlinear-navigation.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `allowance.py` | Navigation error that the tubes of a plan allow for, from the sensor model and the geometry of the fleet. | `boxes`, `numpy`, `triangulation` | `mission` |
| `boxes.py` | Exact intersection of two interval boxes, and the midpoint of a box as floats. | `common` | `allowance`, `estimation/adaptation`, `estimation/membership`, `filter`, `mission/execution`, `mission/safety`, +2 more |
| `filter.py` | Keeps a box around every relative state and around the target state. Proved bounds on the motion in a hold move the boxes, and packets narrow them. | `boxes`, `common`, `control/fallback`, `models/dynamics`, `moments`, `proofs`, +3 more | `mission` |
| `moments.py` | Running sums of the acceleration bounds of past holds. They give velocity bounds between two position fixes and carry a late measurement to the present. | `common` | `filter` |
| `noise.py` | Random draws fixed by seed, physical time bin, spacecraft and channel, so that paired runs see the same noise; the sensor profile selects them with the policy `physical-slot-keyed-v1`. | `numpy` | `records`, `sensors` |
| `records.py` | Immutable sensor profile, sensor packet and navigation estimate. | `boxes`, `common`, `models/dynamics`, `noise`, `proofs` | `cli`, `filter`, `mission`, `mission/safety`, `sensors`, `studies` |
| `sensors.py` | Simulated satellite navigation (GNSS), range and bearing, and target pose packets, made from truth with bounded noise, delay and dropouts. | `common`, `models/dynamics`, `noise`, `numpy`, `proofs`, `records`, +1 more | `mission` |
| `target_pose.py` | Target state box from a chaser's GNSS packet and its relative state box, and target attitude carried from acquisition to a later time. | `common`, `models/dynamics`, `numpy`, `python-flint`, `scipy` | `estimation/adaptation`, `filter` |
| `triangulation.py` | Exact box around a chaser from the directions that it and its peers measured. Floating-point numbers only choose the planes and their weights. | `boxes`, `common`, `models/dynamics`, `numpy` | `allowance`, `filter` |
| `visibility.py` | Decides from line of sight and field of view whether a chaser sees the target, and records the gaps. | `models/geometry`, `numpy` | `mission`, `sensors` |
