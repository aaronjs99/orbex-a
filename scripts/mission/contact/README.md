# `mission/contact`

Contact and capture. The chasers touch the target through compliant adhesive pads. When
every pad has stayed fully bonded for a declared time, a lock brakes the remaining
relative motion and makes one rigid body. The pad model is a declared study model. See
[finite contact](../../../docs/finite-contact.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `control/` | Commands of the chasers and of their positioners (the arms that carry the pads) during contact, and the checks of loads and clearances. | `models/dynamics`, `numpy`, `scipy` | `mission/contact` |
| `dynamics/` | State, forces and equations of motion of the chasers, pads and target in contact. | `common`, `mission/attached/assembly`, `mission/contact`, `models/dynamics`, `numpy`, `proofs/numerics`, +1 more | `mission/attached/assembly`, `mission/contact`, `mission/contact/sensing` |
| `lock/` | Transition from bonded contact to one rigid body. | `common`, `mission/contact`, `mission/lifecycle/environment`, `numpy`, `proofs/numerics`, `python-flint` | `mission/contact` |
| `sensing/` | Bounded contact and strain observations. | `common`, `mission/contact`, `mission/contact/dynamics`, `models/dynamics`, `numpy`, `proofs/numerics`, +2 more | `mission/contact`, `mission/lifecycle/nonlinear` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `boundary.py` | Builds the start set of contact from the saved terminal navigation and tube data. | `common`, `models/dynamics`, `models/geometry`, `numpy`, `proofs/numerics`, `python-flint`, +1 more | `mission/attached/assembly`, `mission/contact/sensing`, `mission/lifecycle/nonlinear` |
| `capture.py` | Checks the approach endpoint against the capture gates, then runs finite contact and locks the fleet to the target. | `common`, `contracts`, `mission/approach/terminal`, `mission/attached/assembly`, `mission/contact/dynamics`, `mission/contact/lock`, +5 more | `mission/approach/physical`, `mission/approach/terminal`, `mission/lifecycle`, `mission/lifecycle/configuration`, `mission/lifecycle/nonlinear` |
| `contracts.py` | Options, member, body-state and result records of finite contact (SI units). | `mission/attached/assembly`, `models/dynamics`, `numpy` | `capture`, `mission/contact/dynamics`, `mission/lifecycle/configuration`, `records`, `simulator` |
| `enclosure.py` | Proved boxes around the contact motion during one step, while the commands stay constant. | `common`, `mission/attached/assembly`, `mission/contact/dynamics`, `mission/lifecycle/environment`, `numpy`, `proofs/numerics`, +2 more | `mission/contact/lock`, `mission/contact/sensing`, `simulator` |
| `records.py` | Records contact history and builds the result, with an audit of the momentum and energy balances. | `contracts`, `numpy` | `simulator` |
| `simulator.py` | Simulates compliant contact of free chasers with the rigid target under a declared adhesive-pad model. | `common`, `contracts`, `enclosure`, `mission/contact/control`, `mission/contact/dynamics`, `mission/contact/sensing`, +5 more | `capture`, `mission/attached/assembly`, `mission/lifecycle`, `mission/lifecycle/environment`, `mission/lifecycle/nonlinear` |
