# `mission/attached`

Flight of the assembly, the rigid body that the captured target and the chasers form.
See [attached flight](../../../docs/attached-flight.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `assembly/` | Mass properties, motion, proved bounds and navigation of the assembly. | `common`, `mission/attached`, `mission/contact`, `mission/contact/dynamics`, `mission/lifecycle/environment`, `models/dynamics`, +4 more | `mission/approach/physical`, `mission/attached`, `mission/attached/disposal`, `mission/contact`, `mission/contact/dynamics`, `mission/lifecycle`, +2 more |
| `disposal/` | Burns that lower the orbit, and the simulation to the entry interface, the declared altitude at which it stops. | `common`, `mission/attached`, `mission/attached/assembly`, `models/dynamics`, `numpy`, `scipy` | `mission/lifecycle`, `mission/lifecycle/configuration` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `detumbling.py` | Detumbling with bounded external thruster torque and limited fuel. | `mission/attached/assembly`, `numpy`, `propulsion` | `mission/lifecycle`, `mission/lifecycle/configuration` |
| `loads.py` | Proved bounds on the loads in the attachment joints while one command is held. | `common`, `mission/attached/assembly`, `mission/lifecycle/environment`, `numpy`, `proofs/numerics`, `python-flint` | `mission/attached/assembly`, `mission/lifecycle/configuration` |
| `propulsion.py` | Thrusters of the assembly and the bounded allocation of a requested force and torque to them. | `mission/attached/assembly`, `models/dynamics`, `numpy`, `scipy` | `detumbling`, `mission/attached/disposal`, `mission/lifecycle` |
