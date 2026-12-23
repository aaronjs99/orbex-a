# `proofs`

Proofs about motion and clearance, computed with outward-rounded interval arithmetic
(Arb, from the optional package `python-flint`). A hold is an interval in which the
command stays constant. A proof is valid only for the declared model, bounds and time
interval. An unresolved result permits nothing, and neither does a proof that cannot run
because `python-flint` is missing.

See [continuous safety](../../docs/continuous-safety.md),
[composite targets](../../docs/composite-continuous-safety.md) and
[orbital holds](../../docs/orbital-held-flow.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `numerics/` | Interval arithmetic for rigid-body contact and load proofs. | `common` | `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/dynamics`, `mission/contact/lock`, `mission/contact/sensing`, +1 more |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `attitude.py` | Encloses the target's quaternion and body rates over a hold, with gravity-gradient torque or no torque. | `common`, `models/dynamics`, `nonlinear`, `numpy`, `python-flint`, `reachability`, +1 more | `control`, `estimation/navigation`, `mission`, `mission/safety`, `rotation` |
| `geometry.py` | Proves over a whole hold that a chaser stays clear of every part of the target and of the other chasers, and bounds the clearance of one point. | `common`, `models/geometry`, `numpy`, `python-flint`, `reachability` | `control/terminal`, `mission/approach/terminal` |
| `nonlinear.py` | Encloses the motion of the target and of a chaser under the nonlinear plant, and the difference between nonlinear and nominal acceleration. | `common`, `models/dynamics`, `python-flint`, `reachability` | `attitude`, `estimation/membership`, `estimation/navigation`, `mission`, `mission/execution`, `mission/online`, +1 more |
| `orbital.py` | Proves one constant-command hold of the nominal orbital model, with a separate endpoint set narrowed by variation of constants, and can rebuild the proof from its record. | `common`, `python-flint`, `reachability` | `mission/execution` |
| `reachability.py` | Encloses the motion of the nominal orbital model over a hold (Picard method) and proves that swept boxes stay clear of a cylinder target and of each other. | `common`, `python-flint` | `attitude`, `control/fallback`, `control/terminal`, `estimation/membership`, `estimation/navigation`, `geometry`, +7 more |
| `rotation.py` | Bounds a body for every possible orientation, for use when its attitude is unknown. | `attitude`, `common` | `mission/safety` |
