# `proofs`

Proofs about motion, computed with outward-rounded interval arithmetic
(Arb, from the optional package `python-flint`). A hold is an interval in which the
command stays constant. A proof is valid only for the declared model, bounds and time
interval. An unresolved result permits nothing, and neither does a proof that cannot run
because `python-flint` is missing.

See [continuous reachability](../../docs/continuous-safety.md) and
[orbital holds](../../docs/orbital-held-flow.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `numerics/` | Interval arithmetic for rigid-body contact and load proofs. | `common` | `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/dynamics`, `mission/contact/lock`, `mission/contact/sensing`, +1 more |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `attitude.py` | Encloses the target's attitude and body rate over a horizon: a polynomial nominal motion with a proved error angle. | `common`, `models/dynamics`, `nonlinear`, `numpy`, `python-flint`, `reachability`, +1 more | `estimation/navigation`, `mission`, `mission/safety`, `studies`, `turning_body` |
| `clearance.py` | Bounds the distance of every pair of spacecraft while the whole fleet coasts without thrust, and the room of a chaser beside the turning target. | `common`, `coast`, `numpy`, `python-flint`, `turning_body` | `control`, `figures/data`, `mission` |
| `coast.py` | Encloses an unpowered orbit, for many revolutions, and its derivative with respect to the start and the drag parameter. | `common`, `models/dynamics`, `numpy`, `python-flint` | `studies` |
| `nonlinear.py` | Encloses the motion of the target and of a chaser under the nonlinear plant, and the difference between nonlinear and nominal acceleration. | `common`, `models/dynamics`, `python-flint`, `reachability` | `attitude`, `estimation/membership`, `estimation/navigation`, `mission`, `mission/execution`, `mission/safety`, +1 more |
| `orbital.py` | Proves one constant-command hold of the nominal orbital model, with a separate endpoint set narrowed by variation of constants, and can rebuild the proof from its record. | `common`, `python-flint`, `reachability` | `mission/execution` |
| `reachability.py` | Encloses the motion of the nominal orbital model over a hold (Picard method). | `common`, `python-flint` | `attitude`, `control/fallback`, `estimation/membership`, `mission`, `mission/execution`, `mission/safety`, +3 more |
| `rotation.py` | Bounds a body for every possible orientation, for use when its attitude is unknown. | `common` | `mission/safety` |
| `turning_body.py` | Bounds the room that the turning parts of the target leave beside straight paths, in short windows after a stop of the engines. | `attitude`, `common`, `models/dynamics`, `nonlinear`, `numpy`, `python-flint`, `reachability` | `clearance`, `control`, `mission` |
