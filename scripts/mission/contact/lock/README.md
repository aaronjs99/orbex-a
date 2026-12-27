# `mission/contact/lock`

The lock turns bonded contact into a rigid attachment. The positioners, the movable
arms that carry the adhesive pads, brake the remaining relative motion over a finite
time. See [finite contact](../../../../docs/finite-contact.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `chart.py` | Exact motion of the positioners during the lock, relative to the initial attitude. | `proofs/numerics` | `transition` |
| `transition.py` | Brakes the remaining relative motion over a finite time, with every flow and load proved first, tries a longer time if the proof is refused, and then treats fleet and target as one rigid body. | `chart`, `common`, `mission/contact`, `mission/lifecycle/environment`, `numpy`, `proofs/numerics`, +1 more | `mission/contact` |
