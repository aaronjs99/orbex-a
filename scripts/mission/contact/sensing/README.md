# `mission/contact/sensing`

Bounded observations during contact. Each one narrows a box that the contact proofs
carry. A bond is the adhesive connection of one pad to the target, and its strain is its
deformation. See [finite contact](../../../../docs/finite-contact.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `observation.py` | Narrows the carried contact state box with bounded observations taken at the same time. | `common`, `mission/contact`, `mission/contact/dynamics`, `numpy`, `proofs/numerics`, `python-flint`, +1 more | `mission/contact`, `mission/lifecycle/nonlinear`, `strain_observation` |
| `strain_observation.py` | Narrows the carried bond strain box with bounded measurements of the pad force and moment taken at the same time. | `common`, `mission/contact`, `mission/contact/dynamics`, `models/dynamics`, `numpy`, `observation`, +3 more | `mission/contact` |
