# `mission/contact/dynamics`

Motion and forces in contact: the simulated state, and proved boxes around the
orientations, bond strains and pad forces. A bond is the adhesive connection of one pad
to the target. See [finite contact](../../../../docs/finite-contact.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `mechanics.py` | Coupled rigid-body derivatives, compliant pad forces and the running balances of momentum and energy. | `mission/attached/assembly`, `models/dynamics`, `numpy`, `scipy` | `mission/contact` |
| `rotation.py` | Boxes around the rotation matrices of the bodies, kept next to the quaternions so that orientation bounds stay tight. | `common`, `proofs/numerics` | `mission/attached/assembly`, `mission/contact`, `mission/contact/sensing`, `strain`, `wrench` |
| `state.py` | Layout of the packed contact state, and the actuation and bond state that change at step boundaries. | `mission/attached/assembly`, `mission/contact`, `numpy`, `scipy` | `mission/contact` |
| `strain.py` | Boxes around the strain of each bond; a bond starts without stress, and its rest geometry stays uncertain. | `common`, `proofs/numerics`, `rotation` | `mission/contact`, `mission/contact/sensing` |
| `wrench.py` | Boxes around the adhesive force and moment of each pad and their derivatives. | `common`, `proofs/numerics`, `rotation` | `mission/contact` |
