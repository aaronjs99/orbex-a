# `mission/lifecycle/configuration`

The vehicle design and the settings of the stages after the approach. See
[the configuration guide](../../../../docs/configuration.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `design.py` | Vehicle design read from the spacecraft JSON file: target geometry, mass and inertia, and chaser hardware. | `mission/approach/physical`, `mission/attached`, `mission/attached/assembly`, `mission/attached/disposal`, `mission/contact`, `mission/lifecycle`, +4 more | `service/jobs`, `studies` |
| `profile.py` | Settings of contact, detumbling, disposal and the sensors of the captured assembly. | `mission/attached`, `mission/attached/assembly`, `mission/attached/disposal`, `mission/contact` | `design`, `mission` |
