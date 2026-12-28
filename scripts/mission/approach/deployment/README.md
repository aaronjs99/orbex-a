# `mission/approach/deployment`

Release of the chasers as a compact cluster and their staged routes to the target. See
[deployment](../../../../docs/deployment.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `component.py` | Release cluster, patch matching, routes and the schedule over the orbit angle, for the approach to a target of several components. Starts a new reference when a fallback has moved the fleet. | `component_policy`, `mission/approach`, `mission/approach/references`, `mission/rendezvous`, `numpy` | `mission` |
| `component_policy.py` | Reference policy that stages a deployment behind readiness checks and then hands over to docking; it also gives the reference states, horizon lengths and weights of each phase. | `control/mpc`, `mission/approach`, `numpy` | `component` |
