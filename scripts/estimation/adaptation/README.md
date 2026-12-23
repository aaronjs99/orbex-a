# `estimation/adaptation`

Stores what the controller believes about eccentricity and drag, and narrows it during
the mission. A hold is the interval in which a chaser keeps one command.

The declared drag intervals are divided into 2 by 2 candidate boxes. In the `adaptive`
arm, every 20th update tests the candidates against observed holds and removes those
that the observations exclude. The drag intervals then cover only the candidates that
remain. The `frozen` arm keeps the declared intervals.

The study option `initial_orbit_conditioning` decides whether the satellite navigation
(GNSS) packets measured at release may narrow the eccentricity interval: `enabled` in
both arms, `legacy` (the default) only in the adaptive arm, `disabled` in neither.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `belief.py` | The controller's intervals and point estimates of eccentricity and of the drag constants alpha and beta. | `models/dynamics`, `numpy` | `mission`, `mission/approach`, `mission/records` |
| `nonlinear.py` | Narrows the eccentricity interval from accepted GNSS packets measured at release, and the drag intervals from observed holds. | `common`, `estimation/membership`, `estimation/navigation`, `models/dynamics`, `python-flint` | `mission` |
