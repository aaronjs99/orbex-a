# `mission/attached/disposal`

Lowers the orbit of the assembly until it crosses the entry interface, a declared
altitude (120 km by default). Heating, breakup and ground impact are outside the model.
Apoapsis is the highest point of the orbit, and perigee is the lowest.

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `axis.py` | Chooses the burn direction with the lowest fuel flow per unit force, lever arm included. | `mission/attached/assembly`, `numpy`, `scipy` | `mission/lifecycle/configuration` |
| `entry.py` | Proves that the assembly crosses the entry interface while it descends: every possible state is above the interface first and at or below it later, and all of them descend in each step between. | `common` | `simulator` |
| `flight.py` | Flies the assembly without thrust until it crosses the entry interface, and predicts the perigee that it has there. | `numpy`, `orbit`, `scipy` | `simulator` |
| `orbit.py` | Two-body orbit quantities of one position and velocity, and the time to the next apoapsis. | `mission/attached/assembly`, `models/dynamics`, `numpy` | `flight`, `preview`, `simulator` |
| `preview.py` | Previews each declared throttle as a finite burn and selects the one that reaches the aimed perigee with the least fuel. | `mission/attached/assembly`, `models/dynamics`, `numpy`, `orbit`, `schedule`, `scipy` | `mission/lifecycle/configuration` |
| `schedule.py` | Optional limit on where in the orbit thrust may act: within a declared angle of apoapsis, judged from the sensed orbit state. The limit ends when the perigee is below the entry interface. It is off by default, and the safety checks are separate. | `common`, `mission/attached/assembly`, `models/dynamics`, `numpy` | `preview`, `simulator` |
| `simulator.py` | Simulates the coast to apoapsis, the finite burn and the coast to the entry interface, and checks each step, during which the command stays constant. | `common`, `entry`, `flight`, `mission/attached`, `mission/attached/assembly`, `models/dynamics`, +4 more | `mission/lifecycle`, `mission/lifecycle/configuration` |
