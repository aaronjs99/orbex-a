# `mission`

Runs the mission. `runner.py` runs the approach of all chasers. `lifecycle/` continues a
successful approach through contact, attached flight and disposal to the entry
interface, the declared altitude at which the simulation stops. See
[the nonlinear mission guide](../../docs/nonlinear-mission.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `approach/` | Approach stage: chaser and phase records, deployment, references, planning, safety margins and attitude replay. | `common`, `control/mpc`, `control/tubes`, `estimation/adaptation`, `mission/attached/assembly`, `mission/contact`, +8 more | `mission`, `mission/execution`, `mission/lifecycle`, `mission/lifecycle/configuration`, `mission/records`, `studies` |
| `attached/` | Flight of the rigid assembly after attachment: detumbling, thruster allocation, attachment loads and disposal. | `common`, `mission/contact`, `mission/contact/dynamics`, `mission/lifecycle/environment`, `models/dynamics`, `numpy`, +3 more | `mission/approach/physical`, `mission/contact`, `mission/contact/dynamics`, `mission/lifecycle`, `mission/lifecycle/configuration`, `mission/lifecycle/environment` |
| `contact/` | Compliant contact, capture and the lock that makes fleet and target one rigid body. | `common`, `mission/attached/assembly`, `mission/lifecycle/environment`, `models/dynamics`, `models/geometry`, `numpy`, +3 more | `mission/approach/physical`, `mission/attached/assembly`, `mission/lifecycle`, `mission/lifecycle/configuration`, `mission/lifecycle/environment`, `mission/lifecycle/nonlinear` |
| `coordination/` | Task-allocation demonstration that the mission does not use. | `common/geometry`, `matplotlib`, `numpy`, `scipy` | none |
| `execution/` | Executes each hold, the interval in which every chaser keeps one command: admission, truth motion, sensing and records. | `common`, `control`, `control/fallback`, `control/tubes`, `estimation/membership`, `estimation/navigation`, +7 more | `mission` |
| `lifecycle/` | Continues a recorded approach through attitude replay, contact, detumbling and disposal to the entry interface. | `common`, `common/io`, `control/fallback`, `control/terminal`, `evidence/records`, `mission/approach/physical`, +12 more | `mission`, `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/lock`, `service/jobs`, +1 more |
| `records/` | Records collected during a run: per-chaser arrays and the mission recorder. | `control/tubes`, `estimation/adaptation`, `evidence/projections`, `evidence/records`, `mission/approach`, `models/dynamics`, +1 more | `mission` |
| `rendezvous/` | Matching of chasers to attachment patches, routes around the target's components and the carrier transfer. | `models/geometry`, `numpy`, `scipy` | `mission/approach/deployment` |
| `safety/` | Builds the fleet's fallback plan: candidate routes to a refuge, force and fuel limits, and their proofs. | `common`, `control/fallback`, `estimation/navigation`, `models/dynamics`, `models/geometry`, `numpy`, +2 more | `mission`, `mission/approach/references`, `mission/execution`, `mission/lifecycle/nonlinear` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `ahead.py` | Plans several updates ahead while the fleet flies its stored plan, and changes to the new plan only if it was ready in time. A new plan must also last without measurements for every chaser that gets none. If the stored plan does not, the next job only looks for a retreat that does. | `control/fallback`, `mission/approach`, `mission/safety`, `models/dynamics`, `numpy` | `runner` |
| `arrival.py` | Deadlines of the attempts to arrive, and the endpoints that met or missed them. | none | `mission/lifecycle/nonlinear`, `runner` |
| `drift_end.py` | Stops the engines of a fleet without measurements at an update after which its drift is proved clear, if needed with one last burn of each chaser. | `common`, `control`, `models/dynamics`, `proofs`, `solvers` | `runner`, `studies` |
| `drift_flight.py` | Simulates the last burns and the drift from the true states and compares every distance with its proof. | `models/dynamics`, `numpy`, `proofs`, `scipy` | `runner` |
| `outage.py` | Changes to a stored plan that lasts, or has the longest proof, when a chaser gets no measurements and the present plan would end early. | `mission/safety`, `models/dynamics` | `runner` |
| `planning.py` | Planner of the mission: bounds the model error over the region of each chaser for its MPC problem, and can solve up to eight chasers at the same time. | `common`, `control/tubes`, `mission/approach`, `mission/safety`, `models/dynamics`, `numpy`, +1 more | `runner` |
| `profile.py` | Declared study options and truth cases, and the functions that build the clock, prior and deployment from them. | `common`, `control`, `estimation/adaptation`, `estimation/navigation`, `mission/approach`, `mission/approach/deployment`, +3 more | `cli`, `runner`, `service/jobs`, `studies` |
| `runner.py` | Runs the approach for one truth case and one arm (adaptive or frozen estimation, dynamic or fixed bandwidth): it builds every part and repeats planning, execution, sensing and recording until the approach ends. | `common`, `control`, `control/fallback`, `control/terminal`, `control/tubes`, `estimation/adaptation`, +15 more | `service/jobs`, `studies` |
