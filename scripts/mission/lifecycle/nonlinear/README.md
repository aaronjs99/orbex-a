# `mission/lifecycle/nonlinear`

Connects a saved approach to the later stages. The saved evidence is checked first. The
later stages then start from the recorded end state. A hold is the interval in which
every chaser keeps one command. See
[the mission lifecycle](../../../../docs/mission-lifecycle.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `arrival.py` | Checks the saved evidence of the arrival: the fixed deadline of each attempt, a timely entry and the final dwell. | `boundary`, `common`, `contracts`, `evidence/records`, `mission`, +2 more | `coordinator` |
| `boundary.py` | Derives the contact speed and reach admission of a terminal event and returns the recorded inertial state at the end of the approach. | `common`, `contracts`, `control/fallback`, `control/terminal`, `mission/contact`, `mission/safety`, +2 more | `arrival`, `coordinator`, `journal`, `mission` |
| `contracts.py` | Shared checks and the source hash of the completion code. | `common`, `control/fallback`, `numpy` | `arrival`, `boundary`, `coordinator`, `journal`, `mission/lifecycle`, `mission/lifecycle/environment`, `observers` |
| `coordinator.py` | Continues a verified approach with attitude replay, contact, detumbling and disposal. | `arrival`, `boundary`, `common`, `contracts`, `control`, `evidence/records`, +5 more | `service/jobs`, `studies` |
| `journal.py` | Checks the saved hold journal and yields one verified hold at a time. | `boundary`, `common`, `contracts`, `control/fallback`, `evidence/records`, `models/dynamics`, +1 more | `mission/lifecycle` |
| `observers.py` | Attitude prediction from past navigation and simulated contact sensors with fixed bias. | `common`, `contracts`, `mission/contact`, `mission/contact/sensing`, `models/dynamics`, `numpy`, +1 more | `coordinator`, `mission` |
