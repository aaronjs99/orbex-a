# `mission/lifecycle`

Continues a recorded approach: attitude replay, contact, detumbling and disposal, down
to the entry interface, the declared altitude at which the simulation stops. The journal
of the approach has one record per hold, the interval in which every chaser keeps one
command. See [the mission lifecycle](../../../docs/mission-lifecycle.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `configuration/` | Vehicle design and stage settings for completion. | `mission/approach/physical`, `mission/attached`, `mission/attached/assembly`, `mission/attached/disposal`, `mission/contact`, `mission/lifecycle`, +3 more | `mission`, `service/jobs`, `studies` |
| `environment/` | J2 (Earth's oblateness) and drag acceleration after the approach, as numbers and as proved intervals. | `common`, `mission/attached/assembly`, `mission/contact`, `mission/lifecycle/nonlinear`, `models/dynamics`, `numpy`, +1 more | `mission/attached`, `mission/attached/assembly`, `mission/contact`, `mission/contact/lock`, `mission/lifecycle/nonlinear` |
| `nonlinear/` | Checks the saved approach and its hold journal, and continues the approach through attitude replay, contact, detumbling and disposal. | `common`, `control/fallback`, `control/terminal`, `evidence/records`, `mission/contact`, `mission/contact/sensing`, +6 more | `mission`, `mission/lifecycle`, `mission/lifecycle/environment`, `service/jobs`, `studies` |
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `accounting.py` | Upper bounds on translation force and fuel from the verified holds of the journal. | `common`, `coordinator`, `evidence/records`, `mission/attached/assembly`, `mission/lifecycle/nonlinear`, `models/dynamics` | `mission/lifecycle/nonlinear` |
| `coordinator.py` | Runs attitude replay, contact, detumbling and disposal after an approach and stores each stage record. | `common/io`, `control/terminal`, `evidence/records`, `mission/approach/physical`, `mission/approach/terminal`, `mission/attached`, +5 more | `accounting`, `mission/lifecycle/configuration`, `mission/lifecycle/nonlinear`, `service/jobs`, `studies` |
| `stages.py` | Attachment, detumbling and deorbit in order, each with its own policy and result; it stops at the first stage that fails. | `common/io`, `mission/approach/terminal`, `mission/attached`, `mission/attached/disposal`, `mission/contact` | `coordinator` |
