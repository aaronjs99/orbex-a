# `control/fallback`

The fallback is a stored plan for the whole fleet. The fleet flies it whenever no
performance command is admitted. A performance command is a command that the optimizer
proposes to continue the approach. A hold is a short interval in which every chaser
keeps one command.

The plan is a chain of feedback segments that ends in a holding interval. Each chaser
slows down, moves to its refuge and holds there. A refuge is a region around one fixed
holding point. The plan is proved for a finite time and under declared bounds before it
is installed. A certificate is the record of such a proof. See
[the fallback guide](../../../docs/fleet-fallback.md).

## File Structure

| File | Relevance | Dependencies | Used by |
|---|---|---|---|
| `__init__.py` | Marks the folder as a Python package; it holds only a docstring. | none | none |
| `common.py` | Checks that fleet members are named once and that two control contexts describe the same plant. | `refuge` | `geometry`, `plan`, `records`, `replacement`, `runtime` |
| `fuel.py` | Fuel budget per chaser (kg) that a complete fallback route must fit when one is selected. | `common`, `models/dynamics` | `mission/execution`, `mission/safety` |
| `geometry.py` | Certifies that every chaser stays clear of every target component and of the other chasers. | `common`, `polynomial`, `proofs`, `refuge` | `mission/safety`, `plan`, `records` |
| `plan.py` | Fallback plan of the whole fleet: feedback segments that end in a holding interval, with their certificates and a bound on the fuel that each chaser still needs to complete it. | `common`, `geometry`, `refuge` | `estimation/navigation`, `mission/execution`, `mission/online`, `mission/safety`, `records`, `replacement`, +1 more |
| `polynomial.py` | Exact polynomial references on the shared clock, and bounds on the relative position of two chasers. | `common`, `refuge` | `geometry`, `mission/online`, `mission/safety` |
| `records.py` | Immutable records of a performance attempt, a proposal, a fleet decision, and the force and fuel bound of a command. | `common`, `geometry`, `plan`, `refuge` | `mission`, `mission/execution`, `mission/online`, `mission/safety`, `replacement`, `runtime` |
| `refuge.py` | Proves that sampled feedback keeps one chaser in a tube around its reference for a finite time, under stated bounds; gives the certificate and the controller. | `common` | `common`, `control/tubes`, `evidence/records`, `geometry`, `mission`, `mission/execution`, +9 more |
| `replacement.py` | Prepares a certified replacement plan for a future time and activates it in a separate step. | `common`, `plan`, `records`, `refuge`, `runtime` | `mission/online` |
| `runtime.py` | Selects each fleet hold: keeps the fallback ready, admits a proposal only after every check passes, and commits the applied hold. | `common`, `plan`, `proofs`, `records`, `refuge` | `mission/execution`, `mission/online`, `mission/safety`, `replacement` |
