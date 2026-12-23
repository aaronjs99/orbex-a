# Physical terminal endpoint handoff

`PhysicalTerminalHandoff` connects a completed physical terminal execution to
attachment, attitude replay and propellant accounting. A physical terminal
execution is the record that `PhysicalTerminalRunner` returns after it moves the
fleet through a certified terminal window. The handoff does not change the
`ADTMPCMissionResult` of the approach. The terminal segment stays a separate
record. It adds no optimizer solutions, nominal plans, set-membership
identification (SMID) observations, belief updates or MPC dwell intervals to the
approach.

The handoff serves the optional analytical path. The sensed nonlinear mission does
not use it: `complete_nonlinear_mission` passes the end of its own admitted holds
to capture, and its propellant accounting refuses a terminal handoff.

The handoff also has a limit in this version. The verifier needs the exact
endpoint box of every chaser from the approach record, in the field
`metadata.continuous_execution_certificate.endpoint_boxes`. No module in this package
writes that field. Every approach that this version records is therefore refused.

```python
from orbexa.evidence.records.results import MissionResultStore
from orbexa.mission.approach.terminal.handoff import PhysicalTerminalHandoff
from orbexa.mission.lifecycle.coordinator import (
    CompleteMissionOptions,
    CompleteMissionRunner,
)


def complete_from_terminal_record(approach_path, terminal_result_path):
    """Continue a saved approach from the end of its terminal record."""
    approach = MissionResultStore.load(approach_path)
    handoff = PhysicalTerminalHandoff.from_files(approach_path, terminal_result_path)
    handoff.verify_approach(approach)
    options = CompleteMissionOptions(input_component_bound=100)
    runner = CompleteMissionRunner(options=options)
    return runner.complete(approach, terminal_handoff=handoff)
```

The bound `100` is in m/rad² and must cover every component of every held
translation input, including actuator uncertainty. It is checked against the
explicit combined input intervals and the recorded means and command centers.
Recorded means alone cannot establish a bound on held inputs. The checks of the
installed nozzles, the fuel and the attitude still apply.

## Verification boundary

`from_files(approach_path, terminal_result_path)` reads the approach as plain
JSON. It reads the terminal record as plain JSON or, with the suffix `.gz`, as
gzip JSON. The approach must be successful with `mission_complete` set. The
terminal execution must have completed its window without a reset.

The terminal record must name the SHA-256 hash of the raw approach file. The
caller supplies it as `approach_result_sha256` in the `source_context` of
`PhysicalTerminalRunner`. A midpoint record must also name the origin
`actual_approach_endpoint` and the hash of the recorded arrival state.

The verifier then compares the physical target epoch and model, the assignments,
the initial prior and the final nominal parameters of both records. It requires
the exact end clock and the exact endpoint boxes from
`metadata.continuous_execution_certificate` in the approach record. The
first terminal states must equal the last approach states. The first observation
must be the intersection of its sensor box with those endpoint boxes. The
approach history stores its last anomaly as a rounded number. The difference from
the exact end anomaly is kept separately and must fit the declared anomaly
evaluation error.

The verifier reconstructs each global bound builder and rederives all terminal
inequalities. It then re-evaluates each held command. It proves each continuous
uncertain flow again with Arb interval arithmetic, and it proves the complete
fleet's swept separation.
Recorded commands, exact start/hold clocks, request boxes, fingerprints,
geometry and their joint hash must reproduce. Every saved numerical endpoint
must lie inside its corresponding proved endpoint box. The final observation
must refine the last flow endpoints and satisfy robust terminal membership.
An adjacent `continuous-certificates.jsonl.gz`, when present, must match every
hold in the execution record. Saved success labels alone do not qualify a
handoff.

The terminal body envelope must enclose the original recorded physical body
envelope. Its input interval must lie inside the original declared input
interval. Later stages also check each chaser body against its verified terminal
body envelope. The fuel budget covers the complete combined interval up to the
exact end of the terminal window.

This version requires one common Lambda, which is the position gain of the
sliding error in 1/rad. It also requires that the full declared window was
completed. The proofs must reproduce with the default Arb stepping policy and the
saved precision. The verifier refuses an approach record without a
`continuous_execution_certificate`, unsupported proof policies, missing
declarations and incomplete stages. It never replaces a refused endpoint with a
reference state.

## Actual endpoint and reference reserve

The public endpoint fields are `states`, `nominal_centers`, `omega`, `phi`,
`lambda_gain`, `capture_truth` and the rational `exact_end_anomaly`.
`nominal_centers` means the evaluated physical reference in this interface;
these values are not MPC nominal centers.

Let the exact physical reference be `g`, its evaluated value be `g_tilde`, and
the declared component evaluation errors be `E_p` and `E_v`. Let `Omega` and
`Phi` be the terminal half-widths in m and m/rad. The terminal proof
uses `|p-g_p| <= Omega` and
`|v-g_v + Lambda*(p-g_p)| <= Phi`. Capture operates around `g_tilde`, so its
outward rounded enclosing widths are

```
Omega_capture = Omega + E_p
Phi_capture   = Phi + E_v + Lambda*E_p.
```

The handoff does not change the actual endpoint. The original widths around the
true reference and the position tolerance are recorded separately in
`controller_bounds`. The larger capture widths allow for the evaluation error.
Before contact, the capture model still checks reach, speed, body clearance and
pair separation for the whole enclosure. It also checks the actual attitude, spin
and state membership. Contact is then simulated over finite time with compliant
adhesive pads. Only `CaptureOptions(idealized_instantaneous=True)` replaces that
simulation with an instantaneous rigid attachment.

`trajectory` is a separate `PhysicalTerminalTrajectory` for attitude replay and
fuel accounting. It joins the actual states and target samples of the approach
with those of the terminal stage. Its `controls` hold two kinds of values. The
first are the mean applied inputs that the approach recorded. The others are the
commands that the terminal stage held. The field `controls_semantics` of its
`metadata` states this difference. Its end clock includes the terminal stage. This
combined clock serves accounting only. The proofs of the approach and of the
terminal stage stay separate records. The object is not an `ADTMPCMissionResult`.

`as_dict()` returns the compact endpoint, the controller bounds and the hashes of
the source files. It does not repeat the full proof record or the approach
trajectory. `verify_approach(approach)` rejects an approach whose complete history
differs from the verified one. Both methods raise `ValueError` when the handoff was
changed after verification. `CompleteMissionRunner`, its propellant budget and the
capture stage call `verify_approach` before they use the handoff.

## Scope

These checks show that the terminal record continues the given approach record.
They also recheck the conditional certificates of the finite window. The bounds on
initial spin, sensing, reference and model evaluation, geometry and process error
remain declared assumptions. The numerical target motion and the separate chaser
attitude replay are not validated physical sensing. They are not proof of execution
on hardware.

Attachment uses the declared attachment patches of a composite target or the side
of a cylinder target. The target needs no docking fixture. Pad and hull
properties are declared study assumptions, not measured hardware data. The handoff
does not show that a terminal window is feasible for every approach, or that the
stage runs in real time on hardware.
