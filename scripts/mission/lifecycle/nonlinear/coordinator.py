"""coordinator.py: Physical continuation of an authenticated sensed nonlinear approach.

The adapter uses the executed Cartesian endpoint and the commanded reference
clock. It never reconstructs a Carter-Humi ephemeris or fuel history. Sensor
callbacks are declared synthetic realizations; rotational replay stays decoupled.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from orbexa.common.serialization import digest, plain
from orbexa.control.pointing import ThrustPointingBound
from orbexa.evidence.records.archive import (
    semantic_sha256,
)
from orbexa.mission.lifecycle.accounting import (
    NonlinearTranslationAccountant,
)
from orbexa.mission.lifecycle.coordinator import (
    CompleteMissionResult,
)
from orbexa.mission.lifecycle.environment.point import NonlinearEnvironment
from orbexa.mission.lifecycle.nonlinear.arrival import verify_nonlinear_arrival
from orbexa.mission.lifecycle.nonlinear.boundary import capture_truth_from_nonlinear
from orbexa.mission.lifecycle.nonlinear.contracts import (
    _require,
)
from orbexa.mission.lifecycle.nonlinear.observers import (
    BiasedContactObserver,
    PastNavigationAttitudeObserver,
)


def complete_nonlinear_mission(
    approach,
    nonlinear_runner,
    *,
    hold_records,
    stage_sink=None,
):
    """Run actual saved approach -> observed attitude -> finite contact -> disposal.

    Incomplete approaches remain incomplete.

    Inputs:
        approach: recorded approach result of ``nonlinear_runner``.
        nonlinear_runner: runner that supplies the truth model, clock and vehicle
            design of the approach.
        hold_records: full admitted hold journal of the approach.
        stage_sink: optional callback receiving each stage result.

    Outputs:
        CompleteMissionResult with the completion audit. Raises ValueError when the
        endpoint, the vehicle or the journal differs from the saved approach.
    """
    if not approach.success or not approach.metadata.get("mission_complete", False):
        return CompleteMissionResult(
            False, "nonlinear_approach_incomplete: " + approach.message, approach
        )
    _require(
        approach.metadata.get("model_version") == "nonlinear-reference-relative-v1",
        "a saved sensed nonlinear approach is required",
    )
    model, clock, design = (
        nonlinear_runner.truth_model,
        nonlinear_runner.clock,
        nonlinear_runner.design,
    )
    arrival_verification = verify_nonlinear_arrival(approach, clock=clock)
    _require(
        digest(approach.metadata["scenario"]["vehicle_design"])
        == digest(design.as_dict()),
        "declared vehicle differs from the saved approach",
    )
    capture_truth = capture_truth_from_nonlinear(approach, model=model, clock=clock)
    accountant = NonlinearTranslationAccountant(
        approach,
        model=model,
        clock=clock,
        hold_records=hold_records,
        expected_actuator_id=nonlinear_runner.executor.actuator.fingerprint,
        expected_sensor_id=nonlinear_runner.options.sensor.fingerprint,
    )
    certificate = approach.metadata["continuous_execution_certificate"]
    bound = max(
        abs(float(value))
        for value in (*certificate["input_lower"], *certificate["input_upper"])
    )
    complete = design.completion_runner(
        input_component_bound=float(np.nextafter(bound, np.inf)),
        stage_sink=stage_sink,
        translation_accountant=accountant,
        completion_profile=nonlinear_runner.options.completion,
    )
    complete.capture_options = replace(
        complete.capture_options,
        arm_reach_m=design.arm_reach_m,
        max_relative_speed_m_s=0.01,
        max_orientation_error_rad=0.01,
        max_spin_error_rad_s=0.001,
    )
    complete.attitude_tracker.options = replace(
        complete.attitude_tracker.options,
        max_final_orientation_error_rad=0.01,
        max_final_spin_error_rad_s=0.001,
        pointing=ThrustPointingBound.from_record(approach.metadata["thrust_pointing"]),
    )
    _require(
        float(approach.metadata["docking_position_tolerance"]) <= 0.04 + 1e-12,
        "saved whole-position endpoint enclosure exceeds the declared 40 mm contact profile",
    )
    chasers = {
        key: complete.attitude_tracker.chasers.get(
            key, complete.attitude_tracker.default_chaser
        )
        for key in approach.actual_trajectories
    }
    environment = NonlinearEnvironment(
        model,
        target_mass_kg=design.target_mass_kg,
        chasers=chasers,
    )
    attitude_observer = PastNavigationAttitudeObserver(
        approach, model=model, clock=clock
    )
    contact_observer = BiasedContactObserver()
    from orbexa.mission.contact.boundary import TerminalContactBoundary

    contact_boundary = TerminalContactBoundary.from_approach(
        approach,
        clock,
        installed_fuel_kg={key: bus.fuel_kg for key, bus in chasers.items()},
        orientation_gate_rad=complete.capture_options.max_orientation_error_rad,
        spin_gate_rad_s=complete.capture_options.max_spin_error_rad_s,
    )
    result = complete.complete(
        approach,
        capture_truth=capture_truth,
        contact_feedback=contact_observer,
        contact_environment=environment,
        attitude_observations=attitude_observer,
        contact_initial_enclosure=contact_boundary,
    )
    audit = {
        "method": "nonlinear-actual-boundary-physical-completion-v1",
        "source_approach_sha256": semantic_sha256(vars(approach)),
        "environment": environment.as_dict(),
        "arrival_verification": arrival_verification,
        "environment_rhs_calls": environment.calls,
        "attitude_observations": attitude_observer.as_dict(),
        "contact_observations": contact_observer.as_dict(),
        "capture_truth": plain(capture_truth),
        "admission": {
            "position_enclosure_m": 0.04,
            "relative_speed_m_s": 0.01,
            "orientation_rad": 0.01,
            "spin_error_rad_s": 0.001,
            "arm_reach_m": design.arm_reach_m,
        },
        "scope": "Simulated nonlinear continuation with explicit sensors and retained physical gates; separate attitude replay and representative rigid compliant contact, no hardware or flight qualification",
    }
    return replace(result, completion_audit=audit)
