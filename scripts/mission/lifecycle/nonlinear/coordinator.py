"""coordinator.py: Physical continuation of an authenticated sensed nonlinear approach.

The adapter uses the executed Cartesian endpoint and the commanded reference
clock. It never reconstructs a Carter-Humi ephemeris or fuel history. Sensor
callbacks are declared synthetic realizations; rotational replay stays decoupled.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from orbexa.common.computation import compute_directly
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


class NonlinearCompletion:
    """The stages after one successful nonlinear approach, with its declared vehicle."""

    # Admission limits of the contact stage.
    POSITION_ENCLOSURE_M = 0.04
    RELATIVE_SPEED_M_S = 0.01
    ORIENTATION_RAD = 0.01
    SPIN_ERROR_RAD_S = 0.001

    def __init__(self, approach, runner, hold_records):
        """Hold the approach, its runner and its full admitted hold journal."""
        self.approach, self.runner = approach, runner
        self.hold_records = hold_records
        self.model, self.clock = runner.truth_model, runner.clock
        self.design = runner.design

    def run(self, stage_sink=None, compute=compute_directly):
        """Verify the approach, run the later stages and return them with their audit."""
        approach, model, clock = self.approach, self.model, self.clock
        _require(
            approach.metadata.get("model_version") == "nonlinear-reference-relative-v1",
            "a saved sensed nonlinear approach is required",
        )
        arrival_verification = verify_nonlinear_arrival(approach, clock=clock)
        _require(
            digest(approach.metadata["scenario"]["vehicle_design"])
            == digest(self.design.as_dict()),
            "declared vehicle differs from the saved approach",
        )
        capture_truth = capture_truth_from_nonlinear(approach, model=model, clock=clock)
        stages = self._stages(stage_sink, compute)
        _require(
            float(approach.metadata["docking_position_tolerance"])
            <= self.POSITION_ENCLOSURE_M + 1e-12,
            "saved whole-position endpoint enclosure exceeds the declared 40 mm contact profile",
        )
        chasers = {
            key: stages.attitude_tracker.chasers.get(
                key, stages.attitude_tracker.default_chaser
            )
            for key in approach.actual_trajectories
        }
        environment = NonlinearEnvironment(
            model,
            target_mass_kg=self.design.target_mass_kg,
            chasers=chasers,
        )
        attitude_observer = PastNavigationAttitudeObserver.from_approach(
            approach, clock=clock
        )
        contact_observer = BiasedContactObserver()
        result = stages.complete(
            approach,
            capture_truth=capture_truth,
            contact_feedback=contact_observer,
            contact_environment=environment,
            attitude_observations=attitude_observer,
            contact_initial_enclosure=self._contact_boundary(chasers, stages),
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
                "position_enclosure_m": self.POSITION_ENCLOSURE_M,
                "relative_speed_m_s": self.RELATIVE_SPEED_M_S,
                "orientation_rad": self.ORIENTATION_RAD,
                "spin_error_rad_s": self.SPIN_ERROR_RAD_S,
                "arm_reach_m": self.design.arm_reach_m,
            },
            "scope": "Simulated nonlinear continuation with explicit sensors and retained physical gates; separate attitude replay and representative rigid compliant contact, no hardware or flight qualification",
        }
        return replace(result, completion_audit=audit)

    def _stages(self, stage_sink, compute):
        """Return the stage runner of the vehicle with the contact admission limits."""
        approach = self.approach
        accountant = NonlinearTranslationAccountant(
            approach,
            model=self.model,
            clock=self.clock,
            hold_records=self.hold_records,
            expected_actuator_id=self.runner.executor.actuator.fingerprint,
            expected_sensor_id=self.runner.options.sensor.fingerprint,
        )
        certificate = approach.metadata["continuous_execution_certificate"]
        bound = max(
            abs(float(value))
            for value in (*certificate["input_lower"], *certificate["input_upper"])
        )
        stages = self.design.completion_runner(
            input_component_bound=float(np.nextafter(bound, np.inf)),
            stage_sink=stage_sink,
            translation_accountant=accountant,
            completion_profile=self.runner.options.completion,
            compute=compute,
        )
        stages.capture_options = replace(
            stages.capture_options,
            arm_reach_m=self.design.arm_reach_m,
            max_relative_speed_m_s=self.RELATIVE_SPEED_M_S,
            max_orientation_error_rad=self.ORIENTATION_RAD,
            max_spin_error_rad_s=self.SPIN_ERROR_RAD_S,
        )
        stages.attitude_tracker.options = replace(
            stages.attitude_tracker.options,
            max_final_orientation_error_rad=self.ORIENTATION_RAD,
            max_final_spin_error_rad_s=self.SPIN_ERROR_RAD_S,
            pointing=ThrustPointingBound.from_record(
                approach.metadata["thrust_pointing"]
            ),
        )
        return stages

    def _contact_boundary(self, chasers, stages):
        """Return the enclosure of the fleet at the start of the contact."""
        from orbexa.mission.contact.boundary import TerminalContactBoundary

        return TerminalContactBoundary.from_approach(
            self.approach,
            self.clock,
            installed_fuel_kg={key: bus.fuel_kg for key, bus in chasers.items()},
            orientation_gate_rad=stages.capture_options.max_orientation_error_rad,
            spin_gate_rad_s=stages.capture_options.max_spin_error_rad_s,
        )


class NonlinearMissionCompleter:
    """Continue a saved approach through attitude, contact and disposal."""

    def __call__(
        self,
        approach,
        nonlinear_runner,
        *,
        hold_records,
        stage_sink=None,
        compute=compute_directly,
    ):
        """Run actual saved approach -> observed attitude -> finite contact -> disposal.

        Incomplete approaches remain incomplete.

        Inputs:
            approach: recorded approach result of ``nonlinear_runner``.
            nonlinear_runner: runner that supplies the truth model, clock and vehicle
                design of the approach.
            hold_records: full admitted hold journal of the approach.
            stage_sink: optional callback receiving each stage result.
            compute: caller of the expensive steps after the capture
                (``common.computation``).

        Outputs:
            CompleteMissionResult with the completion audit. Raises ValueError when the
            endpoint, the vehicle or the journal differs from the saved approach.
        """
        if not approach.success or not approach.metadata.get("mission_complete", False):
            return CompleteMissionResult(
                False, "nonlinear_approach_incomplete: " + approach.message, approach
            )
        return NonlinearCompletion(approach, nonlinear_runner, hold_records).run(
            stage_sink, compute
        )


complete_nonlinear_mission = NonlinearMissionCompleter()
