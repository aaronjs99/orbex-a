"""coordinator.py: Compose a recorded physical approach with attitude, latch and disposal stages.

The approach remains the nonlinear ADTMPC simulation. Rotational replay is a
separate bounded-actuator model. Translation propellant is conservatively
debited using a continuously enclosed orbital clock, rather than silently
starting capture with full tanks. Stage failures retain the preceding record.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import os
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, replace
from functools import partial
from pathlib import Path

from orbexa.common.computation import compute_directly
from orbexa.common.io.data import save_data
from orbexa.common.serialization import file_digest
from orbexa.evidence.records.lifecycle import MissionLifecycleStore
from orbexa.evidence.records.results import ADTMPCMissionResult
from orbexa.mission.approach.physical.attitude import (
    ChaserAttitudeResult,
    ChaserAttitudeTracker,
)
from orbexa.mission.attached.assembly.model import positive
from orbexa.mission.attached.propulsion import ThrusterSystem
from orbexa.mission.contact.capture import (
    CaptureModel,
    CaptureOptions,
    ChaserPhysicalProperties,
    TargetPhysicalProperties,
)
from orbexa.mission.contact.simulator import FiniteContactOptions
from orbexa.mission.lifecycle.accounting import NonlinearPropellantBudget
from orbexa.mission.lifecycle.stages import (
    MissionLifecycle,
    MissionLifecycleResult,
)

COMPLETE_MISSION_SCHEMA = "orbexa.complete-mission.v2"


def bind_approach_body_geometry(approach, chasers, default_chaser) -> dict:
    """Bind physical bus envelopes to the geometry used during free flight.

    A smaller known spherical body inherits exclusion of a larger enclosing
    sphere. A capture-endpoint check cannot retrospectively qualify a larger
    bus throughout an approach that used a smaller body or a point mass.
    """
    scenario = approach.metadata.get("scenario", {})
    if (
        not isinstance(scenario, Mapping)
        or scenario.get("tracked_reference_point") != "chaser_center_of_mass"
    ):
        raise ValueError(
            "Physical completion requires a recorded chaser center-of-mass approach reference"
        )
    value = scenario.get("chaser_body_bounding_radius_m")
    if value is None:
        raise ValueError(
            "Approach did not declare its free-flight chaser body envelope"
        )
    envelopes = {
        "sampled_safety_body_radius_m": positive(
            value, "Recorded approach body radius", allow_zero=True
        )
    }
    continuous = approach.metadata.get("continuous_execution_certificate")
    if continuous is not None:
        if not isinstance(continuous, Mapping) or "body_radius_m" not in continuous:
            raise ValueError(
                "Continuous approach safety record lacks its physical body envelope"
            )
        envelopes["continuous_safety_body_radius_m"] = positive(
            continuous["body_radius_m"],
            "Continuous approach body radius",
            allow_zero=True,
        )
    radius = min(envelopes.values())
    ids = tuple(approach.actual_trajectories)
    if not ids or set(chasers) - set(ids):
        raise ValueError("Physical bus properties must name the recorded fleet")
    body_radii = {}
    for key in ids:
        properties = chasers.get(key, default_chaser)
        if not isinstance(properties, ChaserPhysicalProperties):
            raise ValueError(  # noqa: TRY004 - refused input is a ValueError
                f"{key}: physical bus properties must be ChaserPhysicalProperties"
            )
        body_radius = properties.body_radius_m
        if body_radius > radius:
            raise ValueError(
                f"{key}: physical bus radius exceeds the body envelope used during approach"
            )
        body_radii[key] = body_radius
    return dict(
        **envelopes,
        binding_body_radius_m=radius,
        physical_body_radii_m=body_radii,
        required_enclosing_radii_m=dict(body_radii),
        reference_interpretation="chaser_center_of_mass",
        scope="Known spherical bus bodies are enclosed by every recorded approach body envelope; capture gates still apply",
    )


@dataclass(frozen=True)
class CompleteMissionOptions:
    """Representative vehicle limits, with an explicit approach input bound.

    ``input_component_bound`` bounds every actual held translational command
    in m/rad², including ancillary feedback. It is a caller declaration; a
    sparse history of nominal inputs cannot establish that bound.
    """

    input_component_bound: float
    translation_force_n: float = 10.0
    specific_impulse_s: float = 300.0
    target_mass_kg: float = 1000.0
    finite_contact: FiniteContactOptions = field(default_factory=FiniteContactOptions)

    def __post_init__(self):
        """Require positive limits and an explicit FiniteContactOptions.

        Raises TypeError when finite_contact is not a FiniteContactOptions.
        """
        for name in (
            "input_component_bound",
            "translation_force_n",
            "specific_impulse_s",
            "target_mass_kg",
        ):
            object.__setattr__(self, name, positive(getattr(self, name), name))
        if not isinstance(self.finite_contact, FiniteContactOptions):
            raise TypeError("finite_contact must be explicit FiniteContactOptions")


@dataclass(frozen=True)
class CompleteMissionResult:
    """Outcome of a physical completion run with the records it produced.

    The stage fields stay None for stages that were not reached.
    """

    success: bool
    message: str
    approach: ADTMPCMissionResult
    translation_budget: NonlinearPropellantBudget | None = None
    attitude: ChaserAttitudeResult | None = None
    lifecycle: MissionLifecycleResult | None = None
    assumptions: tuple[str, ...] = field(
        default_factory=lambda: (
            "Approach translation, free-bus attitude replay and post-latch assembly dynamics use their separately declared models.",
            "Free-bus translation and torque couples are decoupled; exhaust is unobstructed and the gripper is stowed until capture.",
            "Finite compliant capture uses declared pad properties and explicit contact feedback; mechanism material strength and atmospheric demise are not qualified.",
        )
    )
    geometry_binding: dict | None = None
    completion_audit: dict | None = None

    def to_dict(self):
        """Return the result as a dict with per-stage success flags and record paths."""
        failed_stage = (
            None if self.lifecycle is None else self.lifecycle.failure.get("stage")
        )
        return {
            "success": self.success,
            "message": self.message,
            "stages": {
                "approach": bool(
                    self.approach.success
                    and self.approach.metadata.get("mission_complete", False)
                ),
                "chaser_attitude": None
                if self.attitude is None
                else self.attitude.success,
                "attachment": None
                if self.lifecycle is None
                else self.lifecycle.capture.success,
                "detumbling": False
                if failed_stage == "detumbling"
                else None
                if self.lifecycle is None or self.lifecycle.detumbling is None
                else self.lifecycle.detumbling.success,
                "deorbit": False
                if failed_stage == "deorbit"
                else None
                if self.lifecycle is None or self.lifecycle.deorbit is None
                else self.lifecycle.deorbit.success,
            },
            "translation_budget": None
            if self.translation_budget is None
            else self.translation_budget.to_dict(),
            "geometry_binding": self.geometry_binding,
            "completion_audit": self.completion_audit,
            "assumptions": list(self.assumptions),
            "records": {
                "chaser_attitude": None
                if self.attitude is None
                else "chaser_attitude.json",
                "lifecycle": None if self.lifecycle is None else "lifecycle_data.json",
            },
        }


class CompleteMissionRunner:
    """One orchestration boundary with independently injectable stage models.

    It never replaces an unsuccessful approach or attitude gate with an
    idealized successful state.
    """

    def __init__(
        self,
        *,
        options: CompleteMissionOptions,
        translation_accountant,
        attitude_tracker: ChaserAttitudeTracker | None = None,
        capture_options: CaptureOptions | None = None,
        detumbling=None,
        deorbit=None,
        propulsion_factory: Callable | None = None,
        stage_sink: Callable[[str, object], None] | None = None,
        sensing=None,
        compute=compute_directly,
    ):
        """Store the stage models, using defaults for those not supplied.

        sensing optionally declares the AssemblySensorBounds of the attached stages.
        compute calls the expensive steps of these stages (``common.computation``).

        translation_accountant supplies ``translation_budget``, the force (N) and
        fuel (kg) debit of the approach.
        """
        self.options = options
        self.translation_accountant = translation_accountant
        self.attitude_tracker = attitude_tracker or ChaserAttitudeTracker()
        self.capture_options = capture_options or CaptureOptions()
        self.detumbling, self.deorbit = detumbling, deorbit
        self.propulsion_factory = propulsion_factory or partial(
            ThrusterSystem.for_assembly,
            translation_force_n=options.translation_force_n,
            attitude_force_n=self.attitude_tracker.actuators.nozzle_force_limit_n,
            moment_arm_m=self.attitude_tracker.actuators.moment_arm_m,
            specific_impulse_s=options.specific_impulse_s,
        )
        self.stage_sink = stage_sink
        self.sensing = sensing
        self.compute = compute

    def _record(self, stage, result):
        """Forward a stage result to the stage sink when one is set."""
        if self.stage_sink is not None:
            self.stage_sink(stage, result)

    def complete(
        self,
        approach: ADTMPCMissionResult,
        *,
        capture_truth,
        contact_feedback,
        contact_environment,
        attitude_observations,
        contact_initial_enclosure,
    ) -> CompleteMissionResult:
        """Run the physical stages after an approach and return the result.

        Stages run in order: body-geometry binding, translation budget, attitude
        tracking, then the capture, detumbling and deorbit lifecycle. Each stage
        result is passed to the stage sink. An unsuccessful approach, a rejected
        attitude stage, or a ValueError, RuntimeError, ArithmeticError or
        ImportError yields an unsuccessful result that keeps the records produced
        so far.

        Inputs:
            approach: recorded approach result.
            capture_truth, contact_feedback, contact_environment,
            contact_initial_enclosure: passed to the lifecycle run.
            attitude_observations: callback passed to the attitude tracker.
        """
        if not approach.success or not approach.metadata.get("mission_complete", False):
            return CompleteMissionResult(
                False, f"approach_incomplete: {approach.message}", approach
            )
        budget = attitude = geometry = None
        try:
            geometry = bind_approach_body_geometry(
                approach,
                self.attitude_tracker.chasers,
                self.attitude_tracker.default_chaser,
            )
            budget = self.translation_accountant.translation_budget(
                approach,
                options=self.options,
                attitude_tracker=self.attitude_tracker,
            )
            self._record("translation_budget", budget)
            attitude = self.attitude_tracker.track(
                approach,
                translation_fuel_debit_kg=budget.translation_fuel_debit_kg,
                observation_callback=attitude_observations,
            )
            self._record("chaser_attitude", attitude)
            if not attitude.success:
                return CompleteMissionResult(
                    False,
                    f"chaser_attitude_rejected: {attitude.message}",
                    approach,
                    budget,
                    attitude,
                    geometry_binding=geometry,
                )
            capture_geometry = bind_approach_body_geometry(
                approach,
                attitude.capture_chasers,
                self.attitude_tracker.default_chaser,
            )
            geometry["capture_body_radii_m"] = capture_geometry["physical_body_radii_m"]
            inertia = approach.target.get("inertia_kg_m2")
            if inertia is None:
                raise ValueError("Physical target inertia is required for attachment")
            lifecycle = MissionLifecycle(
                capture=CaptureModel(
                    target=TargetPhysicalProperties(
                        self.options.target_mass_kg, inertia
                    ),
                    chasers=attitude.capture_chasers,
                    default_chaser=self.attitude_tracker.default_chaser,
                    options=self.capture_options,
                    contact_options=replace(
                        self.options.finite_contact,
                        translation_force_n=self.options.translation_force_n,
                        specific_impulse_s=self.options.specific_impulse_s,
                        attitude_nozzle_force_n=self.attitude_tracker.actuators.nozzle_force_limit_n,
                        attitude_moment_arm_m=self.attitude_tracker.actuators.moment_arm_m,
                    ),
                ),
                detumbling=self.detumbling,
                deorbit=self.deorbit,
                propulsion_factory=self.propulsion_factory,
                sensing=self.sensing,
                compute=self.compute,
            ).run(
                approach,
                chaser_attitudes=attitude.final_attitudes,
                capture_truth=capture_truth,
                contact_feedback=contact_feedback,
                contact_environment=contact_environment,
                contact_initial_enclosure=contact_initial_enclosure,
            )
            self._record("lifecycle", lifecycle)
            return CompleteMissionResult(
                lifecycle.success,
                lifecycle.message,
                approach,
                budget,
                attitude,
                lifecycle,
                geometry_binding=geometry,
            )
        except (ValueError, RuntimeError, ArithmeticError, ImportError) as error:
            return CompleteMissionResult(
                False,
                f"physical_completion_rejected: {type(error).__name__}: {error}",
                approach,
                budget,
                attitude,
                geometry_binding=geometry,
            )


class CompleteMissionStore:
    """Atomically record completed stages into a newly reserved directory.

    The lifecycle and the mission summary name the saved approach by its path and
    SHA-256; they do not repeat it.
    """

    filename = "complete_mission.json"

    def __init__(self, output_dir: Path, approach_path: Path):
        """Create the output directory and refer to the saved approach.

        Inputs:
            output_dir: new folder of the stage records.
            approach_path: saved file of the approach that these stages continue.
        Raises FileExistsError if the output directory already exists.
        """
        self.directory = Path(output_dir)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.approach_reference = {
            "path": Path(os.path.relpath(approach_path, self.directory)).as_posix(),
            "sha256": file_digest(approach_path),
        }

    def record(self, stage: str, result):
        """Save one stage result under the output directory.

        Raises OSError when a save fails and ValueError for an unknown stage name.
        """
        if stage == "lifecycle":
            MissionLifecycleStore.save(
                result.to_dict(), self.directory, self.approach_reference
            )
        elif stage in ("translation_budget", "chaser_attitude"):
            if not save_data(self.directory / f"{stage}.json", result.to_dict()):
                raise OSError(f"Could not save {stage} record")
        else:
            raise ValueError(f"Unknown mission stage: {stage}")

    def finish(self, result: CompleteMissionResult) -> Path:
        """Write the complete mission summary and return its path.

        Raises OSError when the file cannot be saved.
        """
        path = self.directory / self.filename
        if not save_data(
            path,
            {
                "schema": COMPLETE_MISSION_SCHEMA,
                "approach": self.approach_reference,
                "result": result.to_dict(),
            },
        ):
            raise OSError("Could not save complete mission summary")
        return path
