"""stages.py: Reusable qualified-approach → attachment → detumbling → deorbit composition.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import asdict, dataclass, field, is_dataclass
from pathlib import Path

from orbexa.common.computation import compute_directly
from orbexa.common.io.data import save_data
from orbexa.mission.attached.assembly.observation import (
    AssemblySensorBounds,
    BoundedAssemblyObserver,
)
from orbexa.mission.attached.detumbling import DetumblingResult, DetumblingSimulator
from orbexa.mission.attached.disposal.simulator import (
    DeorbitResult,
    DeorbitSimulator,
)
from orbexa.mission.attached.propulsion import ThrusterSystem
from orbexa.mission.contact.capture import CaptureModel, CaptureResult

LIFECYCLE_SCHEMA = "orbexa.physical-mission-lifecycle.v1"


@dataclass(frozen=True)
class MissionLifecycleResult:
    """Outcome of the attachment, detumbling and deorbit stages.

    Stages that were not reached stay None. ``failure`` names the stage that
    raised or exceeded a capacity, when there is one.
    """

    success: bool
    message: str
    approach: dict
    capture: CaptureResult
    detumbling: DetumblingResult | None = None
    deorbit: DeorbitResult | None = None
    propulsion: ThrusterSystem | None = None
    configuration: dict = field(default_factory=dict)
    failure: dict = field(default_factory=dict)

    def to_dict(self):
        """Return the result as a dict with stage records, assembly history and units.

        The assembly history joins the attachment state with the detumbling and
        deorbit records after their initial entries. The dict shares its records with
        the result, because a copy of an Envisat mission needs gigabytes of memory.
        """
        history = []
        if self.capture.state is not None:
            history.append(
                dict(
                    self.capture.assembly.state_record(self.capture.state),
                    phase="attachment",
                )
            )
        if self.detumbling is not None:
            history.extend(
                dict(record, phase="detumbling")
                for record in self.detumbling.history[1:]
            )
        if self.deorbit is not None:
            history.extend(self.deorbit.history[1:])
        return {
            "success": self.success,
            "message": self.message,
            "approach": self.approach,
            "configuration": self.configuration,
            "failure": self.failure,
            "attachment": self.capture.to_dict(),
            "detumbling": None
            if self.detumbling is None
            else self.detumbling.to_dict(),
            "deorbit": None if self.deorbit is None else self.deorbit.to_dict(),
            "propulsion": None
            if self.propulsion is None
            else self.propulsion.to_dict(),
            "assembly_history": history,
            "units": {
                "time": "s",
                "position": "m ECI",
                "velocity": "m/s ECI",
                "angular_velocity": "rad/s body",
                "force": "N body",
                "torque": "N m body",
                "inertia": "kg m^2 body",
                "mass": "kg",
                "quaternion": "xyzw body-to-ECI",
            },
            "scope": "modeled physical capture and controlled orbital delivery to a descending entry interface; no flight qualification or atmospheric demise",
        }


class MissionLifecycle:
    """Inject stage policies independently; stages retain explicit failure results."""

    def __init__(
        self,
        *,
        capture: CaptureModel | None = None,
        detumbling: DetumblingSimulator | None = None,
        deorbit: DeorbitSimulator | None = None,
        propulsion_factory: Callable | None = None,
        sensing: AssemblySensorBounds | None = None,
        compute=compute_directly,
    ):
        """Store the stage models, using defaults for those not supplied.

        ``sensing`` declares the sensors that observe the assembly in detumbling and in
        the deorbit. Without it each stage creates its own default observer.
        ``compute`` calls the expensive steps of both stages (``common.computation``).
        """
        self.capture = capture or CaptureModel()
        self.detumbling = detumbling or DetumblingSimulator()
        self.deorbit = deorbit or DeorbitSimulator()
        self.propulsion_factory = propulsion_factory or ThrusterSystem.for_assembly
        self.sensing = sensing
        self.compute = compute

    def configuration(self):
        """Return the options and policies of each stage as a dict.

        Dataclass policies are recorded with their parameters; other policies are
        recorded by implementation name only.
        """

        def policy(value):
            """Return the implementation name and parameters of a stage policy."""
            return {
                "implementation": f"{type(value).__module__}.{type(value).__qualname__}",
                "parameters": asdict(value)
                if is_dataclass(value)
                else "injected policy; parameters supplied by caller",
            }

        configuration = {
            "capture": {
                "options": asdict(self.capture.options),
                "target_mass_kg": self.capture.target.mass_kg,
                "finite_contact_options": asdict(self.capture.contact_options),
                "target_inertia_kg_m2": self.capture.target.inertia_kg_m2.tolist(),
                "default_chaser": asdict(self.capture.default_chaser),
                "chasers": {
                    key: asdict(value) for key, value in self.capture.chasers.items()
                },
            },
            "detumbling": {
                "options": asdict(self.detumbling.options),
                "policy": policy(self.detumbling.policy),
            },
            "deorbit": {
                "options": asdict(self.deorbit.options),
                "pointing_policy": policy(self.deorbit.pointing_policy),
            },
        }
        if self.sensing is not None:
            configuration["assembly_sensing"] = self.sensing.as_dict()
        if self.deorbit.burn_axis_planner is not None:
            configuration["deorbit"]["burn_axis_planner"] = policy(
                self.deorbit.burn_axis_planner
            )
        if self.deorbit.burn_throttle_planner is not None:
            configuration["deorbit"]["burn_throttle_planner"] = policy(
                self.deorbit.burn_throttle_planner
            )
        return configuration

    def run(
        self,
        approach,
        *,
        capture_truth,
        chaser_attitudes,
        contact_feedback,
        contact_environment,
        contact_initial_enclosure,
    ) -> MissionLifecycleResult:
        """Run attachment, detumbling and deorbit in order and return the result.

        Stops at the first stage that fails. An attachment, propulsion setup,
        detumbling or deorbit exception (ValueError, RuntimeError, ArithmeticError
        or ImportError), an unsuccessful stage result, a missing finite-contact
        report, or allocated nozzle loads above a declared pad capacity yields an
        unsuccessful result that keeps the earlier stage results. When only the load
        audit of a stage raises, the result of that stage is kept too.

        Inputs:
            approach: recorded approach result.
            capture_truth, chaser_attitudes, contact_feedback, contact_environment,
            contact_initial_enclosure: passed to the capture stage.
        """
        configuration = self.configuration()
        expected = (ValueError, RuntimeError, ArithmeticError, ImportError)

        def failure(stage, error, result=None):
            """Return the failure record of ``stage`` for ``error``.

            ``result`` is the stage result whose load audit raised, or None when
            the stage itself raised.
            """
            return {
                "stage": stage,
                "exception_type": type(error).__name__,
                "message": str(error),
                "progress_scope": "Completed preceding stages are retained; the throwing stage supplied no result or committed prefix"
                if result is None
                else "Completed preceding stages and the result of this stage are retained; the load audit of that result raised",
            }

        try:
            attachment = self.capture.capture(
                approach,
                truth=capture_truth,
                chaser_attitudes=chaser_attitudes,
                contact_feedback=contact_feedback,
                contact_environment=contact_environment,
                contact_initial_enclosure=contact_initial_enclosure,
            )
        except expected as error:
            message = f"attachment_exception: {type(error).__name__}: {error}"
            attachment = CaptureResult(
                False,
                message,
                {},
                failure("attachment", error),
                ("No attachment state was produced by the failed capture stage",),
            )
            return MissionLifecycleResult(
                False,
                message,
                dict(vars(approach)),
                attachment,
                configuration=configuration,
                failure=failure("attachment", error),
            )
        if not attachment.success:
            return MissionLifecycleResult(
                False,
                attachment.message,
                dict(vars(approach)),
                attachment,
                configuration=configuration,
            )
        if not attachment.audit.get("finite_contact", {}).get("success"):
            return MissionLifecycleResult(
                False,
                "finite_contact_report_missing",
                dict(vars(approach)),
                attachment,
                configuration=configuration,
            )
        try:
            propulsion = self.propulsion_factory(attachment.assembly)
        except expected as error:
            return MissionLifecycleResult(
                False,
                f"propulsion_setup_rejected: {type(error).__name__}: {error}",
                dict(vars(approach)),
                attachment,
                configuration=configuration,
                failure=failure("propulsion_setup", error),
            )
        observer = (
            None if self.sensing is None else BoundedAssemblyObserver(self.sensing)
        )
        detumbling = None
        try:
            detumbling = self.detumbling.run(
                attachment.assembly,
                attachment.state,
                propulsion,
                observer=observer,
                compute=self.compute,
            )
            loads = attachment.assembly.attachment_history_audit(
                propulsion, detumbling.controls, detumbling.history
            )
            detumbling.audit["attachment_loads"] = loads
            attachment.audit.setdefault("downstream_attachment_loads", {})[
                "detumbling"
            ] = loads
            if not loads["passed"]:
                return MissionLifecycleResult(
                    False,
                    "detumbling_attachment_capacity_exceeded",
                    dict(vars(approach)),
                    attachment,
                    detumbling,
                    propulsion=propulsion,
                    configuration=configuration,
                    failure={
                        "stage": "detumbling",
                        "message": "Actual allocated nozzle loads exceed a declared pad capacity",
                    },
                )
        except expected as error:
            cause = "exception" if detumbling is None else "attachment_audit_exception"
            return MissionLifecycleResult(
                False,
                f"detumbling_{cause}: {type(error).__name__}: {error}",
                dict(vars(approach)),
                attachment,
                detumbling,
                propulsion=propulsion,
                configuration=configuration,
                failure=failure("detumbling", error, detumbling),
            )
        if not detumbling.success:
            return MissionLifecycleResult(
                False,
                detumbling.message,
                dict(vars(approach)),
                attachment,
                detumbling,
                propulsion=propulsion,
                configuration=configuration,
            )
        deorbit = None
        try:
            deorbit = self.deorbit.run(
                attachment.assembly,
                detumbling.final_state,
                propulsion,
                observer=observer,
                compute=self.compute,
            )
            loads = attachment.assembly.attachment_history_audit(
                propulsion, deorbit.controls, deorbit.history
            )
            deorbit.audit["attachment_loads"] = loads
            attachment.audit.setdefault("downstream_attachment_loads", {})[
                "deorbit"
            ] = loads
            if not loads["passed"]:
                return MissionLifecycleResult(
                    False,
                    "deorbit_attachment_capacity_exceeded",
                    dict(vars(approach)),
                    attachment,
                    detumbling,
                    deorbit,
                    propulsion,
                    configuration,
                    failure={
                        "stage": "deorbit",
                        "message": "Actual allocated nozzle loads exceed a declared pad capacity",
                    },
                )
        except expected as error:
            cause = "exception" if deorbit is None else "attachment_audit_exception"
            return MissionLifecycleResult(
                False,
                f"deorbit_{cause}: {type(error).__name__}: {error}",
                dict(vars(approach)),
                attachment,
                detumbling,
                deorbit,
                propulsion=propulsion,
                configuration=configuration,
                failure=failure("deorbit", error, deorbit),
            )
        return MissionLifecycleResult(
            deorbit.success,
            deorbit.message,
            dict(vars(approach)),
            attachment,
            detumbling,
            deorbit,
            propulsion,
            configuration,
        )


class MissionLifecycleStore:
    """Write the lifecycle record file."""

    filename = "lifecycle_data.json"

    @staticmethod
    def save(result: MissionLifecycleResult, output_dir: Path) -> Path:
        """Write the result to lifecycle_data.json under ``output_dir``.

        Outputs:
            Path of the file. Raises OSError when the save fails.
        """
        path = Path(output_dir) / MissionLifecycleStore.filename
        path.parent.mkdir(parents=True, exist_ok=True)
        if not save_data(
            path, {"schema": LIFECYCLE_SCHEMA, "result": result.to_dict()}
        ):
            raise OSError(f"Could not save mission lifecycle to {path}")
        return path
