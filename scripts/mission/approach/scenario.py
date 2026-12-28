# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu, Brett T. Lopez                *
# * Contact: {aaronjs, btlopez}@ucla.edu                    *
# *                                                         *
# ***********************************************************/

"""scenario.py: Explicit dependencies and policy services for a coupled tube mission.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
import json
from collections.abc import Callable
from typing import TYPE_CHECKING, Any, Protocol

from orbexa.estimation.adaptation.belief import ParameterBelief
from orbexa.mission.approach.safety import MissionSafety
from orbexa.models.configuration.model import SimulationConfig
from orbexa.models.dynamics.parameters import OrbitalPlantTruth

if TYPE_CHECKING:
    from orbexa.models.targets.contracts import TargetGeometry


class CoupledController(Protocol):
    """Protocol for a coupled controller with a solver_backend name and solve_step."""

    solver_backend: str

    def solve_step(self, **kwargs: Any) -> Any:
        """Solve one coupled MPC step and return the solver result."""
        ...


class ControllerFactory(Protocol):
    """Protocol for a callable that builds a CoupledController."""

    def __call__(
        self, *, solver_backend: str, solver_config: dict[str, Any]
    ) -> CoupledController:
        """Return a controller for the given solver backend and solver options."""
        ...


def default_controller_factory(
    *, solver_backend: str, solver_config: dict[str, Any]
) -> CoupledController:
    """Return an MPCController for the backend, imported only when called."""
    from orbexa.solvers.controller import MPCController

    return MPCController(solver_backend=solver_backend, solver_config=solver_config)


class MissionScenario:
    """Compose supported truth, target, fleet, reference, safety and estimator dependencies.

    Controller construction is deferred until execution. An injected factory
    receives the backend declared in the configuration and cannot silently select
    another one. Custom targets retain responsibility for supplying
    geometry and collision data supported by that formulation.
    """

    def __init__(
        self,
        *,
        target: TargetGeometry,
        fleet,
        reference,
        config: SimulationConfig | None = None,
        truth: OrbitalPlantTruth | None = None,
        safety: MissionSafety | None = None,
        controller_factory: ControllerFactory | None = None,
        initial_belief: ParameterBelief | None = None,
        progress_sink: Callable[[dict[str, Any]], None] | None = None,
        vehicle_design: dict[str, Any] | None = None,
        adaptation_mode: str = "adaptive",
    ):
        """Store the mission dependencies, building defaults for omitted ones.

        fleet and reference are the CompositeDeploymentFleet and the
        CompositeDeploymentPolicy of one deployment. Defaults are
        SimulationConfig.load(), the plant truth from config, MissionSafety and
        default_controller_factory.
        Raises ValueError if adaptation_mode is not "adaptive" or "frozen", if a
        reference-orbit target lacks a matching reference clock or the plant's
        time_periapsis is not zero, or if a physical target clock disagrees with the
        plant truth or the zero anomaly origin.
        Raises TypeError if initial_belief, progress_sink or vehicle_design have the
        wrong type.
        """
        self.config = config if config is not None else SimulationConfig.load()
        self.truth = (
            truth if truth is not None else OrbitalPlantTruth.from_config(self.config)
        )
        if initial_belief is not None and not isinstance(
            initial_belief, ParameterBelief
        ):
            raise TypeError("initial_belief must be a ParameterBelief")
        # Copying also validates a caller-mutated belief. No plant value is used
        # to recenter or enlarge an explicitly supplied controller prior.
        self.initial_belief = None if initial_belief is None else initial_belief.copy()
        if adaptation_mode not in ("adaptive", "frozen"):
            raise ValueError("adaptation_mode must be 'adaptive' or 'frozen'")
        self.adaptation_mode = adaptation_mode
        if progress_sink is not None and not callable(progress_sink):
            raise TypeError("progress_sink must be callable")
        # Observation happens only at shared committed endpoints. It cannot
        # replace a controller, alter a proposed input or admit an interval.
        self.progress_sink = progress_sink
        self.target = target
        if (
            getattr(self.target, "reference_frame_id", None)
            == "reference-orbit-frame-v1"
        ):
            clock = getattr(self.target, "reference_clock", None)
            if (
                clock is None
                or clock.as_dict().get("frame") != self.target.reference_frame_id
            ):
                raise ValueError(
                    "A nonlinear target preview requires its immutable scheduled reference clock"
                )
            if self.truth.time_periapsis != 0.0:
                raise ValueError(
                    "The reference clock requires orbit.time_periapsis = 0 (perigee at q = 0)"
                )
        elif callable(getattr(self.target, "anomaly_clock", None)):
            for name in ("eccentricity", "alpha", "mu", "semi_major_axis"):
                if not hasattr(self.target, name) or float(
                    getattr(self.target, name)
                ) != float(getattr(self.truth, name)):
                    raise ValueError(
                        f"Physical target clock {name} must match the translational plant truth"
                    )
            if self.truth.time_periapsis != 0.0:
                raise ValueError(
                    "The physical target clock currently requires the declared zero anomaly origin"
                )
        self.vehicle_design = copy.deepcopy(vehicle_design)
        if self.vehicle_design is not None:
            if not isinstance(self.vehicle_design, dict):
                raise TypeError(
                    "vehicle_design must be explicit JSON-compatible metadata"
                )
            json.dumps(self.vehicle_design, allow_nan=False)
        self.fleet = fleet
        self.reference = reference
        self.safety = (
            safety if safety is not None else MissionSafety(self.config, self.target)
        )
        self.controller_factory = (
            controller_factory
            if controller_factory is not None
            else default_controller_factory
        )

    @property
    def solver_backend(self) -> str:
        """Return the declared backend of the tube program."""
        return self.config.solver.backend

    @property
    def solver_id(self) -> str:
        """Return the name of the backend and its optimizer in the records."""
        return f"{self.solver_backend}-ipopt"

    def scenario_metadata(self) -> dict[str, Any]:
        """Record optional scenario policy without coupling the recorder to it."""
        metadata = {
            **self.reference.scenario_metadata(),
            "tracked_reference_point": "chaser_center_of_mass",
            "belief_update_mode": self.adaptation_mode,
            "chaser_body_bounding_radius_m": self.safety.chaser_body_radius,
        }
        if self.vehicle_design is not None:
            metadata["vehicle_design"] = copy.deepcopy(self.vehicle_design)
        return metadata

    def require_coupled_execution(self) -> None:
        """Raise ValueError unless the scenario supports coupled ADTMPC execution.

        Requires tube.run_tube enabled, every actuation step count equal to one, and
        docking goals with room for the chaser body in front of the target components.
        """
        if not self.config.tube.run_tube:
            raise ValueError(
                "ADTMPC missions require tube.run_tube=True; use MPCController for ordinary MPC"
            )
        if any(count != 1 for count in self.config.mpc.actuation_steps.values()):
            raise ValueError(
                "Coupled ADTMPC replans every outer interval; actuation_steps must be one"
            )
        for chaser in self.fleet.chasers(
            "single" if self.config.num_chasers == 1 else "multi"
        ):
            margin = self.target.geometry.signed_distance(chaser.docking_point_body)
            if (
                margin
                <= self.config.mission.target_barrier_clearance
                + self.safety.chaser_body_radius
            ):
                raise ValueError(
                    "Assigned spacecraft COM goals leave no finite-body component clearance"
                )

    def create_controller(self) -> CoupledController:
        """Return a controller from the factory, built with the declared backend.

        Raises ValueError if require_coupled_execution fails or the controller does
        not report that backend.
        """
        self.require_coupled_execution()
        controller = self.controller_factory(
            solver_backend=self.solver_backend,
            solver_config=self.config.solver.options(),
        )
        if getattr(controller, "solver_backend", None) != self.solver_backend:
            raise ValueError(
                "The coupled controller factory must retain the declared solver backend"
            )
        return controller
