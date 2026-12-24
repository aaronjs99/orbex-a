"""loader.py: YAML decoding into structured configuration, loaded on demand.

Copyright: Aaron John Sabu
"""

import logging
from dataclasses import fields

import numpy as np
from orbexa.common.io.configuration import load_config
from orbexa.common.layout import default_config_path
from orbexa.models.configuration.types import (
    MissionPolicyConfig,
    MPCConfig,
    OrbitConfig,
    SolverConfig,
    TargetConfig,
    TubeMPCConfig,
    _float,
)

logger = logging.getLogger(__name__)

_SECTIONS = {
    "orbit": OrbitConfig,
    "mpc": MPCConfig,
    "target": TargetConfig,
    "tube": TubeMPCConfig,
    "mission": MissionPolicyConfig,
    "solver": SolverConfig,
}
_ALIASES = {"orbit.alpha", "orbit.beta"}


class ScenarioDecoder:
    """The settings of one scenario file as configuration objects, one per section."""

    def __init__(self, data: dict):
        """Hold the decoded YAML mapping of a scenario."""
        self.data = data

    def refuse_unknown(self, config_type) -> None:
        """Raise ValueError naming every setting that no configuration field holds.

        Without this a misspelled optional setting would silently keep its default.
        """
        names = {field.name for field in fields(config_type)}
        unknown = [key for key in self.data if key not in names]
        for section, section_type in _SECTIONS.items():
            names = {field.name for field in fields(section_type)}
            unknown += [
                f"{section}.{key}"
                for key in self.data.get(section) or {}
                if key not in names and f"{section}.{key}" not in _ALIASES
            ]
        if unknown:
            raise ValueError(f"Unknown configuration settings: {', '.join(unknown)}")

    def number(self, path: str, default: float | None = None) -> float:
        """Return the setting at a dotted path such as "orbit.mu" as a float.

        Raises KeyError if the setting is absent and has no default, or ValueError
        naming the path if its value is not a number.
        """
        *sections, key = path.split(".")
        data = self.data
        for section in sections:
            data = data[section] or {}
        return _float(data[key] if default is None else data.get(key, default), path)

    def orbit(self) -> OrbitConfig:
        """Return the orbit section; the drag settings also accept alpha and beta."""
        section = self.data["orbit"] or {}
        return OrbitConfig(
            mu=self.number("orbit.mu"),
            semi_major_axis=self.number("orbit.semi_major_axis"),
            eccentricity=self.number("orbit.eccentricity"),
            time_periapsis=self.number("orbit.time_periapsis"),
            initial_conditions=section["initial_conditions"],
            central_body_radius=self.number("orbit.central_body_radius", 0.0),
            **{
                name: self.number(f"orbit.{name if name in section else alias}", 0.0)
                for name, alias in (("target_drag", "alpha"), ("chaser_drag", "beta"))
            },
        )

    def mpc(self) -> MPCConfig:
        """Return the controller section."""
        section = self.data["mpc"] or {}
        return MPCConfig(
            horizon_steps=section["horizon_steps"],
            actuation_steps=section["actuation_steps"],
            state_bounds=section["state_bounds"],
            input_bounds=section["input_bounds"],
            min_chaser_separation=self.number("mpc.min_chaser_separation", 0.35),
            Q=section.get("Q", np.eye(6)),
            R=section.get("R", np.eye(3) * 1e-4),
            terminal_cost_enabled=section.get("terminal_cost_enabled", True),
            reference_preview_enabled=section.get("reference_preview_enabled", True),
            docking_position_tolerance=self.number(
                "mpc.docking_position_tolerance", 0.002
            ),
            docking_velocity_tolerance=self.number(
                "mpc.docking_velocity_tolerance", 0.08
            ),
            terminal_dwell_updates=section.get("terminal_dwell_updates", 5),
        )

    def target(self) -> TargetConfig:
        """Return the target section."""
        section = self.data["target"] or {}
        return TargetConfig(
            initial_orientation=section["initial_orientation"],
            initial_angular_velocity=section["initial_angular_velocity"],
            inertia=section["inertia"],
            shape=section["shape"],
            center=section["center"],
            limits=section["limits"],
            tolerance=self.number("target.tolerance", 0.0),
            docking_standoff=self.number("target.docking_standoff", 0.12),
            assignment_strategy=section.get(
                "assignment_strategy", "cylinder_side_approach_hungarian"
            ),
        )

    def tube(self) -> TubeMPCConfig:
        """Return the tube section."""
        section = self.data["tube"] or {}
        return TubeMPCConfig(
            run_tube=section["run_tube"],
            bandwidth_0=section["bandwidth_0"],
            boundary_layer_0=section["boundary_layer_0"],
            sliding_gains=section["sliding_gains"],
            bandwidth_range={
                key: self.number(f"tube.bandwidth_range.{key}")
                for key in ("lower", "upper")
            },
            feedback_substeps=section.get("feedback_substeps", 32),
            bandwidth_rate_limit=self.number("tube.bandwidth_rate_limit", 1500.0),
            bandwidth_weight=self.number("tube.bandwidth_weight", 1.0e-7),
            tube_weight=self.number("tube.tube_weight", 10.0),
            numerical_reserve=self.number("tube.numerical_reserve", 1.0e-5),
        )

    def mission(self) -> MissionPolicyConfig:
        """Return the mission section; absent settings keep their defaults."""
        return MissionPolicyConfig(
            **{
                key: self.number(f"mission.{key}")
                for key in self.data.get("mission") or {}
            }
        )

    def solver(self) -> SolverConfig:
        """Return the solver section; absent settings keep their defaults."""
        return SolverConfig(**(self.data.get("solver") or {}))


class SimulationConfigLoader:
    """Read a scenario file into a simulation configuration."""

    def __call__(self, path: str | None = None, *, config_type=None):
        """Decode a scenario into the supplied simulation configuration class.

        Raises ValueError if the file has no content, a setting is unknown or a value is
        invalid, and KeyError if a required setting is absent.
        """
        from orbexa.models.configuration.model import SimulationConfig

        cls = config_type or SimulationConfig
        logger.debug(f"Loading configuration from {path}")
        if path is None:
            path = default_config_path()
        data = load_config(path)
        if data is None:
            logger.error(f"Failed to load configuration from {path}")
            raise ValueError(f"Failed to load configuration from {path}")

        scenario = ScenarioDecoder(data)
        scenario.refuse_unknown(cls)
        sections = {
            "orbit": scenario.orbit(),
            "mpc": scenario.mpc(),
            "target": scenario.target(),
            "tube": scenario.tube(),
        }
        config = cls(
            seed=data["seed"],
            anom_step=scenario.number("anom_step"),
            total_anom=scenario.number("total_anom"),
            num_update_steps=data["num_update_steps"],
            num_chasers=data["num_chasers"],
            **sections,
            mission=scenario.mission(),
            solver=scenario.solver(),
        )
        logger.info(f"Configuration loaded successfully from {path}")
        return config


load_simulation_config = SimulationConfigLoader()
