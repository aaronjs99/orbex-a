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


def _refuse_unknown(data: dict, config_type) -> None:
    """Raise ValueError naming every setting that no configuration field holds.

    Without this a misspelled optional setting would silently keep its default.
    """
    names = {field.name for field in fields(config_type)}
    unknown = [key for key in data if key not in names]
    for section, section_type in _SECTIONS.items():
        names = {field.name for field in fields(section_type)}
        unknown += [
            f"{section}.{key}"
            for key in data.get(section) or {}
            if key not in names and f"{section}.{key}" not in _ALIASES
        ]
    if unknown:
        raise ValueError(f"Unknown configuration settings: {', '.join(unknown)}")


def _number(data: dict, path: str, default: float | None = None) -> float:
    """Return the setting at a dotted path such as "orbit.mu" as a float.

    Raises KeyError if the setting is absent and has no default, or ValueError
    naming the path if its value is not a number.
    """
    *sections, key = path.split(".")
    for section in sections:
        data = data[section] or {}
    return _float(data[key] if default is None else data.get(key, default), path)


def load_simulation_config(path: str | None = None, *, config_type=None):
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

    _refuse_unknown(data, cls)
    orbit_data = data["orbit"] or {}
    orbit_config = OrbitConfig(
        mu=_number(data, "orbit.mu"),
        semi_major_axis=_number(data, "orbit.semi_major_axis"),
        eccentricity=_number(data, "orbit.eccentricity"),
        time_periapsis=_number(data, "orbit.time_periapsis"),
        initial_conditions=orbit_data["initial_conditions"],
        central_body_radius=_number(data, "orbit.central_body_radius", 0.0),
        **{
            name: _number(data, f"orbit.{name if name in orbit_data else alias}", 0.0)
            for name, alias in (("target_drag", "alpha"), ("chaser_drag", "beta"))
        },
    )

    mpc_data = data["mpc"] or {}
    mpc_config = MPCConfig(
        horizon_steps=mpc_data["horizon_steps"],
        actuation_steps=mpc_data["actuation_steps"],
        state_bounds=mpc_data["state_bounds"],
        input_bounds=mpc_data["input_bounds"],
        min_chaser_separation=_number(data, "mpc.min_chaser_separation", 0.35),
        Q=mpc_data.get("Q", np.eye(6)),
        R=mpc_data.get("R", np.eye(3) * 1e-4),
        terminal_cost_enabled=mpc_data.get("terminal_cost_enabled", True),
        reference_preview_enabled=mpc_data.get("reference_preview_enabled", True),
        docking_position_tolerance=_number(
            data, "mpc.docking_position_tolerance", 0.002
        ),
        docking_velocity_tolerance=_number(
            data, "mpc.docking_velocity_tolerance", 0.08
        ),
        terminal_dwell_updates=mpc_data.get("terminal_dwell_updates", 5),
    )

    target_data = data["target"] or {}
    target_config = TargetConfig(
        initial_orientation=target_data["initial_orientation"],
        initial_angular_velocity=target_data["initial_angular_velocity"],
        inertia=target_data["inertia"],
        shape=target_data["shape"],
        center=target_data["center"],
        limits=target_data["limits"],
        tolerance=_number(data, "target.tolerance", 0.0),
        docking_standoff=_number(data, "target.docking_standoff", 0.12),
        assignment_strategy=target_data.get(
            "assignment_strategy", "cylinder_side_approach_hungarian"
        ),
    )

    tube_data = data["tube"] or {}
    tube_config = TubeMPCConfig(
        run_tube=tube_data["run_tube"],
        bandwidth_0=tube_data["bandwidth_0"],
        boundary_layer_0=tube_data["boundary_layer_0"],
        sliding_gains=tube_data["sliding_gains"],
        bandwidth_range={
            key: _number(data, f"tube.bandwidth_range.{key}")
            for key in ("lower", "upper")
        },
        feedback_substeps=tube_data.get("feedback_substeps", 32),
        bandwidth_rate_limit=_number(data, "tube.bandwidth_rate_limit", 1500.0),
        bandwidth_weight=_number(data, "tube.bandwidth_weight", 1.0e-7),
        tube_weight=_number(data, "tube.tube_weight", 10.0),
        numerical_reserve=_number(data, "tube.numerical_reserve", 1.0e-5),
    )

    config = cls(
        seed=data["seed"],
        anom_step=_number(data, "anom_step"),
        total_anom=_number(data, "total_anom"),
        num_update_steps=data["num_update_steps"],
        num_chasers=data["num_chasers"],
        orbit=orbit_config,
        mpc=mpc_config,
        target=target_config,
        tube=tube_config,
        mission=MissionPolicyConfig(
            **{
                key: _number(data, f"mission.{key}")
                for key in data.get("mission") or {}
            }
        ),
        solver=SolverConfig(**(data.get("solver") or {})),
    )
    logger.info(f"Configuration loaded successfully from {path}")
    return config
