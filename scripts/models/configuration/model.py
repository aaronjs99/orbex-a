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

"""model.py: Simulation configuration composition and stable public model exports.

Copyright: Aaron John Sabu
"""

from dataclasses import dataclass, field

import numpy as np
from orbexa.models.configuration.types import (
    MissionPolicyConfig,
    MPCConfig,
    OrbitConfig,
    SolverConfig,
    TargetConfig,
    TubeMPCConfig,
    _positive_integer,
)


@dataclass
class SimulationConfig:
    """Main simulation configuration."""

    seed: int
    anom_step: float
    total_anom: float
    num_update_steps: int

    orbit: OrbitConfig
    mpc: MPCConfig
    target: TargetConfig
    tube: TubeMPCConfig

    num_chasers: int
    mission: MissionPolicyConfig = field(default_factory=MissionPolicyConfig)
    solver: SolverConfig = field(default_factory=SolverConfig)

    def __post_init__(self) -> None:
        """Validate the scenario-level settings.

        Raises ValueError if seed is not an integer of at least 0, num_chasers or
        num_update_steps is not an integer of at least 1, or anom_step or total_anom
        is not finite and positive.
        """
        _positive_integer(self.seed, "seed", 0)
        _positive_integer(self.num_chasers, "num_chasers")
        _positive_integer(self.num_update_steps, "num_update_steps")
        if any(
            not np.isfinite(value) or value <= 0
            for value in (self.anom_step, self.total_anom)
        ):
            raise ValueError(
                "Anomaly step and total anomaly must be finite and positive"
            )

    @property
    def iter_anomaly(self) -> float:
        """Return the anomaly span of one update, num_update_steps * anom_step."""
        return self.num_update_steps * self.anom_step

    @classmethod
    def load(cls, path: str | None = None) -> "SimulationConfig":
        """Decode a scenario through the dedicated YAML loader."""
        from orbexa.models.configuration.loader import load_simulation_config

        return load_simulation_config(path, config_type=cls)
