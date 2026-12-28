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

    anom_step: float

    orbit: OrbitConfig
    mpc: MPCConfig
    target: TargetConfig
    tube: TubeMPCConfig

    num_chasers: int
    mission: MissionPolicyConfig = field(default_factory=MissionPolicyConfig)
    solver: SolverConfig = field(default_factory=SolverConfig)

    def __post_init__(self) -> None:
        """Validate the scenario-level settings.

        Raises ValueError if num_chasers is not an integer of at least 1 or anom_step
        is not finite and positive.
        """
        _positive_integer(self.num_chasers, "num_chasers")
        if not np.isfinite(self.anom_step) or self.anom_step <= 0:
            raise ValueError("Anomaly step must be finite and positive")

    @classmethod
    def load(cls, path: str | None = None) -> "SimulationConfig":
        """Decode a scenario through the dedicated YAML loader."""
        from orbexa.models.configuration.loader import load_simulation_config

        return load_simulation_config(path, config_type=cls)
