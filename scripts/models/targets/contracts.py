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

"""contracts.py: Target interface of the approach scenario and its safety service.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, Protocol

import numpy as np

if TYPE_CHECKING:
    from orbexa.models.geometry.composite import SpacecraftGeometry


class TargetGeometry(Protocol):
    """Target operations used by the fleet, reference and safety services.

    An injected implementation must supply collision data supported by the
    selected coupled solver; this interface does not add a new physical model.
    """

    geometry: SpacecraftGeometry
    docking_standoff: float
    bounding_sphere_radius: float

    def orientation_at(self, anom: float) -> np.ndarray:
        """Return the target orientation at anomaly ``anom``."""
        ...

    def angular_velocity_at(self, anom: float) -> np.ndarray:
        """Return the target angular velocity at anomaly ``anom``."""
        ...

    def rotation_matrix_at(self, anom: float) -> np.ndarray:
        """Return the target rotation matrix at anomaly ``anom``."""
        ...

    def docking_state(self, docking_point_body: np.ndarray, anom: float) -> np.ndarray:
        """Return the docking-point state for a body-frame point at ``anom``."""
        ...

    def docking_acceleration(
        self, docking_point_body: np.ndarray, anom: float
    ) -> np.ndarray:
        """Return the docking-point acceleration for a body-frame point at ``anom``."""
        ...

    def collision_params(self, operation: str, anom: float) -> dict[str, Any]:
        """Return the collision parameters for ``operation`` at ``anom``."""
        ...

    def as_dict(self) -> dict[str, Any]:
        """Return the target declaration as a dictionary."""
        ...
