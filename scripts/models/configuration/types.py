"""types.py: Structured numeric and policy configuration contracts.

Copyright: Aaron John Sabu
"""

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from orbexa.common.solver_options import (
    DEFAULT_GEKKO_MAX_MEMORY,
    composite_geometry_mode,
    gekko_memory_exponent,
)


def _positive_integer(value: Any, name: str, minimum: int = 1) -> None:
    """Raise ValueError unless value is a non-bool integer of at least minimum.

    Inputs: name labels the value in the error message.
    """
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, np.integer))
        or value < minimum
    ):
        raise ValueError(f"{name} must be an integer at least {minimum}")


def _float(value: Any, name: str) -> float:
    """Return value as a float.

    A string such as "1e-3" is converted, because YAML reads an exponent without a
    decimal point as a string.

    Inputs: name labels the value in the error message.
    Outputs: raises ValueError if value is a bool or is not a number.
    """
    try:
        if isinstance(value, bool):
            raise TypeError("A bool is not a number")
        return float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a number") from error


def _float_array(value: Any, name: str) -> np.ndarray:
    """Return value as a float array whose entries follow the rule of ``_float``.

    Inputs: name labels the value in the error message.
    Outputs: raises ValueError if an entry is not a number or the rows are uneven.
    """
    entries = np.asarray(value, dtype=object)
    try:
        numbers = [_float(entry, name) for entry in entries.flat]
    except ValueError as error:
        raise ValueError(f"{name} must be a numeric array") from error
    return np.array(numbers, dtype=float).reshape(entries.shape)


def _finite_vector(value: Any, name: str, size: int) -> np.ndarray:
    """Return value as a float array of shape (size,).

    Inputs: name labels the value in the error message.
    Outputs: raises ValueError if the shape differs or an entry is not finite.
    """
    array = _float_array(value, name)
    if array.shape != (size,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain {size} finite values")
    return array


def _bounds_list(
    bounds: list[dict[str, Any]], name: str, size: int, *, finite: bool = False
) -> list[dict[str, float]]:
    """Return a list of lower/upper bound mappings with float entries.

    An unbounded side (missing, None or infinite) is left out of its mapping. Raises
    ValueError unless bounds holds size mappings whose entries are numeric and not
    NaN, with lower <= upper, lower below +inf and upper above -inf, or if finite is
    set and a side is unbounded. name labels the list in the error message.
    """
    if not isinstance(bounds, (list, tuple)) or len(bounds) != size:
        raise ValueError(f"{name} must contain {size} bounds")
    result = []
    for index, bound in enumerate(bounds):
        if not isinstance(bound, dict):
            raise ValueError(f"{name}[{index}] must be a bound mapping")  # noqa: TRY004 - refused input is a ValueError
        if unknown := sorted(set(bound) - {"lower", "upper"}):
            raise ValueError(f"{name}[{index}] has unknown sides: {unknown}")
        low, high = bound.get("lower"), bound.get("upper")
        low = -np.inf if low is None else _float(low, f"{name}[{index}].lower")
        high = np.inf if high is None else _float(high, f"{name}[{index}].upper")
        if not (low <= high and low < np.inf and high > -np.inf):
            raise ValueError(f"{name}[{index}] has invalid ordered bounds")
        if finite and not (np.isfinite(low) and np.isfinite(high)):
            raise ValueError(f"{name}[{index}] must have finite lower and upper bounds")
        sides = (("lower", low), ("upper", high))
        result.append({side: value for side, value in sides if np.isfinite(value)})
    return result


def _as_square_weight_matrix(value: Any, name: str, size: int) -> np.ndarray:
    """Normalize scalar/vector/matrix YAML weights into a square matrix.

    Inputs: name labels the value in the error message.
    """
    arr = _float_array(value, name)
    if arr.ndim == 0:
        return np.eye(size) * float(arr)
    if arr.ndim == 1:
        if arr.shape[0] != size:
            raise ValueError(f"{name} must contain {size} weights, got {arr.shape[0]}")
        return np.diag(arr)
    if arr.shape == (size, size):
        return arr
    raise ValueError(
        f"{name} must be a scalar, length-{size}, or {size}x{size} weight matrix"
    )


@dataclass
class OrbitConfig:
    """Orbital mechanics configuration."""

    mu: float
    """Standard gravitational parameter for Earth (m^3/s^2)."""

    semi_major_axis: float
    """Semi-major axis (meters)."""

    eccentricity: float
    """Orbital eccentricity."""

    time_periapsis: float
    """Time of periapsis passage (s); missions require 0."""

    initial_conditions: np.ndarray
    """Physical LVLH state [x, y, z, dx/dq, dy/dq, dz/dq]."""

    target_drag: float = 0.0
    """Target quadratic drag constant alpha."""

    chaser_drag: float = 0.0
    """Chaser quadratic drag constant beta."""

    central_body_radius: float = 0.0
    """Reference surface radius in meters; zero disables surface admissibility."""

    def __post_init__(self) -> None:
        """Validate the orbit and store initial_conditions as a float vector.

        Outputs: initial_conditions becomes a float array of 6 values. Raises
        ValueError if mu or semi_major_axis is not finite and positive, eccentricity
        is outside [0, 1), central_body_radius is negative or not finite, the
        perigee radius does not exceed central_body_radius, a drag constant is
        negative or not finite, time_periapsis is not finite, or initial_conditions
        is not 6 finite values.
        """
        if not (
            np.isfinite(self.mu)
            and self.mu > 0
            and np.isfinite(self.semi_major_axis)
            and self.semi_major_axis > 0
            and 0 <= self.eccentricity < 1
        ):
            raise ValueError("The reference orbit must be a finite bound ellipse")
        if self.central_body_radius < 0 or not np.isfinite(self.central_body_radius):
            raise ValueError("central_body_radius must be finite and nonnegative")
        if self.semi_major_axis * (1 - self.eccentricity) <= self.central_body_radius:
            raise ValueError("Reference-orbit perigee intersects the central body")
        if any(
            not np.isfinite(value) or value < 0
            for value in (self.target_drag, self.chaser_drag)
        ):
            raise ValueError("Drag coefficients must be finite and nonnegative")
        if not np.isfinite(self.time_periapsis):
            raise ValueError("time_periapsis must be finite")
        self.initial_conditions = _finite_vector(
            self.initial_conditions, "orbit.initial_conditions", 6
        )

    @property
    def mean_motion(self) -> float:
        """Mean motion (rad/s) derived from mu and semi-major axis."""
        return np.sqrt(self.mu / self.semi_major_axis**3)


@dataclass
class MPCConfig:
    """Model Predictive Control configuration."""

    horizon_steps: dict[str, int]
    actuation_steps: dict[str, int]

    state_bounds: list[dict[str, Any]]
    input_bounds: list[dict[str, float]]
    min_chaser_separation: float = 0.35

    Q: np.ndarray = field(default_factory=lambda: np.eye(6))
    R: np.ndarray = field(default_factory=lambda: np.eye(3) * 1e-4)
    terminal_cost_enabled: bool = True
    reference_preview_enabled: bool = True
    docking_position_tolerance: float = 0.002
    docking_velocity_tolerance: float = 0.08
    terminal_dwell_updates: int = 5

    def __post_init__(self) -> None:
        """Validate the MPC settings and normalize the bounds, Q and R.

        Outputs: every bound becomes a mapping of floats without its unbounded sides,
        Q a 6x6 and R a 3x3 float matrix. Raises ValueError if horizon_steps (at
        least 2) or actuation_steps (at least 1) for rendezvous or docking is not an
        integer, state_bounds or input_bounds is not 6 or 3 valid bounds, an input
        bound is not finite, Q is not finite, symmetric and positive semidefinite, R
        is not finite, symmetric and positive definite, min_chaser_separation is not
        finite and positive, a flag is not a bool, terminal_dwell_updates is not a
        positive integer, or a docking tolerance is not finite and positive.
        """
        for name, minimum in (("horizon_steps", 2), ("actuation_steps", 1)):
            steps = getattr(self, name) or {}
            for phase in ("rendezvous", "docking"):
                _positive_integer(steps.get(phase), f"mpc.{name}.{phase}", minimum)
        self.state_bounds = _bounds_list(self.state_bounds, "mpc.state_bounds", 6)
        self.input_bounds = _bounds_list(
            self.input_bounds, "mpc.input_bounds", 3, finite=True
        )
        for name, size, positive in (("Q", 6, False), ("R", 3, True)):
            matrix = _as_square_weight_matrix(getattr(self, name), f"mpc.{name}", size)
            if not np.all(np.isfinite(matrix)) or not np.allclose(
                matrix, matrix.T, atol=1e-12, rtol=0
            ):
                raise ValueError(f"mpc.{name} must be finite and symmetric")
            eigenvalues = np.linalg.eigvalsh(matrix)
            if (positive and np.min(eigenvalues) <= 0) or (
                not positive and np.min(eigenvalues) < -1e-12
            ):
                raise ValueError(
                    f"mpc.{name} must be {'positive definite' if positive else 'positive semidefinite'}"
                )
            setattr(self, name, matrix)
        if (
            not np.isfinite(self.min_chaser_separation)
            or self.min_chaser_separation <= 0
        ):
            raise ValueError("mpc.min_chaser_separation must be finite and positive")
        if not isinstance(self.terminal_cost_enabled, bool):
            raise ValueError("mpc.terminal_cost_enabled must be a boolean")  # noqa: TRY004 - refused input is a ValueError
        if not isinstance(self.reference_preview_enabled, bool):
            raise ValueError("mpc.reference_preview_enabled must be a boolean")  # noqa: TRY004 - refused input is a ValueError
        if (
            not isinstance(self.terminal_dwell_updates, int)
            or isinstance(self.terminal_dwell_updates, bool)
            or self.terminal_dwell_updates <= 0
        ):
            raise ValueError("mpc.terminal_dwell_updates must be a positive integer")
        if any(
            not np.isfinite(value) or value <= 0
            for value in (
                self.docking_position_tolerance,
                self.docking_velocity_tolerance,
            )
        ):
            raise ValueError("Docking tolerances must be finite and positive")


@dataclass
class TargetConfig:
    """Target spacecraft configuration."""

    initial_orientation: np.ndarray
    initial_angular_velocity: np.ndarray
    """Prescribed Euler angle derivatives per anomaly, not body rates in rad/s."""
    inertia: np.ndarray
    shape: str
    center: np.ndarray
    limits: dict[str, float]
    tolerance: float
    docking_standoff: float
    assignment_strategy: str

    def __post_init__(self) -> None:
        """Validate the target and store its vectors, inertia and limits as floats.

        Outputs: initial_orientation, initial_angular_velocity and center become
        float vectors of 3 values, inertia a float 3x3 array and limits a dict of
        floats. Raises ValueError if a vector is not 3 finite values, inertia is not
        finite, symmetric and positive definite, a limit is not a number, tolerance or
        docking_standoff is negative or not finite, or, for a cylinder, radius or
        half_length is not finite and positive.
        """
        self.initial_orientation = _finite_vector(
            self.initial_orientation, "target.initial_orientation", 3
        )
        self.initial_angular_velocity = _finite_vector(
            self.initial_angular_velocity, "target.initial_angular_velocity", 3
        )
        self.center = _finite_vector(self.center, "target.center", 3)
        self.inertia = _float_array(self.inertia, "target.inertia")
        self.limits = {
            key: _float(value, f"target.limits.{key}")
            for key, value in (self.limits or {}).items()
        }
        if (
            self.inertia.shape != (3, 3)
            or not np.all(np.isfinite(self.inertia))
            or not np.allclose(self.inertia, self.inertia.T, atol=1e-12, rtol=0)
            or np.min(np.linalg.eigvalsh(self.inertia)) <= 0
        ):
            raise ValueError(
                "target.inertia must be finite, symmetric and positive definite"
            )
        if any(
            not np.isfinite(value) or value < 0
            for value in (self.tolerance, self.docking_standoff)
        ):
            raise ValueError(
                "Target tolerance and standoff must be finite and nonnegative"
            )
        if self.shape == "cylinder" and (
            not np.isfinite(self.radius)
            or not np.isfinite(self.half_length)
            or self.radius <= 0
            or self.half_length <= 0
        ):
            raise ValueError(
                "Cylinder radius and half-length must be finite and positive"
            )

    @property
    def radius(self) -> float:
        """Return limits['target_radius'], else limits['r_T'], else 0.0."""
        return float(self.limits.get("target_radius", self.limits.get("r_T", 0.0)))

    @property
    def height(self) -> float:
        """Return the target height from the limits.

        Uses target_height, else twice target_half_length, half_length or l_T (first
        present), else 0.0.
        """
        if "target_height" in self.limits:
            return float(self.limits["target_height"])
        if "target_half_length" in self.limits:
            return 2.0 * float(self.limits["target_half_length"])
        if "half_length" in self.limits:
            return 2.0 * float(self.limits["half_length"])
        if "l_T" in self.limits:
            return 2.0 * float(self.limits["l_T"])
        return 0.0

    @property
    def half_length(self) -> float:
        """Return the target half-length from the limits.

        Uses target_half_length, else half_length, else l_T (first present), else
        half of height.
        """
        if "target_half_length" in self.limits:
            return float(self.limits["target_half_length"])
        if "half_length" in self.limits:
            return float(self.limits["half_length"])
        if "l_T" in self.limits:
            return float(self.limits["l_T"])
        return self.height / 2.0


@dataclass
class TubeMPCConfig:
    """Tube MPC settings."""

    run_tube: bool
    bandwidth_0: np.ndarray
    boundary_layer_0: np.ndarray
    sliding_gains: np.ndarray

    # Adaptation ranges
    bandwidth_range: dict[str, float]
    feedback_substeps: int = 32
    bandwidth_rate_limit: float = 1500.0
    bandwidth_weight: float = 1.0e-7
    tube_weight: float = 10.0
    numerical_reserve: float = 1.0e-5

    def __post_init__(self) -> None:
        """Validate the tube settings and store the three vectors as float arrays.

        Raises ValueError if run_tube is not a bool, bandwidth_0, sliding_gains or
        boundary_layer_0 is not 3 finite positive values, bandwidth_range does not
        satisfy 0 < lower <= upper with finite bounds, bandwidth_0 lies outside
        bandwidth_range, feedback_substeps is not an integer of at least 1, or
        numerical_reserve, bandwidth_rate_limit, bandwidth_weight or tube_weight is
        negative or not finite.
        """
        if not isinstance(self.run_tube, bool):
            raise ValueError("tube.run_tube must be a boolean")  # noqa: TRY004 - refused input is a ValueError
        for name in ("bandwidth_0", "sliding_gains", "boundary_layer_0"):
            value = _finite_vector(getattr(self, name), f"tube.{name}", 3)
            if np.any(value <= 0):
                raise ValueError(f"tube.{name} must be positive")
            setattr(self, name, value)
        low, high = self.bandwidth_range["lower"], self.bandwidth_range["upper"]
        if not np.isfinite(low) or not np.isfinite(high) or not 0 < low <= high:
            raise ValueError("Invalid tube bandwidth range or feedback sampling")
        if np.any(self.bandwidth_0 < low) or np.any(self.bandwidth_0 > high):
            raise ValueError("tube.bandwidth_0 must fit bandwidth_range")
        _positive_integer(self.feedback_substeps, "tube.feedback_substeps")
        if any(
            not np.isfinite(value) or value < 0
            for value in (
                self.numerical_reserve,
                self.bandwidth_rate_limit,
                self.bandwidth_weight,
                self.tube_weight,
            )
        ):
            raise ValueError(
                "Tube numerical reserves, limits and weights must be finite and nonnegative"
            )


@dataclass
class MissionPolicyConfig:
    """Rendezvous, terminal activation and sampled safety policy."""

    rendezvous_standoff: float = 0.5
    rendezvous_capture_radius: float = 3.5
    rendezvous_position_tolerance: float = 0.15
    rendezvous_velocity_tolerance: float = 5.0
    docking_position_weight_factor: float = 6.0
    docking_velocity_weight_factor: float = 1.5
    target_safety_tolerance: float = 1.0e-7
    target_barrier_buffer: float = 0.04
    target_barrier_clearance_fraction: float = 0.05
    terminal_activation_distance: float = 0.035

    def __post_init__(self) -> None:
        """Validate the mission policy values.

        Raises ValueError if a standoff, capture radius, tolerance, weight factor,
        barrier buffer or terminal activation distance is not finite and positive,
        target_safety_tolerance is negative or not finite, or
        target_barrier_clearance_fraction is not in (0, 1].
        """
        for name in (
            "rendezvous_standoff",
            "rendezvous_capture_radius",
            "rendezvous_position_tolerance",
            "rendezvous_velocity_tolerance",
            "docking_position_weight_factor",
            "docking_velocity_weight_factor",
            "target_barrier_buffer",
            "terminal_activation_distance",
        ):
            value = getattr(self, name)
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"mission.{name} must be finite and positive")
        if (
            not np.isfinite(self.target_safety_tolerance)
            or self.target_safety_tolerance < 0
        ):
            raise ValueError(
                "mission.target_safety_tolerance must be finite and nonnegative"
            )
        if (
            not np.isfinite(self.target_barrier_clearance_fraction)
            or not 0 < self.target_barrier_clearance_fraction <= 1
        ):
            raise ValueError(
                "mission.target_barrier_clearance_fraction must be in (0, 1]"
            )

    @property
    def target_barrier_clearance(self) -> float:
        """Return target_barrier_buffer scaled by target_barrier_clearance_fraction."""
        return self.target_barrier_buffer * self.target_barrier_clearance_fraction


@dataclass
class SolverConfig:
    """Backend of the coupled tube program and its options."""

    backend: str = "gekko"
    """``gekko`` runs IPOPT through APMonitor, ``casadi`` runs it in the process."""
    remote: bool = False
    disp: bool = False
    max_iter: int = 400
    max_memory: int = DEFAULT_GEKKO_MAX_MEMORY
    """APMonitor base-ten sparsity-storage exponent, in the range 2 through 10."""
    composite_geometry_mode: str = "free"
    """Optional reference corridor fixes component support normals; free is the default."""

    def __post_init__(self) -> None:
        """Validate the solver options.

        Raises ValueError for an unknown backend, or if remote or disp is not a bool or
        max_iter is not an integer of at least 1. max_memory and
        composite_geometry_mode are checked by gekko_memory_exponent and
        composite_geometry_mode, whose errors propagate.
        """
        if self.backend not in ("gekko", "casadi"):
            raise ValueError("solver.backend must be 'gekko' or 'casadi'")
        if not isinstance(self.remote, bool) or not isinstance(self.disp, bool):
            raise ValueError("solver.remote and solver.disp must be booleans")  # noqa: TRY004 - refused input is a ValueError
        _positive_integer(self.max_iter, "solver.max_iter")
        gekko_memory_exponent(self.max_memory)
        composite_geometry_mode(self.composite_geometry_mode)

    def options(self) -> dict[str, Any]:
        """Return the options of the backend as a dict, without its name."""
        return {
            "remote": self.remote,
            "disp": self.disp,
            "max_iter": self.max_iter,
            "max_memory": self.max_memory,
            "composite_geometry_mode": self.composite_geometry_mode,
        }
