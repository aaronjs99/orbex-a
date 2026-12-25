"""attitude.py: Bounded free-flying bus attitude tracking during a saved approach.

This is a numerical attitude replay in physical seconds. It does not alter
the translational mission, certify its collision geometry, or infer a bus
pose from point-mass translation. A fuel allowance for that translation is
required explicitly. Quaternions are body-to-ECI, scalar last (xyzw).

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field, replace
from typing import Any

import numpy as np
from orbexa.control.pointing import ThrustPointingBound
from orbexa.mission.attached.assembly.model import (
    STANDARD_GRAVITY,
    physical_inertia,
    positive,
)
from orbexa.mission.contact.capture import ChaserPhysicalProperties
from orbexa.models.dynamics.attitude import body_rate_derivative, finite_vector
from scipy.spatial.transform import Rotation, Slerp


def _rotation(quaternion):
    """Body-to-ECI matrix for a scalar-last quaternion, normalizing stages."""
    vector = np.asarray(quaternion, dtype=float)
    vector = vector / np.linalg.norm(vector)
    x, y, z, w = vector
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _readonly_vector(value, name, size):
    """Return a finite float vector of the given size with writing disabled.

    Inputs: value, name for error messages, size (element count).
    Outputs: read-only array; ValueError comes from finite_vector on a bad input.
    """
    vector = finite_vector(value, name, size)
    vector.setflags(write=False)
    return vector


@dataclass(frozen=True)
class ChaserAttitudeInitialState:
    """Initial bus attitude: unit body-to-ECI quaternion (xyzw) and body-frame spin.

    Inputs: quaternion_body_to_eci (any finite nonzero scale, normalized on
    construction) and angular_velocity_body_rad_s (rad/s, body frame).
    """

    quaternion_body_to_eci: np.ndarray
    angular_velocity_body_rad_s: np.ndarray

    def __post_init__(self):
        """Validate, normalize and freeze the quaternion and the angular velocity.

        Outputs: replaces both fields with read-only arrays. Raises ValueError for a
        nonfinite or wrong-sized input or a zero-norm quaternion.
        """
        quaternion = finite_vector(
            self.quaternion_body_to_eci, "Initial bus quaternion", 4
        )
        norm = float(np.linalg.norm(quaternion))
        if not np.isfinite(norm) or norm == 0:
            raise ValueError("Initial bus quaternion must have finite nonzero norm")
        quaternion /= norm
        quaternion.setflags(write=False)
        object.__setattr__(self, "quaternion_body_to_eci", quaternion)
        object.__setattr__(
            self,
            "angular_velocity_body_rad_s",
            _readonly_vector(
                self.angular_velocity_body_rad_s, "Initial bus angular velocity", 3
            ),
        )


@dataclass(frozen=True)
class ChaserAttitudeActuators:
    """Three orthogonal torque couples, each made of two signed nozzles.

    A signed channel denotes a colocated pair of opposed physical nozzles;
    only the nozzle in the commanded direction fires. The two locations in
    each torque couple fire equal magnitudes, cancelling net force exactly.
    """

    moment_arm_m: float = 0.1
    nozzle_force_limit_n: float = 0.2
    specific_impulse_s: float = 300.0

    def __post_init__(self):
        """Require moment arm, nozzle force limit and Isp to be positive."""
        for name in ("moment_arm_m", "nozzle_force_limit_n", "specific_impulse_s"):
            object.__setattr__(self, name, positive(getattr(self, name), name))

    @property
    def torque_limit_nm(self):
        """Return the per-axis torque limit, 2 * arm * nozzle force limit (N m)."""
        return 2 * self.moment_arm_m * self.nozzle_force_limit_n

    @property
    def positions_body_m(self):
        """Return the six nozzle positions (m) in the body frame, as a (6, 3) array.

        Each axis owns two positions, offset by plus and minus the moment arm along
        the next body axis.
        """
        axes = np.eye(3)
        return np.array(
            [
                sign * self.moment_arm_m * axes[(axis + 1) % 3]
                for axis in range(3)
                for sign in (-1, 1)
            ]
        )

    @property
    def directions_body(self):
        """Return the six unit nozzle force directions in the body frame, (6, 3).

        Each axis owns two directions, plus and minus the unit vector of the axis
        two places along.
        """
        axes = np.eye(3)
        return np.array(
            [sign * axes[(axis + 2) % 3] for axis in range(3) for sign in (-1, 1)]
        )

    def allocate(self, requested_torque_nm):
        """Clip a requested body torque to the nozzle limit and report the loads.

        Inputs: requested_torque_nm, body-frame torque (N m), three finite values.
        Outputs: dict with the requested torque, the six signed nozzle commands (N),
        the net body force (N), the realized body torque (N m), the propellant flow
        (kg/s) and whether any axis command exceeded the nozzle force limit.
        """
        requested = finite_vector(requested_torque_nm, "Requested bus torque", 3)
        requested_commands = requested / (2 * self.moment_arm_m)
        commands = np.repeat(
            np.clip(
                requested_commands,
                -self.nozzle_force_limit_n,
                self.nozzle_force_limit_n,
            ),
            2,
        )
        forces = commands[:, None] * self.directions_body
        torque = np.sum(np.cross(self.positions_body_m, forces), axis=0)
        flow = float(
            np.sum(np.abs(commands)) / (STANDARD_GRAVITY * self.specific_impulse_s)
        )
        return {
            "requested_torque_body_nm": requested,
            "commands_n": commands,
            "force_body_n": np.sum(forces, axis=0),
            "torque_body_nm": torque,
            "fuel_flow_kg_s": flow,
            "saturated": bool(
                np.any(np.abs(requested_commands) > self.nozzle_force_limit_n)
            ),
        }

    def to_dict(self):
        """Return the actuator parameters, derived torque limit and layout as a dict."""
        return {
            "moment_arm_m": float(self.moment_arm_m),
            "nozzle_force_limit_n": float(self.nozzle_force_limit_n),
            "specific_impulse_s": float(self.specific_impulse_s),
            "torque_limit_nm": float(self.torque_limit_nm),
            "positions_body_m": self.positions_body_m.tolist(),
            "directions_body": self.directions_body.tolist(),
            "channel_semantics": "six signed channels; each sign selects an opposed physical nozzle",
        }


@dataclass(frozen=True)
class ChaserAttitudeOptions:
    """Tracking gains, time steps, pass gates and sample budget for the attitude replay.

    Inputs: times in s, natural frequency in rad/s, initial_misalignment_rotvec_rad
    in rad, and final error gates in rad and rad/s. ``pointing`` holds the limits that
    the approach charged for the thrust direction; the replay must keep them.
    """

    control_period_s: float = 0.5
    max_integration_step_s: float = 0.25
    natural_frequency_rad_s: float = 0.25
    damping_ratio: float = 0.9
    initial_misalignment_rotvec_rad: np.ndarray = field(
        default_factory=lambda: np.array([0.4, -0.3, 0.2])
    )
    max_final_orientation_error_rad: float = 0.01
    max_final_spin_error_rad_s: float = 1e-5
    max_samples: int = 500000
    pointing: ThrustPointingBound | None = None

    def __post_init__(self):
        """Validate the options and freeze the initial misalignment vector.

        Raises ValueError unless the scalar options are positive, max_samples is an
        integer of at least two, and the initial misalignment rotation vector has norm
        below pi.
        """
        for name in (
            "control_period_s",
            "max_integration_step_s",
            "natural_frequency_rad_s",
            "damping_ratio",
            "max_final_orientation_error_rad",
            "max_final_spin_error_rad_s",
        ):
            object.__setattr__(self, name, positive(getattr(self, name), name))
        if (
            isinstance(self.max_samples, bool)
            or not isinstance(self.max_samples, int)
            or self.max_samples < 2
        ):
            raise ValueError(
                "Maximum attitude samples must be an integer of at least two"
            )
        offset = _readonly_vector(
            self.initial_misalignment_rotvec_rad, "Initial attitude offset", 3
        )
        if np.linalg.norm(offset) >= np.pi:
            raise ValueError(
                "Default initial offset must be strictly inside the pi rotation chart"
            )
        object.__setattr__(self, "initial_misalignment_rotvec_rad", offset)


class RecordedTargetAttitudeReference:
    """Shortest-arc SLERP pose and independently interpolated known rates.

    Pose interpolation is exact at recorded nodes. Its between-node derivative
    need not equal the interpolated physical spin; that defect is reported.
    This reference is numerical data, not a validated target enclosure.
    """

    def __init__(self, approach):
        """Build the interpolated target attitude reference from a saved approach.

        Inputs: approach, whose metadata target_kinematics holds anomaly, physical_time
        (s), inertial_quaternions (xyzw), body_angular_velocity (rad/s) and optional
        body_angular_acceleration (rad/s^2).
        Outputs: sets the time grid, rotations, SLERP, rates, accelerations and the
        rate interpolation defect. Raises ValueError when the records are misaligned,
        nonincreasing, nonfinite, not xyzw, not unit quaternions, have an ambiguous
        shortest arc, or lack an acceleration source.
        """
        kinematics = approach.metadata.get("target_kinematics", {})
        anomaly = np.asarray(approach.anom_history, dtype=float)
        saved_anomaly = np.asarray(kinematics.get("anomaly", []), dtype=float)
        self.times_s = np.asarray(kinematics.get("physical_time", []), dtype=float)
        count = len(anomaly) if anomaly.ndim == 1 else 0
        if (
            count < 2
            or np.any(~np.isfinite(anomaly))
            or np.any(np.diff(anomaly) <= 0)
            or saved_anomaly.shape != (count,)
            or not np.allclose(saved_anomaly, anomaly, rtol=0, atol=1e-12)
            or self.times_s.shape != (count,)
            or np.any(~np.isfinite(self.times_s))
            or np.any(~np.isfinite(np.diff(self.times_s)))
            or np.any(np.diff(self.times_s) <= 0)
        ):
            raise ValueError(
                "Recorded attitude reference needs aligned, increasing anomaly and physical time"
            )
        if approach.target.get("quaternion_order", "xyzw") != "xyzw":
            raise ValueError("Recorded attitude quaternions must use xyzw order")
        quaternions = np.asarray(
            kinematics.get("inertial_quaternions", []), dtype=float
        )
        self.body_rates = np.asarray(
            kinematics.get("body_angular_velocity", []), dtype=float
        )
        if (
            quaternions.shape != (count, 4)
            or np.any(~np.isfinite(quaternions))
            or np.any(np.abs(np.linalg.norm(quaternions, axis=1) - 1) > 1e-8)
            or self.body_rates.shape != (count, 3)
            or np.any(~np.isfinite(self.body_rates))
        ):
            raise ValueError(
                "Recorded target quaternion and physical body rates must match every node"
            )
        self.rotations = Rotation.from_quat(quaternions)
        relative = (self.rotations[:-1].inv() * self.rotations[1:]).as_rotvec()
        if np.any(np.linalg.norm(relative, axis=1) >= np.pi - 1e-8):
            raise ValueError(
                "Recorded pose spacing has an ambiguous shortest rotation arc"
            )
        self.slerp = Slerp(self.times_s, self.rotations)
        if "body_angular_acceleration" in kinematics:
            self.body_acceleration = np.asarray(
                kinematics["body_angular_acceleration"], dtype=float
            )
            self.acceleration_source = "recorded physical body angular acceleration"
        elif approach.target.get("attitude_model") == "torque_free_rigid_body":
            inertia = physical_inertia(approach.target.get("inertia_kg_m2"))
            self.body_acceleration = np.array(
                [
                    body_rate_derivative(omega, inertia, np.zeros(3))
                    for omega in self.body_rates
                ]
            )
            self.acceleration_source = "Euler torque-free derivative from recorded spin and declared target inertia"
        else:
            raise ValueError(
                "Non-torque-free target data must explicitly record body angular acceleration"
            )
        if self.body_acceleration.shape != (count, 3) or np.any(
            ~np.isfinite(self.body_acceleration)
        ):
            raise ValueError(
                "Recorded target body angular acceleration must match every node"
            )
        arc_rates = relative / np.diff(self.times_s)[:, None]
        self.rate_interpolation_defect_rad_s = float(
            max(
                np.max(np.linalg.norm(arc_rates - self.body_rates[:-1], axis=1)),
                np.max(np.linalg.norm(arc_rates - self.body_rates[1:], axis=1)),
            )
        )
        self.times_s = self.times_s.copy()
        self.body_rates = self.body_rates.copy()
        self.body_acceleration = self.body_acceleration.copy()

    def sample(self, times_s):
        """Return target rotation matrices, body rates and body accelerations at times.

        Inputs: times_s, 1-D physical times (s) inside the recorded interval.
        Outputs: body-to-ECI matrices from SLERP, and linearly interpolated rates
        (rad/s) and accelerations (rad/s^2). Raises ValueError for empty, nonfinite or
        out-of-interval queries.
        """
        queries = np.asarray(times_s, dtype=float)
        if (
            queries.ndim != 1
            or len(queries) == 0
            or np.any(~np.isfinite(queries))
            or np.any(queries < self.times_s[0])
            or np.any(queries > self.times_s[-1])
        ):
            raise ValueError(
                "Attitude reference queries must be finite and stay inside the recorded interval"
            )
        rates = np.column_stack(
            [
                np.interp(queries, self.times_s, self.body_rates[:, axis])
                for axis in range(3)
            ]
        )
        acceleration = np.column_stack(
            [
                np.interp(queries, self.times_s, self.body_acceleration[:, axis])
                for axis in range(3)
            ]
        )
        return self.slerp(queries).as_matrix(), rates, acceleration

    def to_dict(self):
        """Return the interpolation methods, acceleration source and measured defect."""
        return {
            "pose_interpolation": "shortest-arc SLERP of recorded body-to-ECI quaternions",
            "rate_interpolation": "componentwise linear interpolation of recorded physical body rates",
            "acceleration_interpolation": "componentwise linear interpolation of physical body acceleration",
            "acceleration_source": self.acceleration_source,
            "max_slerp_vs_known_rate_defect_rad_s": self.rate_interpolation_defect_rad_s,
            "certified_target_truth": False,
        }


@dataclass(frozen=True)
class ChaserAttitudeResult:
    """Outcome of an attitude replay: status, histories, audit and final fuel state.

    histories maps each chaser id to its sampled quantities; capture_chasers holds
    its physical properties with the remaining fuel.
    """

    success: bool
    message: str
    times_s: np.ndarray
    histories: dict[str, dict[str, Any]]
    audit: dict[str, Any]
    assumptions: tuple[str, ...]
    capture_chasers: dict[str, ChaserPhysicalProperties]

    @property
    def final_attitudes(self):
        """CaptureModel-compatible physical quaternion/body-spin pairs."""
        return {
            key: (
                np.array(history["quaternion_body_to_eci"][-1], dtype=float),
                np.array(history["angular_velocity_body_rad_s"][-1], dtype=float),
            )
            for key, history in self.histories.items()
        }

    @property
    def fuel_remaining_kg(self):
        """Return the remaining fuel (kg) per chaser id."""
        return {key: value.fuel_kg for key, value in self.capture_chasers.items()}

    def to_dict(self):
        """Return the result as plain lists and numbers for serialization."""
        return {
            "success": bool(self.success),
            "message": self.message,
            "times_s": self.times_s.tolist(),
            "histories": self.histories,
            "audit": self.audit,
            "assumptions": list(self.assumptions),
            "final_attitudes": {
                key: [q.tolist(), omega.tolist()]
                for key, (q, omega) in self.final_attitudes.items()
            },
            "fuel_remaining_kg": self.fuel_remaining_kg,
            "capture_chasers": {
                key: {
                    "dry_mass_kg": float(value.dry_mass_kg),
                    "fuel_kg": float(value.fuel_kg),
                    "body_radius_m": float(value.body_radius_m),
                    "gripper_offset_m": float(value.gripper_offset_m),
                }
                for key, value in self.capture_chasers.items()
            },
        }


class ChaserAttitudeTracker:
    """Held geometric attitude feedback, bounded nozzles, explicit fuel debit."""

    def __init__(
        self,
        *,
        options: ChaserAttitudeOptions | None = None,
        actuators: ChaserAttitudeActuators | None = None,
        chasers: Mapping[str, ChaserPhysicalProperties] | None = None,
        default_chaser: ChaserPhysicalProperties | None = None,
    ):
        """Store the options, actuators and per-chaser physical properties.

        Defaults are used for any of options, actuators or default_chaser left as None.
        """
        self.options = options or ChaserAttitudeOptions()
        self.actuators = actuators or ChaserAttitudeActuators()
        self.chasers = dict(chasers or {})
        self.default_chaser = default_chaser or ChaserPhysicalProperties()

    @staticmethod
    def advance_held_torque(
        quaternion, body_rates, inertia, torque_body_nm, duration_s, *, max_step_s=0.25
    ):
        """RK4 quaternion/Euler propagation plus inertial impulse and work.

        The applied body torque and the inertia stay fixed over this hold. This
        public kernel also permits independent replay of saved commands.
        """
        quaternion = finite_vector(quaternion, "Bus quaternion", 4)
        norm = float(np.linalg.norm(quaternion))
        if not np.isfinite(norm) or norm == 0:
            raise ValueError("Bus quaternion must have finite nonzero norm")
        quaternion /= norm
        omega = finite_vector(body_rates, "Bus body rates", 3)
        matrix = physical_inertia(inertia)
        inverse = np.linalg.inv(matrix)
        torque = finite_vector(torque_body_nm, "Held bus torque", 3)
        duration = positive(duration_s, "Attitude hold duration")
        maximum = positive(max_step_s, "Attitude integration step")
        required = duration / maximum
        if not np.isfinite(required) or required > 1000000:
            raise ValueError("Attitude hold exceeds one million integration substeps")
        count = int(np.ceil(required))
        step = duration / count
        state = np.r_[quaternion, omega, np.zeros(4)]

        def rhs(value):
            """Return the derivative of [quaternion, rates, impulse, work]."""
            vector, scalar, rate = value[:3], value[3], value[4:7]
            quaternion_dot = (
                0.5
                * np.r_[scalar * rate + np.cross(vector, rate), -np.dot(vector, rate)]
            )
            acceleration = inverse @ (torque - np.cross(rate, matrix @ rate))
            return np.r_[
                quaternion_dot,
                acceleration,
                _rotation(value[:4]) @ torque,
                np.dot(torque, rate),
            ]

        for _ in range(count):
            k1 = rhs(state)
            k2 = rhs(state + step * k1 / 2)
            k3 = rhs(state + step * k2 / 2)
            k4 = rhs(state + step * k3)
            state += step * (k1 + 2 * k2 + 2 * k3 + k4) / 6
            norm = float(np.linalg.norm(state[:4]))
            if not np.all(np.isfinite(state)) or norm == 0:
                raise RuntimeError("Chaser attitude propagation became nonfinite")
            state[:4] /= norm
        return state[:4].copy(), state[4:7].copy(), state[7:10].copy(), float(state[10])

    def initial_state(self, target_rotation, mount):
        """Return a bus at rest, off its mounting attitude by the declared misalignment.

        Inputs: body-to-ECI matrix of the target and the ``mounting_frame`` of the bus.
        """
        return ChaserAttitudeInitialState(
            (
                Rotation.from_matrix(target_rotation @ mount)
                * Rotation.from_rotvec(
                    self.options.initial_misalignment_rotvec_rad.copy()
                )
            ).as_quat(),
            np.zeros(3),
        )

    def feedback(self, target, measured, mount, inertia):
        """Return the nozzle allocation that turns one bus toward its mounting attitude.

        Inputs:
            target: observed body-to-ECI matrix, body rate (rad/s) and body angular
                acceleration (rad/s^2) of the target.
            measured: mapping with the observed ``quaternion_body_to_eci`` and
                ``angular_velocity_body_rad_s`` of the bus.
            mount: ``mounting_frame`` of the bus.
            inertia: bus inertia (kg m^2) that the controller assumes.
        Outputs: the dict of ``ChaserAttitudeActuators.allocate``. Raises ValueError for
        a zero or nonfinite observation.
        """
        observed_target, observed_rate, observed_acceleration = target
        quaternion = finite_vector(
            measured["quaternion_body_to_eci"], "Observed bus quaternion", 4
        )
        if np.linalg.norm(quaternion) == 0:
            raise ValueError("Observed bus quaternion cannot be zero")
        omega = finite_vector(
            measured["angular_velocity_body_rad_s"],
            "Observed bus angular velocity",
            3,
        )
        actual = _rotation(quaternion)
        desired = observed_target @ mount
        transport = actual.T @ desired
        desired_rate = mount.T @ observed_rate
        desired_acceleration = mount.T @ observed_acceleration
        difference = desired.T @ actual - actual.T @ desired
        attitude_error = 0.5 * np.array(
            [difference[2, 1], difference[0, 2], difference[1, 0]]
        )
        transported_rate = transport @ desired_rate
        rate_error = omega - transported_rate
        acceleration = (
            -(self.options.natural_frequency_rad_s**2) * attitude_error
            - 2
            * self.options.damping_ratio
            * self.options.natural_frequency_rad_s
            * rate_error
            - np.cross(omega, transported_rate)
            + transport @ desired_acceleration
        )
        requested = inertia @ acceleration + np.cross(omega, inertia @ omega)
        return self.actuators.allocate(requested)

    def track(
        self,
        approach,
        *,
        translation_fuel_debit_kg: Mapping[str, float],
        initial_states: Mapping[str, ChaserAttitudeInitialState] | None = None,
        observation_callback=None,
    ) -> ChaserAttitudeResult:
        """Track mounting frames at the heaviest and the lightest possible bus mass.

        The buses burn an unknown part of the supplied allowance during the approach.
        The timeline is therefore replayed twice with the same controller, which
        assumes the initial wet inertia: once with buses of that inertia, and once with
        buses that have already lost the whole translational allowance and the attitude
        fuel of the first replay. Both replays must pass. The result is the second one,
        whose mass matches the handed-off properties, and its audit keeps the bus
        records of the first under ``wet_mass_buses``.
        Inputs: ``translation_fuel_debit_kg`` names every bus. It is debited once from
        the available fuel and is not a measured fuel history.
        Outputs: a failed first replay is returned as it is. Insufficient fuel stops
        before the unexecutable hold and returns the common committed fleet prefix.
        """
        wet = self._replay(
            approach,
            translation_fuel_debit_kg,
            dict.fromkeys(translation_fuel_debit_kg, 0.0),
            initial_states,
            observation_callback,
        )
        if not wet.success:
            return wet
        light = self._replay(
            approach,
            translation_fuel_debit_kg,
            {
                key: value["translation_fuel_debit_kg"]
                + value["attitude_fuel_consumed_kg"]
                for key, value in wet.audit["buses"].items()
            },
            initial_states,
            observation_callback,
        )
        light.audit["wet_mass_buses"] = wet.audit["buses"]
        return light

    def _pointing_audit(self, history, times, inertia, observation_callback):
        """Compare the flown bus motion with the limits charged for the thrust direction.

        Between two samples the torque is constant and the bus is a uniform sphere, so
        the rate differs from the nearer sample by at most half the interval times the
        angular acceleration.

        Inputs: ``history`` and ``times`` (s) of one bus and its body ``inertia``
        (kg m^2). ``observation_callback`` tells whether sensor errors were applied.
        Outputs: None without declared limits, else the largest observed values and
        whether each is within its limit.
        """
        limits = self.options.pointing
        if limits is None:
            return None
        rates = np.asarray(history["angular_velocity_body_rad_s"])
        turning = np.linalg.solve(
            inertia, np.asarray(history["applied_torque_body_nm"]).T
        )
        acceleration = np.linalg.norm(turning, axis=0)
        size = np.linalg.norm(rates, axis=1)
        largest = np.maximum(size[:-1], size[1:]) + acceleration * np.diff(times) / 2
        measured = np.asarray(history["observed_quaternion_body_to_eci"])
        attitude = (
            Rotation.from_quat(history["quaternion_body_to_eci"][:-1]).inv()
            * Rotation.from_quat(measured)
        ).magnitude()
        rate_error = np.linalg.norm(
            np.asarray(history["observed_angular_velocity_body_rad_s"]) - rates[:-1],
            axis=1,
        )
        observed = {
            "attitude_error_rad": float(attitude.max()),
            "rate_error_rad_s": float(rate_error.max()),
            "body_rate_rad_s": float(largest.max()),
            "angular_acceleration_rad_s2": float(acceleration.max()),
        }
        declared = limits.as_dict()
        return {
            "limits": declared,
            "largest": observed,
            "sensor_errors_applied": observation_callback is not None,
            # The synthetic sensors sit on their bound, so rounding is allowed for.
            "passed": all(
                observed[name] <= declared[name] * (1 + 1e-9) for name in declared
            ),
        }

    @staticmethod
    def _flight_difference(approach, key, quaternion, rate):
        """Compare the end of a replay with the bus attitude flown in the approach.

        Inputs: end ``quaternion`` and body ``rate`` (rad/s) of the replayed bus ``key``.
        Outputs: the angle (rad) and the rate difference (rad/s) to the attitude that
        turned the simulated thrust, or None when the approach flew no bus attitude.
        """
        flight = (approach.metadata.get("thrust_pointing") or {}).get("flight")
        if flight is None:
            return None
        flown = flight["final_states"][key]
        turn = Rotation.from_quat(flown["quaternion_body_to_eci"]).inv()
        return {
            "orientation_rad": float(
                (turn * Rotation.from_quat(quaternion)).magnitude()
            ),
            "rate_rad_s": float(
                np.linalg.norm(rate - flown["angular_velocity_body_rad_s"])
            ),
        }

    def _replay(
        self,
        approach,
        translation_fuel_debit_kg,
        burned_mass_kg,
        initial_states,
        observation_callback,
    ):
        """Replay the approach with buses that are lighter than the controller assumes.

        Inputs: ``burned_mass_kg`` is the constant mass (kg) missing from each bus; the
        others are those of ``track``.
        Outputs: ChaserAttitudeResult of this one replay.
        """
        reference = RecordedTargetAttitudeReference(approach)
        ids = list(approach.actual_trajectories)
        if not ids or len(set(ids)) != len(ids):
            raise ValueError("Attitude tracking needs a nonempty fleet")
        if set(translation_fuel_debit_kg) != set(ids):
            raise ValueError(
                "An explicit translational fuel debit is required for every bus"
            )
        if set(self.chasers) - set(ids):
            raise ValueError("Physical bus properties name an unrecorded chaser")
        if initial_states is not None and set(initial_states) != set(ids):
            raise ValueError(
                "Explicit initial attitude states must name every recorded bus"
            )
        assignments = approach.metadata.get("chaser_assignments", [])
        mapping = {value["chaser_id"]: value for value in assignments}
        if len(mapping) != len(assignments) or set(mapping) != set(ids):
            raise ValueError("Recorded assignments must name every bus exactly once")
        count = len(reference.times_s)
        for key in ids:
            states = np.asarray(approach.actual_trajectories[key], dtype=float)
            if states.shape != (count, 6) or np.any(~np.isfinite(states)):
                raise ValueError(
                    f"{key}: saved translation must align with the attitude timeline"
                )
        duration = float(reference.times_s[-1] - reference.times_s[0])
        estimated = duration / self.options.control_period_s
        if not np.isfinite(estimated) or estimated > self.options.max_samples:
            raise ValueError(
                "Recorded approach exceeds the configured attitude sample budget"
            )
        regular_count = int(np.ceil(estimated))
        if regular_count + count > self.options.max_samples:
            raise ValueError(
                "Recorded approach exceeds the configured attitude sample budget"
            )
        regular = (
            reference.times_s[0]
            + np.arange(regular_count) * self.options.control_period_s
        )
        # Every actual approach node remains an exact attitude output node.
        times = np.unique(np.r_[regular, reference.times_s])
        times = times[
            (times >= reference.times_s[0]) & (times <= reference.times_s[-1])
        ]
        rotations, target_rates, target_acceleration = reference.sample(times)
        properties, inertias, bodies, fuel, initial_fuel = {}, {}, {}, {}, {}
        translation, mounts, states = {}, {}, {}
        histories, impulse, work, initial_momentum, initial_energy = {}, {}, {}, {}, {}

        def errors(key, index, quaternion, rate):
            """Return the desired rotation and rate, orientation angle and spin errors.

            Inputs: chaser key, sample index, current quaternion and body rate.
            Outputs: desired body-to-ECI matrix, desired body rate, angle (rad) between
            actual and desired attitude, and inertial spin difference norm (rad/s).
            """
            desired_rotation = rotations[index] @ mounts[key]
            actual_rotation = _rotation(quaternion)
            desired_rate = mounts[key].T @ target_rates[index]
            angle = float(
                Rotation.from_matrix(desired_rotation.T @ actual_rotation).magnitude()
            )
            spin = float(
                np.linalg.norm(
                    actual_rotation @ rate - rotations[index] @ target_rates[index]
                )
            )
            return desired_rotation, desired_rate, angle, spin

        def append_state(key, index):
            """Append the current and desired state, errors and fuel to a history."""
            quaternion, rate = states[key]
            desired_rotation, desired_rate, angle, spin = errors(
                key, index, quaternion, rate
            )
            history = histories[key]
            for name, value in (
                ("quaternion_body_to_eci", quaternion.tolist()),
                ("angular_velocity_body_rad_s", rate.tolist()),
                (
                    "desired_quaternion_body_to_eci",
                    Rotation.from_matrix(desired_rotation).as_quat().tolist(),
                ),
                ("desired_angular_velocity_body_rad_s", desired_rate.tolist()),
                ("orientation_error_rad", angle),
                ("spin_error_rad_s", spin),
                ("fuel_remaining_kg", float(fuel[key])),
            ):
                history[name].append(value)

        for key in ids:
            normal = finite_vector(
                mapping[key]["docking_normal_body"], "Assigned outward normal", 3
            )
            normal_norm = float(np.linalg.norm(normal))
            if normal_norm == 0:
                raise ValueError(f"{key}: docking normal cannot be zero")
            normal /= normal_norm
            from orbexa.models.geometry.mounting import mounting_frame

            mounts[key] = mounting_frame(normal)
            prop = properties[key] = self.chasers.get(key, self.default_chaser)
            if not isinstance(prop, ChaserPhysicalProperties):
                raise TypeError(
                    "Physical bus properties must be ChaserPhysicalProperties instances"
                )
            if self.actuators.moment_arm_m > prop.body_radius_m:
                raise ValueError(
                    f"{key}: nozzle locations exceed the spherical bus envelope"
                )
            debit = translation[key] = positive(
                translation_fuel_debit_kg[key],
                "Translational fuel debit",
                allow_zero=True,
            )
            if debit > prop.fuel_kg:
                raise ValueError(
                    f"{key}: translational fuel allowance exceeds installed fuel"
                )
            inertias[key] = physical_inertia(prop.mass_kg * prop.inertia_per_kg_m2)
            bodies[key] = physical_inertia(
                (prop.mass_kg - burned_mass_kg[key]) * prop.inertia_per_kg_m2
            )
            fuel[key] = initial_fuel[key] = prop.fuel_kg - debit
            if initial_states is None:
                initial = self.initial_state(rotations[0], mounts[key])
            else:
                initial = initial_states[key]
                if not isinstance(initial, ChaserAttitudeInitialState):
                    raise TypeError(
                        "Explicit bus initial states must be ChaserAttitudeInitialState instances"
                    )
            states[key] = (
                initial.quaternion_body_to_eci.copy(),
                initial.angular_velocity_body_rad_s.copy(),
            )
            impulse[key], work[key] = np.zeros(3), 0.0
            initial_momentum[key] = (
                _rotation(states[key][0]) @ bodies[key] @ states[key][1]
            )
            initial_energy[key] = float(
                states[key][1] @ bodies[key] @ states[key][1] / 2
            )
            histories[key] = {
                name: []
                for name in (
                    "quaternion_body_to_eci",
                    "angular_velocity_body_rad_s",
                    "desired_quaternion_body_to_eci",
                    "desired_angular_velocity_body_rad_s",
                    "orientation_error_rad",
                    "spin_error_rad_s",
                    "fuel_remaining_kg",
                    "requested_torque_body_nm",
                    "applied_torque_body_nm",
                    "nozzle_commands_n",
                    "net_force_body_n",
                    "fuel_flow_kg_s",
                    "saturated",
                    "observed_quaternion_body_to_eci",
                    "observed_angular_velocity_body_rad_s",
                    "observed_target_quaternion_body_to_eci",
                    "observed_target_angular_velocity_body_rad_s",
                )
            }
            append_state(key, 0)
        message, committed = "approach_attitude_tracking_completed", 1
        for index, hold in enumerate(np.diff(times)):
            allocations = {}
            observation = {
                "time_s": float(times[index]),
                "target_rotation_body_to_eci": rotations[index].copy(),
                "target_angular_velocity_body_rad_s": target_rates[index].copy(),
                "target_angular_acceleration_body_rad_s2": target_acceleration[
                    index
                ].copy(),
                "chasers": {
                    key: {
                        "quaternion_body_to_eci": states[key][0].copy(),
                        "angular_velocity_body_rad_s": states[key][1].copy(),
                    }
                    for key in ids
                },
            }
            if observation_callback is not None:
                observation = observation_callback(float(times[index]), observation)
            if not np.isclose(
                observation["time_s"], times[index], atol=1e-9, rtol=0
            ) or set(observation["chasers"]) != set(ids):
                raise ValueError(
                    "Attitude observations must name the exact fleet and current physical clock"
                )
            observed_target = np.asarray(
                observation["target_rotation_body_to_eci"], dtype=float
            )
            if (
                observed_target.shape != (3, 3)
                or np.any(~np.isfinite(observed_target))
                or not np.allclose(
                    observed_target.T @ observed_target, np.eye(3), atol=1e-8, rtol=0
                )
                or not np.isclose(
                    np.linalg.det(observed_target), 1.0, atol=1e-8, rtol=0
                )
            ):
                raise ValueError("Observed target rotation must be proper orthogonal")
            observed_rate = finite_vector(
                observation["target_angular_velocity_body_rad_s"],
                "Observed target angular rate",
                3,
            )
            observed_acceleration = finite_vector(
                observation["target_angular_acceleration_body_rad_s2"],
                "Observed target angular acceleration",
                3,
            )
            for key in ids:
                measured = observation["chasers"][key]
                allocation = allocations[key] = self.feedback(
                    (observed_target, observed_rate, observed_acceleration),
                    measured,
                    mounts[key],
                    inertias[key],
                )
                used = allocation["fuel_flow_kg_s"] * hold
                if used > fuel[key] + 1e-14:
                    message = f"{key}: insufficient_attitude_propellant"
                    break
            if message != "approach_attitude_tracking_completed":
                break
            for key in ids:
                allocation, history = allocations[key], histories[key]
                measured = observation["chasers"][key]
                history["observed_quaternion_body_to_eci"].append(
                    np.asarray(measured["quaternion_body_to_eci"]).tolist()
                )
                history["observed_angular_velocity_body_rad_s"].append(
                    np.asarray(measured["angular_velocity_body_rad_s"]).tolist()
                )
                history["observed_target_quaternion_body_to_eci"].append(
                    Rotation.from_matrix(observed_target).as_quat().tolist()
                )
                history["observed_target_angular_velocity_body_rad_s"].append(
                    observed_rate.tolist()
                )
                q, omega, delta_impulse, delta_work = self.advance_held_torque(
                    *states[key],
                    bodies[key],
                    allocation["torque_body_nm"],
                    hold,
                    max_step_s=self.options.max_integration_step_s,
                )
                states[key] = q, omega
                impulse[key] += delta_impulse
                work[key] += delta_work
                fuel[key] = max(0.0, fuel[key] - allocation["fuel_flow_kg_s"] * hold)
                # Both the requested feedback and the physically allocated
                # commands are retained, including every saturated hold.
                history["requested_torque_body_nm"].append(
                    allocation["requested_torque_body_nm"].tolist()
                )
                for name, value in (
                    ("applied_torque_body_nm", allocation["torque_body_nm"].tolist()),
                    ("nozzle_commands_n", allocation["commands_n"].tolist()),
                    ("net_force_body_n", allocation["force_body_n"].tolist()),
                    ("fuel_flow_kg_s", allocation["fuel_flow_kg_s"]),
                    ("saturated", allocation["saturated"]),
                ):
                    history[name].append(value)
                append_state(key, index + 1)
            committed = index + 2
        complete = committed == len(times)
        final_properties = {
            key: replace(properties[key], fuel_kg=float(fuel[key])) for key in ids
        }
        bus_audit = {}
        for key in ids:
            q, omega = states[key]
            history = histories[key]
            final_energy = float(omega @ bodies[key] @ omega / 2)
            consumed = initial_fuel[key] - fuel[key]
            integrated_flow = float(
                np.dot(history["fuel_flow_kg_s"], np.diff(times[:committed]))
            )
            pointing = self._pointing_audit(
                history, times[:committed], bodies[key], observation_callback
            )
            passed = bool(
                complete
                and (pointing is None or pointing["passed"])
                and history["orientation_error_rad"][-1]
                <= self.options.max_final_orientation_error_rad
                and history["spin_error_rad_s"][-1]
                <= self.options.max_final_spin_error_rad_s
            )
            bus_audit[key] = {
                "passed": passed,
                "pointing": pointing,
                "difference_from_flight": self._flight_difference(
                    approach, key, q, omega
                ),
                "final_orientation_error_rad": history["orientation_error_rad"][-1],
                "final_spin_error_rad_s": history["spin_error_rad_s"][-1],
                "initial_orientation_error_rad": history["orientation_error_rad"][0],
                "initial_spin_error_rad_s": history["spin_error_rad_s"][0],
                "translation_fuel_debit_kg": translation[key],
                "attitude_fuel_consumed_kg": consumed,
                "fuel_remaining_kg": float(fuel[key]),
                "initial_wet_mass_kg": float(properties[key].mass_kg),
                "inertia_body_kg_m2": bodies[key].tolist(),
                "controller_inertia_body_kg_m2": inertias[key].tolist(),
                "total_mass_debit_fraction": float(
                    (translation[key] + consumed) / properties[key].mass_kg
                ),
                "fuel_balance_residual_kg": float(consumed - integrated_flow),
                "angular_impulse_eci_nm_s": impulse[key].tolist(),
                "angular_momentum_balance_residual_kg_m2_s": float(
                    np.linalg.norm(
                        _rotation(q) @ bodies[key] @ omega
                        - initial_momentum[key]
                        - impulse[key]
                    )
                ),
                "torque_work_j": float(work[key]),
                "rotational_energy_balance_residual_j": float(
                    final_energy - initial_energy[key] - work[key]
                ),
                "max_nozzle_force_n": float(
                    np.max(np.abs(history["nozzle_commands_n"]))
                )
                if committed > 1
                else 0.0,
                "max_net_force_n": float(
                    np.max(np.linalg.norm(history["net_force_body_n"], axis=1))
                )
                if committed > 1
                else 0.0,
                "saturated_holds": int(np.sum(history["saturated"])),
                "bus_orientation_independent_spherical_envelope_radius_m": float(
                    properties[key].body_radius_m
                ),
            }
        success = bool(
            complete and all(value["passed"] for value in bus_audit.values())
        )
        if complete and not success:
            message = "final_chaser_attitude_or_spin_gate_failed"
        assumptions = (
            "decoupled rotational replay; saved translational trajectory is not recomputed with attitude or fuel dynamics",
            "constant bus inertia in each replay; the heaviest and the lightest possible bus are both replayed, a mass that changes between them is not",
            (
                "injected target and bus attitude/rate observations; actual replay states and physical final gates remain distinct"
                if observation_callback
                else "exact bus attitude/rate feedback, synchronized target preview, continuous throttling and ideal paired nozzles"
            ),
            "no plume interaction, external disturbance torque, slosh, flexible structure or thruster errors; sensor errors require the explicit observation callback",
            "known spherical bus envelope is orientation independent; gripper is stowed during approach and its deployment sweep is not resolved",
            "translation propellant is a caller-supplied conservative debit; no translational actuator/fuel reconstruction is claimed",
            "SLERP pose and separately interpolated target rates form a numerical tracking reference, not certified physical target truth",
            "numerical RK4 with normalized quaternions; no interval integration or general saturated tracking theorem",
        )
        audit = {
            "model": "held_geometric_bus_attitude_with_nozzle_couples_v1",
            "reference": reference.to_dict(),
            "actuators": self.actuators.to_dict(),
            "buses": bus_audit,
            "timeline_complete": complete,
            "requested_end_time_s": float(times[-1]),
            "committed_end_time_s": float(times[committed - 1]),
            "control_period_s": float(self.options.control_period_s),
            "max_integration_step_s": float(self.options.max_integration_step_s),
            "natural_frequency_rad_s": float(self.options.natural_frequency_rad_s),
            "damping_ratio": float(self.options.damping_ratio),
            "default_initial_misalignment_rotvec_rad": self.options.initial_misalignment_rotvec_rad.tolist(),
            "explicit_initial_states": initial_states is not None,
            "observation_scope": "injected target/bus observations used by held feedback"
            if observation_callback
            else "exact bus feedback and recorded target reference",
            "inertia_model": "constant bus inertia at the initial wet mass and at the mass after every fuel debit; controller assumes the wet inertia",
            "max_final_orientation_error_rad": float(
                self.options.max_final_orientation_error_rad
            ),
            "max_final_spin_error_rad_s": float(
                self.options.max_final_spin_error_rad_s
            ),
            "approach_node_indices": np.searchsorted(
                times[:committed],
                reference.times_s[reference.times_s <= times[committed - 1]],
            ).tolist(),
            "capture_requires_successful_attitude_result": True,
        }
        return ChaserAttitudeResult(
            success,
            message,
            times[:committed].copy(),
            histories,
            audit,
            assumptions,
            final_properties,
        )
