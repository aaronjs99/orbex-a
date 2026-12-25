"""flight.py: Bus attitudes flown hold by hold while the approach is simulated.

The buses follow the feedback, the sensor errors and the time grid of the attitude
replay with full tanks (``attitude.py``). The simulated thrust of a chaser turns with
the attitude flown here. Quaternions are body-to-ECI, scalar last.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
from itertools import pairwise

import numpy as np
from orbexa.common.serialization import fingerprint
from orbexa.mission.attached.assembly.model import physical_inertia
from orbexa.models.geometry.mounting import mounting_frame
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class _Node:
    """Fleet state at a time where the feedback chose new torques.

    ``states`` holds (quaternion, body rate in rad/s) and ``torques`` the held body
    torque (N m) of each chaser from ``time_s`` (s) on.
    """

    time_s: float
    states: dict
    torques: dict


@dataclass(frozen=True)
class _Arc:
    """Bus rotation between two times of one hold, as a parabola of rotation vectors.

    At ``s`` seconds after ``start_s`` the bus is at ``rotation`` times the rotation by
    ``linear * s + quadratic * s**2`` (rad, body frame).
    """

    start_s: float
    rotation: np.ndarray
    linear: np.ndarray
    quadratic: np.ndarray

    def at(self, time_s):
        """Return the body-to-ECI matrix at a physical time (s) of the arc."""
        s = time_s - self.start_s
        turn = Rotation.from_rotvec((self.linear + self.quadratic * s) * s)
        return self.rotation @ turn.as_matrix()


class BusAttitudeFlight:
    """Fly the attitude of every chaser bus along the simulated approach.

    The feedback acts at the control period and after every mission update, on the
    navigation records available then. Thrust commands are resolved at the start of a
    hold with the measured attitude of the bus, extrapolated to the middle of the hold.
    """

    def __init__(self, tracker, observer, target, clock, normals):
        """Prepare the buses; they start at the first navigation record.

        Inputs:
            tracker: ChaserAttitudeTracker with the gains, nozzles and bus properties.
            observer: PastNavigationAttitudeObserver without records; it supplies the
                predicted target attitude and the measured bus attitude.
            target: simulated target (NonlinearTargetTruth), the source of the true
                attitude at the start and of the physical time.
            clock: reference clock of the mission.
            normals: chaser id to outward docking normal in the target body frame, in
                fleet order.
        """
        self.tracker, self.observer = tracker, observer
        self.target, self.clock = target, clock
        self.mounts = {key: mounting_frame(value) for key, value in normals.items()}
        self.inertias = {}
        for key in normals:
            bus = tracker.chasers.get(key, tracker.default_chaser)
            self.inertias[key] = physical_inertia(bus.mass_kg * bus.inertia_per_kg_m2)
        self.largest_turn_rad = 0.0
        self._nodes, self._start_s, self._periods = [], None, 1
        self._hold = self._arcs = self._resolved = None

    @cached_property
    def fingerprint(self):
        """Return the SHA-256 of the declared bus motion; it does not change in flight."""
        options = self.tracker.options
        return fingerprint(
            {
                "model": "bus-attitude-flight-v1",
                "actuators": self.tracker.actuators.to_dict(),
                "control_period_s": options.control_period_s,
                "max_integration_step_s": options.max_integration_step_s,
                "natural_frequency_rad_s": options.natural_frequency_rad_s,
                "damping_ratio": options.damping_ratio,
                "initial_misalignment_rotvec_rad": (
                    options.initial_misalignment_rotvec_rad.tolist()
                ),
                "mounts": {key: value.tolist() for key, value in self.mounts.items()},
                "inertias": {
                    key: value.tolist() for key, value in self.inertias.items()
                },
                "prediction_model": self.observer.public_model_id,
            }
        )

    def _state(self, key, time_s):
        """Return the quaternion and body rate of one bus at a time after a node."""
        node = next(node for node in reversed(self._nodes) if node.time_s <= time_s)
        quaternion, rate = node.states[key]
        if time_s == node.time_s:
            return quaternion, rate
        return self.tracker.advance_held_torque(
            quaternion,
            rate,
            self.inertias[key],
            node.torques[key],
            time_s - node.time_s,
            max_step_s=self.tracker.options.max_integration_step_s,
        )[:2]

    def _add_node(self, time_s):
        """Choose the torques of the fleet that are held from ``time_s`` (s) on."""
        states = {
            key: self._state(key, time_s)
            if self._nodes
            else self._initial_state(self.mounts[key])
            for key in self.mounts
        }
        seen = self.observer(
            time_s,
            {
                "chasers": {
                    key: {
                        "quaternion_body_to_eci": quaternion,
                        "angular_velocity_body_rad_s": rate,
                    }
                    for key, (quaternion, rate) in states.items()
                }
            },
        )
        target = (
            seen["target_rotation_body_to_eci"],
            seen["target_angular_velocity_body_rad_s"],
            seen["target_angular_acceleration_body_rad_s2"],
        )
        torques = {
            key: self.tracker.feedback(
                target, seen["chasers"][key], self.mounts[key], self.inertias[key]
            )["torque_body_nm"]
            for key in self.mounts
        }
        self._nodes.append(_Node(time_s, states, torques))

    def _initial_state(self, mount):
        """Return the quaternion and rate of a bus when the approach starts."""
        target = Rotation.from_quat(
            self.target.inertial_quaternion_at(self.target.current_q)
        )
        state = self.tracker.initial_state(target.as_matrix(), mount)
        return state.quaternion_body_to_eci, state.angular_velocity_body_rad_s

    def _extend(self, time_s):
        """Add the nodes of the control period that lie before ``time_s`` (s)."""
        period = self.tracker.options.control_period_s
        while (node := self._start_s + self._periods * period) < time_s:
            if node > self._nodes[-1].time_s:
                self._add_node(node)
            self._periods += 1

    def observe(self, record):
        """Take the navigation record of the present time and choose new torques.

        Inputs: ``record`` is a saved navigation record. Raises ValueError when it does
        not follow the earlier ones.
        """
        time_s = float(self.target.physical_time_at(self.target.current_q))
        if self._start_s is None:
            self._start_s = time_s
        else:
            self._extend(time_s)
        self.observer.add(record)
        self._add_node(time_s)

    def begin_hold(self, q, h):
        """Fly the buses through one hold and resolve its thrust commands.

        The buses do not depend on the commands, so a hold may be begun again. Inputs:
        start anomaly ``q`` and width ``h`` (rad).
        """
        middle = float(q + h / 2)
        start_s = float(self.target.physical_time_at(q))
        duration = float(h) / self.clock.point(middle).rate_s_inv
        end_s = start_s + duration
        self._extend(end_s)
        while len(self._nodes) > 1 and self._nodes[1].time_s <= start_s:
            self._nodes.pop(0)
        inside = [node.time_s for node in self._nodes if start_s < node.time_s < end_s]
        edges = [start_s, *inside, end_s]
        frame = np.asarray(self.clock.point(middle).rotation)
        self._hold = float(q), middle, float(q + h), start_s, duration
        self._arcs, self._resolved = {}, {}
        for number, key in enumerate(self.mounts):
            self._arcs[key] = [
                self._arc(key, first, last) for first, last in pairwise(edges)
            ]
            quaternion, rate = self._state(key, start_s)
            measured = self.observer.own_bus(
                number,
                start_s,
                {
                    "quaternion_body_to_eci": quaternion,
                    "angular_velocity_body_rad_s": rate,
                },
            )
            assumed = Rotation.from_quat(
                measured["quaternion_body_to_eci"]
            ) * Rotation.from_rotvec(
                measured["angular_velocity_body_rad_s"] * duration / 2
            )
            self._resolved[key] = frame, assumed.as_matrix().T @ frame
            for edge in (self._hold[0], self._hold[2]):
                turn = Rotation.from_matrix(self.turn(key, edge)).magnitude()
                self.largest_turn_rad = max(self.largest_turn_rad, float(turn))

    def _arc(self, key, first_s, last_s):
        """Fit the parabola through the start, the middle and the end of an interval."""
        start = Rotation.from_quat(self._state(key, first_s)[0])
        length = last_s - first_s
        half, full = (
            (start.inv() * Rotation.from_quat(self._state(key, time_s)[0])).as_rotvec()
            for time_s in (first_s + length / 2, last_s)
        )
        return _Arc(
            first_s,
            start.as_matrix(),
            (4 * half - full) / length,
            2 * (full - 2 * half) / length**2,
        )

    def turn(self, key, q):
        """Return the rotation of the thrust of one chaser from its commanded direction.

        Inputs: chaser id and anomaly ``q`` (rad) within the hold begun last.
        Outputs: 3x3 matrix in reference frame axes; the identity when the bus is where
        the commands of the hold assume it. Raises ValueError outside the hold.
        """
        start, middle, end, start_s, duration = self._hold
        if not start <= q <= end:
            raise ValueError("Bus attitude queried outside its hold")
        time_s = start_s + duration * (q - start) / (end - start)
        arcs = self._arcs[key]
        arc = next((arc for arc in reversed(arcs) if arc.start_s <= time_s), arcs[0])
        frame, resolved = self._resolved[key]
        angle = q - middle
        cosine, sine = np.cos(angle), np.sin(angle)
        advance = np.array([[cosine, sine, 0.0], [-sine, cosine, 0.0], [0.0, 0.0, 1.0]])
        return advance @ frame.T @ arc.at(time_s) @ resolved

    def as_dict(self):
        """Return the identity, the end state of every bus and the largest turn (rad)."""
        node = self._nodes[-1]
        return {
            "fingerprint": self.fingerprint,
            "end_time_s": node.time_s,
            "largest_turn_rad": self.largest_turn_rad,
            "final_states": {
                key: {
                    "quaternion_body_to_eci": quaternion.tolist(),
                    "angular_velocity_body_rad_s": rate.tolist(),
                }
                for key, (quaternion, rate) in node.states.items()
            },
        }
