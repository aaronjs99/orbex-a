"""drift_flight.py: Simulated drift of a fleet after its last burns, to check its proof.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.models.dynamics.attitude import body_rate_derivative
from orbexa.models.dynamics.relative import acceleration
from orbexa.proofs.clearance import TARGET, nearest_direction
from scipy.integrate import solve_ivp
from scipy.spatial.transform import Rotation


class DriftFlight:
    """Simulate the true drift of a fleet and compare its distances with the proof.

    Inputs: the ``NonlinearRelativeDynamics`` and the ``NonlinearTargetTruth`` of the
    simulation, the realization of the thrusters, and the corners (parts, corners, 3) of
    the target (m, body axes).
    """

    # Times per interval between two output times of the proof, and per window beside the
    # target.
    samples, window_samples = 20, 2

    def __init__(self, truth, target, actuator, parts):
        """Store the simulated spacecraft."""
        self.truth, self.target = truth, target
        self.actuator, self.parts = actuator, parts

    def __call__(self, relative_states, stop):
        """Return the smallest distance (m) of every pair and its least excess (m).

        The excess is the simulated distance minus the proved one in the same interval. A
        chaser beside the target also gets the smallest room (m) between its sphere and the
        body of the target, and the least excess of that distance.

        Inputs: the true relative state of every chaser at the stop, and the DriftStop.
        """
        q, fleet = stop.q, stop.drift
        target = self.target.inertial_state_at(q)
        states = np.array(list(relative_states.values()))
        starts = [target, *self.truth.clock.to_inertial(states, q, target)]
        parameters = self.truth.parameters
        sigma = parameters["sigma_target"], parameters["sigma_chaser"]
        times = np.array(fleet.times_s)
        paths = {
            key: self._path(
                start, sigma[index > 0], *self._thrust(key, stop), times[-1]
            )
            for index, (key, start) in enumerate(
                zip((TARGET, *relative_states), starts)
            )
        }
        times = np.linspace(times[:-1], times[1:], self.samples + 1, axis=1)
        places = {key: path(times) for key, path in paths.items()}
        result = []
        for pair in fleet.pairs:
            distance = np.linalg.norm(places[pair.second] - places[pair.first], axis=2)
            smallest = distance.min(axis=1)
            row = {
                "spacecraft": (pair.first, pair.second),
                "smallest_m": float(smallest.min()),
                "least_excess_m": float((smallest - pair.proved_m).min()),
            }
            if pair.body is not None:
                row |= self._beside(pair.body, paths[TARGET], paths[pair.second], q)
            result.append(row)
        return result

    def _thrust(self, key, stop):
        """Return the acceleration (m/s^2, inertial) and the duration (s) of a burn."""
        burn = stop.burns.get(key, np.zeros(3))
        size, point = np.linalg.norm(burn), self.truth.clock.point(stop.q)
        if size == 0:
            return np.zeros(3), 0.0
        push = self.actuator.apply(key, stop.acceleration * burn / size, stop.q)
        return (
            point.rate_s_inv**2 * np.asarray(point.rotation) @ push,
            size / stop.acceleration / point.rate_s_inv,
        )

    def _path(self, start, sigma, push, burn_s, end_s):
        """Return the function from an array of times (s) to the inertial positions (m).

        Inputs: the inertial state at the stop, the drag parameter (m^2/kg), the
        acceleration (m/s^2) and the duration (s) of the burn, and the end of the drift (s).
        """
        truth = self.truth

        def rhs(_, state, push):
            """Return the derivative of the inertial state with respect to time."""
            force = acceleration(
                state, truth.model, truth.parameters, truth.arithmetic, sigma
            )
            return [*state[3:], *(force + push)]

        legs = []
        for begin, end, thrust in ((0.0, burn_s, push), (burn_s, end_s, 0 * push)):
            if end > begin:
                legs.append(self._solved(rhs, (begin, end), start, (thrust,)))
                start = legs[-1](end)

        def places(times):
            """Return the positions with one more axis than the times."""
            flat = np.ravel(times)
            states = legs[-1](flat)
            early = flat < burn_s
            if early.any():
                states[:, early] = legs[0](flat[early])
            return np.moveaxis(states[:3].reshape(3, *np.shape(times)), 0, -1)

        return places

    def _beside(self, body, target, chaser, q):
        """Return the smallest room (m) beside the target and its least excess (m).

        Inputs: the BodyClearance, the paths of the target and of the chaser, and the
        anomaly (rad) of the stop.
        """
        times = np.linspace(*body.windows_s.T, self.window_samples + 1, axis=1)
        places = chaser(times) - target(times)
        turns = self._attitude(q, target, times[-1, -1])(times.ravel())[:4].T
        turns = Rotation.from_quat(turns)
        points = turns.inv().apply(places.reshape(-1, 3))
        ends = np.repeat(points[:, None], len(self.parts), axis=0)
        ends = np.repeat(ends, 2, axis=1)
        corners = np.tile(self.parts, (len(points), 1, 1))
        aims = nearest_direction(ends, np.zeros((*ends.shape, 1)), corners)
        gap = np.einsum("na,na->n", aims, ends[:, 0])
        gap -= np.einsum("na,nca->nc", aims, corners).max(axis=1)
        gap = gap.reshape(len(times), -1).min(axis=1)
        return {
            "smallest_room_beside_target_m": float(gap.min() - body.required_m),
            "least_excess_beside_target_m": float((gap - body.proved_m).min()),
        }

    def _attitude(self, q, place, end_s):
        """Return the solution for the quaternion and the body rate (rad/s) of the target.

        Inputs: the anomaly (rad) of the stop, the path of the target and the last time (s).
        """
        truth, inertia = self.target, self.target.inertia
        mu = float(truth.model.mu_m3_s2[0])

        def rhs(time, state):
            """Return the derivative of the state with respect to time."""
            vector, scalar, rate = state[:3], state[3], state[4:]
            torque = np.zeros(3)
            if truth.gravity_gradient:
                position = place(time)
                radius = np.linalg.norm(position)
                radial = Rotation.from_quat(state[:4]).inv().apply(position / radius)
                torque = 3 * mu / radius**3 * np.cross(radial, inertia @ radial)
            return [
                *(scalar * rate + np.cross(vector, rate)) / 2,
                -vector @ rate / 2,
                *body_rate_derivative(rate, inertia, torque),
            ]

        start = [*truth.inertial_quaternion_at(q), *truth.body_angular_velocity_at(q)]
        return self._solved(rhs, (0.0, end_s), start)

    @staticmethod
    def _solved(rhs, span, start, args=()):
        """Return the dense solution of a differential equation over a time span (s)."""
        path = solve_ivp(
            rhs,
            span,
            start,
            method="DOP853",
            dense_output=True,
            rtol=1e-13,
            atol=1e-9,
            args=args,
        )
        if not path.success:
            raise RuntimeError("The simulated drift failed: " + str(path.message))
        return path.sol
