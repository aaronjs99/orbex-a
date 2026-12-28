"""component_policy.py: Phases, references, horizons and weights of a composite deployment.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.control.mpc.references import sample_tracking_reference
from orbexa.mission.approach.models import MissionPhase


class CompositeDeploymentPolicy:
    """Reference policy that stages a composite deployment, then hands to docking."""

    def __init__(self, deployment):
        """Store the deployment with its config and target."""
        self.config, self.target = deployment.config, deployment.target
        self.deployment = deployment

    def initial_phase(self):
        """Return the rendezvous phase named carrier_departure."""
        return MissionPhase("carrier_departure", "rendezvous")

    def select_phase(self, phase, state, chasers):
        """Return the phase for the current fleet state.

        A docking phase is kept. Otherwise: carrier_departure at anomaly 0.0 or
        transfer before the transfer anomaly, deployment before the staging anomaly,
        docking once every staging margin is nonnegative, and staging if not.
        """
        if phase.operation == "docking":
            return phase
        if state.anomaly < self.deployment.transfer_anomaly:
            return MissionPhase(
                "carrier_departure" if state.anomaly == 0.0 else "transfer",
                "rendezvous",
            )
        if state.anomaly < self.deployment.staging_anomaly:
            return MissionPhase("deployment", "rendezvous")
        if all(value >= 0 for value in self.staging_margins(state, chasers).values()):
            return MissionPhase("docking", "docking")
        return MissionPhase("staging", "rendezvous")

    def rejoin(self, phase, state, chasers):
        """Start the reference at the present nominal states after a displacement."""
        if phase.operation == "docking":
            return None
        states = sorted(
            (chaser.docking_candidate_index, tuple(state.centers[chaser.chaser_id]))
            for chaser in chasers
        )
        return self.deployment.rejoin(state.anomaly, [value for _, value in states])

    def staging_margins(self, state, chasers):
        """Return named staging margins; a nonnegative value means satisfied.

        Includes reference_staged (anomaly minus the anomaly at which every reference is
        at its staging point) and, per chaser,
        nominal and actual position and velocity tolerance margins, signed distance
        to the target components for the nominal centre (less tube radius) and the
        actual state, and pair spacing for nominal and actual positions. Lengths in
        m, velocities in m per rad of anomaly.
        Raises ValueError if chasers are not the complete assigned fleet with unique
        IDs, if state values have the wrong shape, are not finite or have negative
        tube components, or if any margin is not finite.
        """
        if len(chasers) != self.deployment.count or len(
            {c.chaser_id for c in chasers}
        ) != len(chasers):
            raise ValueError("Composite staging requires its complete assigned fleet")
        options, config = self.deployment.options, self.config
        rotation = self.deployment.rotation_kinematics(state.anomaly)[0]
        margins, radii = (
            {
                "reference_staged": float(
                    state.anomaly - self.deployment.reference_staged_anomaly
                )
            },
            {},
        )
        for chaser in chasers:
            key = chaser.chaser_id
            center, actual, phi, omega = (
                np.asarray(mapping[key], dtype=float)
                for mapping in (state.centers, state.states, state.phi, state.omega)
            )
            if (
                center.shape != (6,)
                or actual.shape != (6,)
                or phi.shape != (3,)
                or omega.shape != (3,)
                or any(not np.all(np.isfinite(v)) for v in (center, actual, phi, omega))
                or np.any(phi < 0)
                or np.any(omega < 0)
            ):
                raise ValueError(
                    "Composite staging needs finite current states and nonnegative tube components"
                )
            reference = self.deployment.kinematics(
                chaser.docking_candidate_index, state.anomaly
            )[0]
            velocity_radius = phi + np.asarray(config.tube.sliding_gains) * omega
            radius = radii[key] = float(np.linalg.norm(omega))
            margins.update(
                {
                    key + ":position": options.staging_position_tolerance_m
                    - np.linalg.norm(np.abs(center[:3] - reference[:3]) + omega),
                    key + ":velocity": options.staging_velocity_tolerance_m_per_rad
                    - np.linalg.norm(
                        np.abs(center[3:] - reference[3:]) + velocity_radius
                    ),
                    key + ":actual_position": options.staging_position_tolerance_m
                    - np.linalg.norm(actual[:3] - reference[:3]),
                    key
                    + ":actual_velocity": options.staging_velocity_tolerance_m_per_rad
                    - np.linalg.norm(actual[3:] - reference[3:]),
                    key + ":nominal_components": self.target.geometry.signed_distance(
                        rotation.T @ center[:3]
                    )
                    - radius
                    - self.deployment.body_radius
                    - config.mission.target_barrier_clearance,
                    key + ":actual_components": self.target.geometry.signed_distance(
                        rotation.T @ actual[:3]
                    )
                    - self.deployment.body_radius
                    - config.mission.target_barrier_clearance,
                }
            )
        for i, chaser in enumerate(chasers):
            for other in chasers[i + 1 :]:
                first, second = chaser.chaser_id, other.chaser_id
                margins[first + "/" + second + ":nominal_spacing"] = (
                    np.linalg.norm(state.centers[first][:3] - state.centers[second][:3])
                    - config.mpc.min_chaser_separation
                    - radii[first]
                    - radii[second]
                )
                margins[first + "/" + second + ":actual_spacing"] = (
                    np.linalg.norm(state.states[first][:3] - state.states[second][:3])
                    - config.mpc.min_chaser_separation
                )
        if not all(np.isfinite(value) for value in margins.values()):
            raise ValueError("Composite staging margin is not finite")
        return {key: float(value) for key, value in margins.items()}

    def phase_reference_state(self, phase, chaser, state, anom):
        """Return the reference state for a chaser at anomaly anom (rad).

        Docking uses the target's docking state at the chaser's docking point;
        otherwise the deployment's reference-orbit-frame state is used. The state
        argument is not used.
        """
        if phase.operation == "docking":
            return self.target.docking_state(chaser.docking_point_body, anom)
        return self.deployment.kinematics(chaser.docking_candidate_index, anom)[0]

    def phase_reference_preview(self, phase, chaser, anom, horizon_steps, dynamics):
        """Return the reference states and feedforward inputs over the horizon.

        The motion of the docking point, or of the deployment reference before docking,
        is sampled at horizon_steps anomalies from anom spaced by the anomaly step.
        """
        if phase.operation == "docking":

            def state_at(value):
                """Return the docking-point state at anomaly value."""
                return self.target.docking_state(chaser.docking_point_body, value)

            def derivative_at(value):
                """Return the anomaly derivative of the docking-point state."""
                state = state_at(value)
                acceleration = self.target.docking_acceleration(
                    chaser.docking_point_body, value
                )
                return np.concatenate((state[3:], acceleration))
        else:
            index = chaser.docking_candidate_index

            def state_at(value):
                """Return the deployment reference state at anomaly value."""
                return self.deployment.kinematics(index, value)[0]

            def derivative_at(value):
                """Return the anomaly derivative of the deployment reference state."""
                return self.deployment.kinematics(index, value)[1]

        return sample_tracking_reference(
            anom + np.arange(horizon_steps) * self.config.anom_step,
            state_at,
            derivative_at,
            dynamics.state_matrix,
            dynamics.input_matrix,
            dynamics.disturbance,
        )

    def phase_state_weights(self, phase):
        """Return a copy of the MPC state weight matrix Q for the phase.

        For docking, the position, velocity and cross blocks are scaled by the
        configured docking weight factors (cross blocks by their geometric mean).
        """
        weights = np.asarray(self.config.mpc.Q, dtype=float).copy()
        if phase.operation == "docking":
            position_factor = self.config.mission.docking_position_weight_factor
            velocity_factor = self.config.mission.docking_velocity_weight_factor
            weights[:3, :3] *= position_factor
            weights[3:, 3:] *= velocity_factor
            cross_factor = np.sqrt(position_factor * velocity_factor)
            weights[:3, 3:] *= cross_factor
            weights[3:, :3] *= cross_factor
        return weights

    def horizon_steps_for_phase(self, phase):
        """Return the horizon length in nodes for the phase.

        This is config.mpc.horizon_steps for the phase operation, defaulting to 10.
        """
        return int(self.config.mpc.horizon_steps.get(phase.operation, 10))

    def configured_horizon_metadata(self):
        """Return the configured horizon length by phase operation for the record."""
        return {key: int(value) for key, value in self.config.mpc.horizon_steps.items()}

    def scenario_metadata(self):
        """Return the deployment's scenario metadata."""
        return self.deployment.scenario_metadata()
