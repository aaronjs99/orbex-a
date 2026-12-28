"""sensors.py: Truth-side bounded sensor sampling with versioned draw ordering.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.estimation.navigation.noise import PhysicalSlotNoise
from orbexa.estimation.navigation.records import SensorPacket, StudySensorProfile
from orbexa.estimation.navigation.visibility import OutageLedger
from orbexa.models.dynamics.reference_frame import exact
from orbexa.proofs.nonlinear import FRAME


def _reported_additive_support(reported, declared_error):
    """Outward additive support using reported binary64 values only.

    Hardware noise/bias declarations and draws are unchanged. Exact rational
    addition retains two reported-value ULPs for numerical measurement
    evaluation, including endpoint addition rounding.
    """
    return tuple(
        exact(error) + 2 * abs(exact(np.spacing(float(value))))
        for value, error in zip(reported, declared_error)
    )


class SensorSuite:
    """Truth-side packet generator; never inject this object into a planner."""

    def __init__(self, profile=None, *, visibility=None):
        """Create the generator, its seeded RNG and, if keyed, the noise field.

        Inputs: profile: StudySensorProfile, default StudySensorProfile();
        visibility: optional VisibilityGate. Without it every in-range sample is
        visible.
        State: sequence starts at 0, per-agent range biases are empty, no
        acquisition time has been recorded and the outage ledger is empty.
        """
        self.profile = profile or StudySensorProfile()
        self.visibility, self.outages = visibility, OutageLedger()
        self.rng = np.random.default_rng(self.profile.seed)
        self.noise = (
            PhysicalSlotNoise(
                self.profile.seed,
                self.profile.acquisition_period_s,
                self.profile.acquisition_epoch_s,
                self.profile.noise_time_quantum_s,
            )
            if self.profile.randomness_policy == "physical-slot-keyed-v1"
            else None
        )
        self.sequence, self.biases, self.last_acquisition_s = 0, {}, None

    def _uniform(self, slot, agent, channel, low=0.0, high=1.0, size=None):
        """Draw uniform values on [low, high) from the RNG or the keyed field.

        With the keyed policy the draw depends on slot, agent and channel only;
        slot None denotes a fixed per-agent value. Otherwise slot and channel are
        ignored and the seeded RNG stream advances.
        """
        if self.noise is None:
            return self.rng.uniform(low, high, size)
        return self.noise.uniform(slot, agent, channel, low, high, size)

    def _random(self, slot, agent, channel):
        """Draw one uniform value on [0, 1) from the RNG or the keyed field."""
        return (
            self.rng.random()
            if self.noise is None
            else self.noise.uniform(slot, agent, channel)
        )

    def _peers(self, agent, position, seeing, rotation):
        """Return the nearest chasers that a chaser measures.

        Inputs: its id and position (m), the positions of the chasers that see the target
        and the target rotation. A peer behind the target is left out. Without a
        visibility model nothing is hidden.
        """
        links = (
            self.profile.peer_links_in_view
            if agent in seeing
            else self.profile.peer_links
        )
        if not links:
            return ()
        clear = [
            peer
            for peer, other in seeing.items()
            if peer != agent
            and (
                self.visibility is None
                or self.visibility.clear_between(position, other, rotation)
            )
        ]
        clear.sort(key=lambda peer: float(np.linalg.norm(position - seeing[peer])))
        return clear[:links]

    def sample(
        self,
        *,
        q,
        physical_time_s,
        relative_states,
        target_rotation,
        target_angular_velocity,
        chaser_inertial_states=None,
    ):
        """Return the packets acquired at one physical time, or () when none are due.

        Inputs: q: unwrapped-anomaly event stored as acquired_q; physical_time_s:
            acquisition time in s; relative_states: agent to six truth relative
            components; target_rotation: 3x3 truth rotation; target_angular_velocity:
            three truth components in rad/s; chaser_inertial_states: optional agent
            to six truth inertial components (m, m/s) for GNSS packets.
        Outputs: tuple of SensorPacket. Each has a point acquisition time and a
        delivery time later by a uniform latency in [0, max_latency_s] and by
        processing_delay_s.
        Returns () without recording the time when it is less than
        acquisition_period_s after the last acquisition. A time inside a dropout burst
        is recorded and returns (). Range/bearing is omitted for an agent whose truth
        range is outside [minimum_range_m, maximum_range_m], from which the visibility
        gate or a failed sensor hides the target, or that drops out; the target pose,
        which the fleet shares, is omitted on a target dropout or while the target is
        hidden from every chaser. With peer links, a chaser from which the target is
        hidden measures the range and bearing from its nearest peers that see it. With
        ``peer_links_in_view``, a chaser that sees the target measures its nearest peers
        that see it as well.
        State: sets last_acquisition_s, advances sequence and caches range biases.
        Raises ValueError for a non-finite time, a time before the last acquisition,
        or non-finite or wrongly shaped truth inputs.
        """
        profile, time = self.profile, float(physical_time_s)
        if not math.isfinite(time):
            raise ValueError("Acquisition time must be finite")
        if self.last_acquisition_s is not None and time < self.last_acquisition_s:
            raise ValueError("Sensor sampling clock cannot run backward")
        if (
            self.last_acquisition_s is not None
            and time - self.last_acquisition_s < profile.acquisition_period_s
        ):
            return ()
        self.last_acquisition_s = time
        if any(float(lo) <= time <= float(hi) for lo, hi in profile.dropout_bursts_s):
            return ()
        rotation, omega = (
            np.asarray(target_rotation, dtype=float),
            np.asarray(target_angular_velocity, dtype=float),
        )
        if (
            rotation.shape != (3, 3)
            or omega.shape != (3,)
            or not np.all(np.isfinite(rotation))
            or not np.all(np.isfinite(omega))
        ):
            raise ValueError("Truth pose/rate must have finite declared shapes")
        slot = None if self.noise is None else self.noise.slot_at(time)
        packets = []

        def emit(
            agent, kind, value, radius, orientation_error=0, frame=FRAME, peer=None
        ):
            """Append one SensorPacket with the next sequence number.

            The packet's acquisition time is the sampled time, its delivery time adds a
            latency drawn on [0, max_latency_s] and the processing delay, and its error
            box is centered at zero with the given radius.
            """
            self.sequence += 1
            latency = profile.processing_delay_s + float(
                self._uniform(slot, agent, kind + ".latency", 0, profile.max_latency_s)
            )
            packets.append(
                SensorPacket(
                    self.sequence,
                    str(agent),
                    "synthetic-" + kind,
                    (q, q),
                    IntervalBox.point((time,)),
                    IntervalBox.point((time + latency,)),
                    kind,
                    tuple(value),
                    IntervalBox.from_center_radius((0,) * len(value), radius),
                    frame,
                    profile.fingerprint,
                    orientation_operator_error=orientation_error,
                    peer_id=peer,
                )
            )

        failed = {
            agent
            for agent, pairs in profile.hidden_target_s
            if any(float(lo) <= time <= float(hi) for lo, hi in pairs)
        }
        hidden, seeing = {}, {}
        for agent, relative in relative_states.items():
            state = np.asarray(relative, dtype=float)
            if state.shape != (6,) or not np.all(np.isfinite(state)):
                raise ValueError("Truth relative states require six finite components")
            if chaser_inertial_states is not None and agent in chaser_inertial_states:
                inertial = np.asarray(chaser_inertial_states[agent], dtype=float)
                if inertial.shape != (6,) or not np.all(np.isfinite(inertial)):
                    raise ValueError(
                        "Chaser GNSS truth has six finite inertial SI components"
                    )
                gnss_error = np.array(
                    (profile.gnss_position_error_m,) * 3
                    + (profile.gnss_velocity_error_m_s,) * 3
                )
                measured_gnss = inertial + self._uniform(
                    slot, agent, "chaser_gnss.noise", -gnss_error, gnss_error
                )
                emit(
                    agent,
                    "chaser_gnss",
                    measured_gnss,
                    _reported_additive_support(measured_gnss, gnss_error),
                    frame="inertial-cartesian-si-v1",
                )
            distance = float(np.linalg.norm(state[:3]))
            seen = str(agent) not in failed and (
                self.visibility is None
                or self.visibility(agent, state[:3], rotation).visible
            )
            if self.visibility is not None or profile.hidden_target_s:
                self.outages.record(agent, time, seen)
            (seeing if seen else hidden)[agent] = state[:3]
            if not seen:
                continue
            if (
                distance < profile.minimum_range_m
                or distance > profile.maximum_range_m
                or self._random(slot, agent, "range_bearing.dropout")
                < profile.dropout_probability
            ):
                continue
            bias = self.biases.setdefault(
                str(agent),
                float(
                    self._uniform(
                        None,
                        agent,
                        "range_bearing.bias",
                        -profile.range_bias_m,
                        profile.range_bias_m,
                    )
                ),
            )
            range_error = (
                profile.range_noise_m + profile.range_noise_relative * distance
            )
            value = [
                distance
                + bias
                + self._uniform(
                    slot, agent, "range_bearing.range_noise", -range_error, range_error
                )
            ]
            value.extend(
                state[:3] / distance
                + self._uniform(
                    slot,
                    agent,
                    "range_bearing.bearing_noise",
                    -profile.bearing_component_noise,
                    profile.bearing_component_noise,
                    3,
                )
            )
            # Do not normalize noisy bearings: the component support is exact.
            # Calibrate the support from the reported range, not the hidden
            # truth range (which would leak truth through packet metadata).
            rounding = exact(1e-12 + 8 * abs(np.spacing(value[0])))
            floor, bias_bound, proportional = map(
                exact,
                (
                    profile.range_noise_m,
                    profile.range_bias_m,
                    profile.range_noise_relative,
                ),
            )
            radius_upper = (exact(value[0]) + floor + bias_bound + rounding) / (
                1 - proportional
            )
            declared_error = floor + bias_bound + proportional * radius_upper + rounding
            emit(
                agent,
                "range_bearing",
                value,
                (declared_error,) + (profile.bearing_component_noise + 1e-12,) * 3,
            )
        for agent, position in (hidden | seeing).items():
            for peer in self._peers(agent, position, seeing, rotation):
                channel = "peer_range_bearing." + str(peer)
                if (
                    self._random(slot, agent, channel + ".dropout")
                    < profile.dropout_probability
                ):
                    continue
                baseline = position - seeing[peer]
                distance = float(np.linalg.norm(baseline))
                error = np.array(
                    (profile.peer_range_error_m,) + (profile.peer_bearing_error,) * 3
                )
                value = np.r_[distance, baseline / distance] + self._uniform(
                    slot, agent, channel + ".noise", -error, error
                )
                emit(
                    agent,
                    "peer_range_bearing",
                    value,
                    _reported_additive_support(value, error + 1e-12),
                    peer=str(peer),
                )
        if self.visibility is not None or profile.hidden_target_s:
            self.outages.record("target_pose", time, bool(seeing))
        if (
            seeing
            and self._random(slot, "target", "target_pose.dropout")
            >= profile.dropout_probability
        ):
            angle = self._uniform(
                slot,
                "target",
                "target_pose.angle",
                -profile.target_rotation_operator_error,
                profile.target_rotation_operator_error,
            )
            c, s = math.cos(angle), math.sin(angle)
            perturbation = np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))
            measured_rotation = perturbation @ rotation
            measured_omega = omega + self._uniform(
                slot,
                "target",
                "target_pose.rate_noise",
                -profile.target_rate_error_rad_s,
                profile.target_rate_error_rad_s,
                3,
            )
            rate_support = _reported_additive_support(
                measured_omega, (profile.target_rate_error_rad_s,) * 3
            )
            # Float matrix evaluation needs its own small, explicit study allowance.
            error = profile.target_rotation_operator_error + 1e-12
            emit(
                "target",
                "target_pose",
                tuple(measured_rotation.ravel()) + tuple(measured_omega),
                (error,) * 9 + rate_support,
                error,
            )
        return tuple(packets)
