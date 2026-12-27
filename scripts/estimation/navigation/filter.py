"""filter.py: Bounded navigation consuming declared priors, proved flow and packets.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections import deque
from typing import NamedTuple

from orbexa.common.intervals import (
    _ARB_LOCK,
    IntervalBox,
    _Arithmetic,
    _sqrt_upper,
)
from orbexa.common.metering import unmetered
from orbexa.common.serialization import text_digest
from orbexa.estimation.navigation.boxes import _product, intersect
from orbexa.estimation.navigation.moments import AccelerationMoments
from orbexa.estimation.navigation.records import NavigationEstimate, PacketLog
from orbexa.estimation.navigation.target_pose import (
    infer_target_ephemeris,
    propagate_pose_estimate,
)
from orbexa.estimation.navigation.triangulation import sight_slabs, slab_enclosure
from orbexa.models.dynamics.reference_frame import bounds, exact
from orbexa.proofs.nonlinear import FRAME, MODEL


class PositionFix(NamedTuple):
    """One measured position of a chaser relative to the target.

    ``event`` is the anomaly of the measurement (rad) and ``position`` its box (m). A
    chaser that measured the target itself also has the pair of bounds of its
    ``distance`` (m), the box ``direction`` of the unit vector from the target to the
    chaser, and ``uncorrected``, the position without the persistent part of the range
    error. These are None for a position that follows from peers alone.
    """

    event: object
    position: IntervalBox
    distance: tuple | None = None
    direction: IntervalBox | None = None
    uncorrected: IntervalBox | None = None

    def slabs(self):
        """Return the slabs around the measured line of sight; none without one."""
        if self.direction is None:
            return ()
        return sight_slabs(self.distance, self.direction)

    def displacement(self, earlier, persistent):
        """Return a box around the motion since an earlier fix (m).

        Inputs: ``persistent`` bounds the range error b that both fixes share (m). The
        two positions differ by the uncorrected ones minus b times the change of the
        direction. The error b itself cancels.
        """
        plain = self._difference(self.position, earlier.position)
        if self.uncorrected is None or earlier.uncorrected is None:
            return plain
        turn = self._difference(self.direction, earlier.direction)
        slack = tuple(
            persistent * max(abs(a), abs(b)) for a, b in zip(turn.lower, turn.upper)
        )
        shared = self._difference(self.uncorrected, earlier.uncorrected)
        return intersect(
            plain,
            IntervalBox(
                tuple(a - s for a, s in zip(shared.lower, slack)),
                tuple(b + s for b, s in zip(shared.upper, slack)),
            ),
        )

    @staticmethod
    def _difference(later, earlier):
        """Return the box of a point of one box minus a point of another."""
        return IntervalBox(
            tuple(a - b for a, b in zip(later.lower, earlier.upper)),
            tuple(a - b for a, b in zip(later.upper, earlier.lower)),
        )


class PeerLink(NamedTuple):
    """Measured vector from a peer to the chaser that saw it (m)."""

    observer: str
    peer: str
    baseline: IntervalBox

    def seen_from(self, agent):
        """Return the other chaser and the box of the vector from it to ``agent``."""
        if agent == self.observer:
            return self.peer, self.baseline
        return self.observer, IntervalBox(
            tuple(-value for value in self.baseline.upper),
            tuple(-value for value in self.baseline.lower),
        )


class BoundedNavigationFilter:
    """Set prediction/intersection with no truth center or covariance shortcut.

    ``meter`` measures the work that each spacecraft needs for itself.
    """

    # Range and bearing from the target, and from another chaser that sees the target.
    RANGE_BEARING = ("range_bearing", "peer_range_bearing")

    def __init__(
        self,
        initial_relative_boxes,
        target_ephemeris_box,
        clock,
        model,
        initial_q=0,
        initial_time_s=(0, 0),
        *,
        history_length=512,
        initial_target_rotation=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
        initial_target_rotation_error=2,
        target_rate_bound_rad_s="0.1",
        target_acceleration_bound_rad_s2="0.001",
        sensor_fingerprints=(),
        initial_target_rate_box=None,
        persistent_range_error_m=0,
    ):
        """Store the priors and validate them.

        Inputs: initial_relative_boxes: agent to six-state IntervalBox;
            target_ephemeris_box: six-state IntervalBox; clock, model: identity
            sources for fingerprints; initial_q: unwrapped anomaly; initial_time_s:
            physical-time enclosure in s (pair or IntervalBox); history_length:
            maximum retained holds and observations per agent;
            initial_target_rotation: 3x3 matrix; initial_target_rotation_error:
            operator-error bound; target_rate_bound_rad_s and
            target_acceleration_bound_rad_s2: norm bounds; sensor_fingerprints:
            allowed sensor model fingerprints (if empty, the first admitted packet
            sets one);
            initial_target_rate_box: body-rate box in rad/s, default a cube of
            half-width target_rate_bound_rad_s;
            persistent_range_error_m: part of the range error bound that covers an error
            which is the same in every range of a chaser.
        Raises ValueError for an empty prior, a non-six-state box, a history_length
        that is a bool or below 1, a negative error or bound, a rate box that is not
        a three-dimensional IntervalBox, a rate box whose norm exceeds
        target_rate_bound_rad_s, or a negative persistent error.
        """
        self.boxes, self.target = dict(initial_relative_boxes), target_ephemeris_box
        if (
            not self.boxes
            or any(box.dimension != 6 for box in self.boxes.values())
            or self.target.dimension != 6
            or isinstance(history_length, bool)
            or history_length < 1
        ):
            raise ValueError(
                "Navigation requires a finite nonempty six-state prior and history"
            )
        self.clock, self.model, self.q = clock, model, exact(initial_q)
        self.time = (
            initial_time_s
            if isinstance(initial_time_s, IntervalBox)
            else IntervalBox(*zip(bounds(initial_time_s)))
        )
        self.rotation = tuple(tuple(map(exact, row)) for row in initial_target_rotation)
        self.rotation_error = exact(initial_target_rotation_error)
        self.rate_bound = exact(target_rate_bound_rad_s)
        self.acceleration_bound = exact(target_acceleration_bound_rad_s2)
        self.persistent_range_error = exact(persistent_range_error_m)
        if (
            self.rotation_error < 0
            or self.rate_bound < 0
            or self.acceleration_bound < 0
            or self.persistent_range_error < 0
        ):
            raise ValueError("Pose, rate and range error bounds must be nonnegative")
        self.omega = (
            IntervalBox.from_center_radius((0, 0, 0), (self.rate_bound,) * 3)
            if initial_target_rate_box is None
            else initial_target_rate_box
        )
        if not isinstance(self.omega, IntervalBox) or self.omega.dimension != 3:
            raise ValueError(
                "Initial target angular velocity requires a three-state body-rate box"
            )
        if initial_target_rate_box is not None and (
            _sqrt_upper(
                sum(
                    max(abs(lo), abs(hi)) ** 2
                    for lo, hi in zip(self.omega.lower, self.omega.upper)
                )
            )
            > self.rate_bound
        ):
            raise ValueError(
                "Initial target body-rate box exceeds the declared norm bound"
            )
        self.history = deque(maxlen=int(history_length))
        self.acceleration_moments = {
            key: AccelerationMoments(int(history_length)) for key in self.boxes
        }
        self.position_observations = {
            key: deque(maxlen=int(history_length)) for key in self.boxes
        }
        self.peer_links = {}
        self.packet_ids, self.sensor_ids = PacketLog(), set()
        self.packet_history_id = text_digest("")
        self.allowed_sensor_ids = set(sensor_fingerprints)
        self.attitude_flow = None
        self.meter = unmetered
        self.status, self.reason = "VALID", "Initial declared navigation prior"

    def _coasted_rate(self, end):
        """Return the body-rate box (rad/s) that the verified attitude flow proves.

        Every motion that starts in the rate box at the last verification stays inside
        the flow, so its enclosure at the anomaly ``end`` (rad) contains the true rate.
        """
        import flint

        segment = self.attitude_flow.segment_at(end)
        with _ARB_LOCK, flint.ctx.workprec(128):
            ar = _Arithmetic(flint)
            nominal = ar.box(segment.nominal_rate(end, end, ar))
        return IntervalBox(
            tuple(lo - e for lo, e in zip(nominal.lower, segment.rate_error)),
            tuple(hi + e for hi, e in zip(nominal.upper, segment.rate_error)),
        )

    def predict(self, flows_by_agent, target_flow):
        """Advance every agent and the target through one proved simultaneous hold.

        Inputs: flows_by_agent: agent to proved relative flow; target_flow: proved
            target flow.
        Outputs: the NavigationEstimate after prediction.
        State: appends the hold to history, replaces the boxes with the flow
        endpoints, moves q and the physical-time enclosure to the target flow's end,
        propagates the rotation estimate, and widens the rate box by
        target_acceleration_bound_rad_s2 times the elapsed physical time upper bound.
        After an attitude flow was verified, the rate box is also cut to the rates that
        the flow proves. A gap in the pose measurements then grows the box only as fast
        as the proved rotation spreads.
        Raises ValueError when the filter is INCONSISTENT, the hold ends after the
        verified attitude flow, flows do not cover exactly
        the filter's agents, any flow is unproven, or a flow or target flow does not
        match the retained prior, start anomaly, hold width, or model, clock and
        target fingerprints.
        """
        if self.status == "INCONSISTENT":
            raise ValueError("An inconsistent navigation filter cannot resume silently")
        if set(flows_by_agent) != set(self.boxes) or not target_flow.proven:
            raise ValueError(
                "Complete proved simultaneous fleet prediction is required"
            )
        if (
            not target_flow.initial_state.contains(self.target)
            or target_flow.model_bounds.get("target_model_fingerprint")
            != self.model.target_fingerprint
            or target_flow.model_bounds.get("clock_fingerprint")
            != self.clock.fingerprint
        ):
            raise ValueError(
                "Target prediction does not enclose its retained prior or identity"
            )
        for key, flow in flows_by_agent.items():
            if (
                not flow.proven
                or flow.model != MODEL
                or flow.frame != FRAME
                or flow.start_anomaly != (self.q, self.q)
                or flow.hold_width[0] != flow.hold_width[1]
                or not flow.initial_state.contains(self.boxes[key])
                or flow.model_bounds.get("plant_fingerprint") != self.model.fingerprint
                or flow.model_bounds.get("clock_fingerprint") != self.clock.fingerprint
                or flow.model_bounds.get("target_flow_fingerprint")
                != target_flow.fingerprint
                or flow.start_anomaly != target_flow.start_anomaly
                or flow.hold_width != target_flow.hold_width
            ):
                raise ValueError(
                    "Relative prediction changed a prior, clock, model or target identity"
                )
        first = next(iter(flows_by_agent.values()))
        end = self.q + first.hold_width[1]
        if any(flow.hold_width != first.hold_width for flow in flows_by_agent.values()):
            raise ValueError("Navigation fleet clocks must be simultaneous")
        coasted = None if self.attitude_flow is None else self._coasted_rate(end)
        old_time, old_q = self.time, self.q
        self.history.append(
            {
                "start": self.q,
                "end": end,
                "initial": dict(self.boxes),
                "flows": dict(flows_by_agent),
                "target_flow": target_flow,
            }
        )
        for key, flow in flows_by_agent.items():
            with self.meter.own(key):
                self.acceleration_moments[key].append(self.q, flow.segments)
        self.boxes = {key: flow.endpoint for key, flow in flows_by_agent.items()}
        new_time = target_flow.physical_time_endpoint
        self.rotation, self.rotation_error = propagate_pose_estimate(
            self.rotation,
            self.rotation_error,
            self.omega,
            old_q,
            end,
            old_time,
            new_time,
            self.clock,
            self.acceleration_bound,
        )
        self.target, self.q, self.time = target_flow.endpoint, end, new_time
        elapsed = max(exact(0), self.time.upper[0] - old_time.lower[0])
        padding = self.acceleration_bound * elapsed
        self.omega = IntervalBox(
            tuple(v - padding for v in self.omega.lower),
            tuple(v + padding for v in self.omega.upper),
        )
        if coasted is not None:
            self.omega = intersect(self.omega, coasted)
        self.reason = "Validated prediction; no observation narrowing"
        return self.estimate()

    def _retained(self, agent, event):
        """Return the state box of a chaser at the start of a retained hold, or None."""
        return next(
            (
                hold["initial"][agent]
                for hold in reversed(self.history)
                if hold["start"] == event
            ),
            None,
        )

    def _state(self, agent, event):
        """Return the state box of a chaser now or at a retained event, or None."""
        return self.boxes[agent] if event == self.q else self._retained(agent, event)

    @staticmethod
    def _measured(packet):
        """Return the true distance (pair) and direction (box) that a packet allows.

        The packet error box is measurement minus true value, so the true range and
        bearing components are the value minus the support. Raises ValueError when the
        packet does not have four components or the range support is not proved positive.
        """
        if len(packet.value) != 4:
            raise ValueError("Range/bearing packet has four components")
        # The packet support is measurement-minus-true, so invert by subtraction.
        support = packet.deterministic_error_box
        true = tuple(
            (v - hi, v - lo)
            for v, lo, hi in zip(packet.value, support.lower, support.upper)
        )
        if true[0][0] <= 0:
            raise ValueError("Range support is not proved positive")
        return true[0], IntervalBox(*zip(*true[1:]))

    def _position_fix(self, packet):
        """Return the PositionFix implied by a range/bearing packet from the target.

        Components of the position are the interval products of the range with each
        bearing component. The support of the range includes the persistent error, which
        the uncorrected position leaves out.
        """
        distance, direction = self._measured(packet)
        (near, far), shared = distance, self.persistent_range_error
        return PositionFix(
            packet.acquired_q[0],
            self._along(distance, direction),
            distance,
            direction,
            self._along((near + shared, far - shared), direction),
        )

    def _fix_at(self, agent, event):
        """Return the stored fix of a chaser at one event, or None."""
        return next(
            (fix for fix in self.position_observations[agent] if fix.event == event),
            None,
        )

    def _link(self, packet):
        """Store what one chaser measured of another; return False if it is of no use.

        A packet without a single event, from before the retained holds or about an
        unknown chaser is left out.
        """
        event, peer = packet.acquired_q[0], packet.peer_id
        if (
            packet.acquired_q != (event, event)
            or peer not in self.boxes
            or self._state(peer, event) is None
        ):
            return False
        baseline = self._along(*self._measured(packet))
        self.peer_links.setdefault(event, []).append(
            PeerLink(packet.agent_id, peer, baseline)
        )
        return True

    def _locate(self, agent, event):
        """Narrow one chaser with all that it and its peers measured at one event.

        A peer at p_j with the vector d from it to the chaser gives p_i = p_j + d. Every
        slab around p_j and the state box of the peer then also hold p_i, moved by the
        box of d. The errors of the peers are added in full, so the result stays valid
        although several chasers use the same measurement.
        """
        state = self._state(agent, event)
        if state is None:
            return
        own = self._fix_at(agent, event)
        boxes, slabs = [IntervalBox(state.lower[:3], state.upper[:3])], []
        if own is not None:
            boxes.append(own.position)
            slabs += own.slabs()
        for link in self.peer_links[event]:
            if agent not in (link.observer, link.peer):
                continue
            other, baseline = link.seen_from(agent)
            boxes.append(self._sum(self._state(other, event), baseline))
            fix = self._fix_at(other, event)
            if fix is not None:
                boxes.append(self._sum(fix.position, baseline))
                slabs += (slab.moved(baseline) for slab in fix.slabs())
        box = slab_enclosure(boxes, slabs)
        if box is None:
            self.status, self.reason = (
                "INCONSISTENT",
                "Measurements between chasers contradict the retained enclosures",
            )
            return
        fix = PositionFix(event, box) if own is None else own._replace(position=box)
        narrowed, reason = self._narrowed(agent, fix, (event, event))
        if not narrowed:
            self.status, self.reason = "INCONSISTENT", reason
            return
        self.boxes[agent] = narrowed
        self._remember(agent, fix)

    def _remember(self, agent, fix):
        """Store a fix of a chaser. It replaces a fix of the same event, whose position
        box is kept too. Boxes that do not meet make the filter INCONSISTENT."""
        fixes, old = self.position_observations[agent], self._fix_at(agent, fix.event)
        if old is None:
            fixes.append(fix)
            return
        position = intersect(old.position, fix.position)
        if position is None:
            self.status, self.reason = (
                "INCONSISTENT",
                "Two positions of one chaser at one event do not meet",
            )
            return
        fixes[fixes.index(old)] = fix._replace(position=position)

    @staticmethod
    def _sum(state, offset):
        """Return the box of the position part of a state plus a vector of a box."""
        return IntervalBox(
            tuple(a + b for a, b in zip(state.lower, offset.lower)),
            tuple(a + b for a, b in zip(state.upper, offset.upper)),
        )

    @staticmethod
    def _along(distance, direction):
        """Return the box of a distance times the components of a direction."""
        return IntervalBox(
            *zip(
                *(
                    _product(distance, component)
                    for component in zip(direction.lower, direction.upper)
                )
            )
        )

    def _constrain(self, box, position):
        """Intersect box with the box fixing its position part to position.

        Outputs: IntervalBox with the velocity bounds of box kept, or None if empty.
        """
        return intersect(
            box,
            IntervalBox(position.lower + box.lower[3:], position.upper + box.upper[3:]),
        )

    def _velocity_constraint(self, agent, fix):
        """Intersect genuine short and long position-baseline constraints.

        The longest baseline alone eventually magnifies acceleration
        uncertainty. A logarithmic set retains the short-baseline information
        without assuming an independent sensor draw or a measured velocity.
        """
        earliest = self.history[0]["start"] if self.history else self.q
        acquired = fix.event
        previous = [
            earlier
            for earlier in self.position_observations[agent]
            if earliest <= earlier.event < acquired
        ]
        if not previous:
            return None
        original_first_q = previous[0].event
        previous.sort(key=lambda earlier: earlier.event)
        indexes, lookback = (
            {
                0,
                next(
                    i
                    for i, earlier in enumerate(previous)
                    if earlier.event == original_first_q
                ),
            },
            1,
        )
        while lookback <= len(previous):
            indexes.add(len(previous) - lookback)
            lookback *= 2
        selected = tuple(previous[index] for index in sorted(indexes))
        integrals = self.acceleration_moments[agent].integrals(
            tuple(earlier.event for earlier in selected), acquired
        )
        result = None
        for earlier, integral in zip(selected, integrals):
            if integral is None:
                continue
            # w(q1) = (p1 - p0)/dq + integral((s - q0)*w'(s), q0, q1)/dq
            lower, upper = integral
            duration = acquired - earlier.event
            motion = fix.displacement(earlier, self.persistent_range_error)
            if motion is not None:
                candidate = IntervalBox(
                    tuple((a + b) / duration for a, b in zip(motion.lower, lower)),
                    tuple((a + b) / duration for a, b in zip(motion.upper, upper)),
                )
                result = candidate if result is None else intersect(result, candidate)
            if motion is None or result is None:
                self.status, self.reason = (
                    "INCONSISTENT",
                    "Linked position and acceleration supports imply disjoint velocities",
                )
                raise ValueError(self.reason)
        return result

    def _observation_state(self, box, position, velocity=None):
        """Intersect box with the position constraint and, if given, the velocity one.

        Outputs: IntervalBox, or None when any intersection is empty.
        """
        constrained = self._constrain(box, position)
        if constrained is None or velocity is None:
            return constrained
        return intersect(
            constrained,
            IntervalBox(
                constrained.lower[:3] + velocity.lower,
                constrained.upper[:3] + velocity.upper,
            ),
        )

    def _narrowed(self, agent, fix, acquired):
        """Return the state box of a chaser after a measured position, and the reason.

        Inputs: ``acquired`` holds the bounds of the acquisition event. The box is as in
        ``_delayed``.
        """
        velocity = (
            self._velocity_constraint(agent, fix)
            if acquired[0] == acquired[1]
            else None
        )
        if acquired == (self.q, self.q):
            box = self._observation_state(self.boxes[agent], fix.position, velocity)
            reason = "Current processed range/bearing support intersection"
        else:
            box, reason = self._delayed(agent, acquired, fix.position, velocity)
        if box and velocity is not None:
            reason += "; velocity constrained by certified acceleration integral"
        return box, reason

    def _delayed(self, agent, acquired, position, velocity=None):
        """Carry a measured position from its acquisition event to q.

        The proved flows of the holds since then bound the acceleration of the true
        motion, so their moments carry the narrowed box in one step.
        Outputs: (box, reason). (None, reason) retains the state without narrowing
        when ``acquired`` is not a single event or the event is not the start of a
        retained hold. (False, reason) means the observation contradicts the box at its
        acquisition event. Otherwise box is the intersection of the current agent box
        with the carried box (None if empty).
        """
        if acquired[0] != acquired[1]:
            return None, "Uncertain acquisition event retained without narrowing"
        event = acquired[0]
        prior = self._retained(agent, event)
        if prior is None:
            return (
                None,
                "Acquisition event outside finite prediction history; retained without narrowing",
            )
        candidate = self._observation_state(prior, position, velocity)
        if candidate is None:
            return False, "Delayed observation contradicts its acquisition prior"
        carried = self.acceleration_moments[agent].carried(candidate, event, self.q)
        return intersect(
            self.boxes[agent], carried
        ), "Delayed observation replayed through certified holds"

    def _gnss(self, packet):
        """Return the target ephemeris box inferred from a chaser GNSS packet.

        Outputs: the inferred box at the current event. For an earlier single
        acquisition event the box is carried to the current q with the derivatives that
        the retained target flows prove. None when acquired_q is not a single event or
        the event is outside history. False when the inferred box does not meet the
        target flow's initial state at the acquisition event.
        """
        if packet.acquired_q == (self.q, self.q):
            return infer_target_ephemeris(
                packet, self.boxes[packet.agent_id], self.clock
            )
        if packet.acquired_q[0] != packet.acquired_q[1]:
            return None
        holds = []
        for hold in reversed(self.history):
            holds.append(hold)
            if hold["start"] <= packet.acquired_q[0]:
                break
        if not holds or holds[-1]["start"] != packet.acquired_q[0]:
            return None
        candidate = infer_target_ephemeris(
            packet, holds[-1]["initial"][packet.agent_id], self.clock
        )
        prior = holds[-1]["target_flow"].initial_state
        candidate = intersect(candidate, prior)
        if candidate is None:
            return False
        if candidate == prior:
            # A motion that this packet does not exclude is already in the current box.
            return self.target
        for hold in reversed(holds):
            for segment in hold["target_flow"].segments:
                width = segment.offset[1] - segment.offset[0]
                candidate = IntervalBox(
                    tuple(
                        x + width * d
                        for x, d in zip(candidate.lower, segment.derivative.lower)
                    ),
                    tuple(
                        x + width * d
                        for x, d in zip(candidate.upper, segment.derivative.upper)
                    ),
                )
        return candidate

    def consume(self, packets, event_q=None, physical_time_box=None):
        """Narrow the retained state with packets and return the resulting estimate.

        Inputs: packets: iterable of SensorPacket; event_q: optional, must equal q;
            physical_time_box: optional, must equal the retained time enclosure.
        Outputs: NavigationEstimate. Packets already accepted are skipped, and so are
        packets with an unsupported frame, acquisition after q, delivery after the
        lower physical-time bound, non-VALID quality or an unavailable replay.
        Accepted packets append to packet_ids and extend packet_history_id.
        State: sets status INCONSISTENT and returns at once when a sensor fingerprint
        is not allowed or an observation contradicts the retained enclosure.
        Raises ValueError when the filter is already INCONSISTENT, event_q or
        physical_time_box does not match, a velocity constraint is disjoint, or a
        target pose packet does not have 12 components.
        """
        if self.status == "INCONSISTENT":
            raise ValueError("An inconsistent navigation filter cannot resume silently")
        if event_q is not None and exact(event_q) != self.q:
            raise ValueError("Measurements cannot relabel the navigation event")
        if physical_time_box is not None and physical_time_box != self.time:
            raise ValueError(
                "Measurement consumer must use the retained physical-time enclosure"
            )
        packets = tuple(packets)
        for packet in packets:
            # Every spacecraft needs the target pose and the bounds on the target's orbit.
            own = packet.measurement_kind in self.RANGE_BEARING
            with self.meter.own(packet.agent_id if own else None):
                self._consume_packet(packet)
            if self.status == "INCONSISTENT":
                return self.estimate()
        self._locate_linked({packet.acquired_q[0] for packet in packets})
        return self.estimate()

    def _locate_linked(self, events):
        """Narrow every chaser that has a link at one of the events.

        Drops the links from before the retained holds.
        """
        if self.history:
            first = self.history[0]["start"]
            for event in [event for event in self.peer_links if event < first]:
                del self.peer_links[event]
        for event in sorted(events & self.peer_links.keys()):
            linked = {
                agent
                for link in self.peer_links[event]
                for agent in (link.observer, link.peer)
            }
            for agent in sorted(linked):
                with self.meter.own(agent):
                    self._locate(agent, event)
                if self.status == "INCONSISTENT":
                    return

    def _consume_packet(self, packet):
        """Narrow the retained state with one packet; see ``consume``."""
        if packet.packet_id in self.packet_ids:
            return
        if (
            packet.frame_id not in (FRAME, "inertial-cartesian-si-v1")
            or packet.acquired_q[1] > self.q
            or packet.delivery_time_s.upper[0] > self.time.lower[0]
            or packet.quality_status != "VALID"
        ):
            return
        if not self.allowed_sensor_ids:
            self.allowed_sensor_ids.add(packet.sensor_model_fingerprint)
        elif packet.sensor_model_fingerprint not in self.allowed_sensor_ids:
            self.status, self.reason = (
                "INCONSISTENT",
                "Sensor model identity changed without a declared transition",
            )
            return
        ranging = (
            packet.measurement_kind in self.RANGE_BEARING
            and packet.frame_id == FRAME
            and packet.agent_id in self.boxes
        )
        if ranging and packet.peer_id is not None:
            if not self._link(packet):
                return
            reason = "Measured vector between two chasers"
        elif ranging:
            fix = self._position_fix(packet)
            narrowed, reason = self._narrowed(packet.agent_id, fix, packet.acquired_q)
            if narrowed is False or narrowed is None and "contradict" in reason:
                self.status, self.reason = "INCONSISTENT", reason
                return
            if narrowed is None:
                # Distinguish an empty replay intersection from unavailable replay.
                if reason.startswith(("Delayed observation replayed", "Current")):
                    self.status, self.reason = (
                        "INCONSISTENT",
                        "Observation contradicts validated state enclosure",
                    )
                return
            self.boxes[packet.agent_id] = narrowed
            self._remember(packet.agent_id, fix)
            if self.status == "INCONSISTENT":
                return
        elif packet.measurement_kind == "chaser_gnss" and packet.agent_id in self.boxes:
            # Its own spacecraft infers these bounds. Every spacecraft intersects them.
            with self.meter.own(packet.agent_id):
                inferred = self._gnss(packet)
            if inferred is None:
                return
            narrowed = None if inferred is False else intersect(self.target, inferred)
            if narrowed is None:
                self.status, self.reason = (
                    "INCONSISTENT",
                    "GNSS/relative geometry contradicts target ephemeris prior",
                )
                return
            self.target = narrowed
            reason = "Target ephemeris inferred from chaser GNSS plus relative geometry"
        elif packet.measurement_kind == "target_pose":
            if len(packet.value) != 12:
                raise ValueError(
                    "Processed target pose packet requires matrix and angular rate"
                )
            age = max(exact(0), self.time.upper[0] - packet.acquisition_time_s.lower[0])
            support = packet.deterministic_error_box
            acquisition_rate = IntervalBox(
                tuple(v - hi for v, hi in zip(packet.value[9:], support.upper[9:])),
                tuple(v - lo for v, lo in zip(packet.value[9:], support.lower[9:])),
            )
            self.rotation, self.rotation_error = propagate_pose_estimate(
                tuple(tuple(packet.value[3 * i : 3 * i + 3]) for i in range(3)),
                packet.orientation_operator_error,
                acquisition_rate,
                packet.acquired_q,
                self.q,
                packet.acquisition_time_s,
                self.time,
                self.clock,
                self.acceleration_bound,
            )
            rate = IntervalBox(
                tuple(
                    v - hi - self.acceleration_bound * age
                    for v, hi in zip(packet.value[9:], support.upper[9:])
                ),
                tuple(
                    v - lo + self.acceleration_bound * age
                    for v, lo in zip(packet.value[9:], support.lower[9:])
                ),
            )
            narrowed = intersect(self.omega, rate)
            if narrowed is None:
                self.status, self.reason = (
                    "INCONSISTENT",
                    "Target rate observation contradicts retained rate bounds",
                )
                return
            self.omega = narrowed
            reason = "Processed pose/rate support with acquisition-age padding"
        else:
            return
        self.packet_ids.append(packet.packet_id)
        self.packet_history_id = text_digest(self.packet_history_id + packet.packet_id)
        self.sensor_ids.add(packet.sensor_model_fingerprint)
        self.reason = reason

    def estimate(self):
        """Return a NavigationEstimate snapshot of the current retained state."""
        return NavigationEstimate(
            self.q,
            self.time,
            dict(self.boxes),
            self.target,
            self.rotation,
            self.rotation_error,
            self.omega,
            self.packet_ids.history(),
            self.clock.fingerprint,
            self.model.fingerprint,
            tuple(sorted(self.sensor_ids)),
            self.status,
            self.reason,
            self.packet_history_id,
        )

    def condition_on_admitted_fallback(self, plan, observations):
        """Retain the relational invariant already owned by admission runtime.

        A rectangular observation may protrude from that invariant. Its
        established physical membership justifies this intersection; it is
        never a replacement by a numerical point or a newly claimed invariant.
        """
        from orbexa.control.fallback.plan import FleetFallbackPlan

        if not isinstance(plan, FleetFallbackPlan) or not plan.certificate.admissible:
            raise ValueError("A complete admitted fallback certificate is required")
        if set(observations) != set(self.boxes):
            raise ValueError("Fallback conditioning fleet changed")
        updated = {}
        for key, controller in plan.segment_at(self.q).controllers:
            with self.meter.own(key):
                candidate = controller.observation_box(observations[key], self.q)
                updated[key] = intersect(self.boxes[key], candidate)
            if updated[key] is None:
                raise ValueError("Admitted invariant contradicts navigation")
        self.boxes = updated
        return self.estimate()

    def verify_angular_acceleration_bound(self, attitude_certificate):
        """Gate the pose-prediction hypothesis on an actual attitude inclusion.

        Inputs: the attitude flow that starts from the retained pose and rate.
        Outputs: record of the verified bound.
        State: retains the flow for ``predict``. A refusal raises ValueError and changes
        nothing: the retained boxes stay valid while the last verified flow lasts, so
        only planning stops.
        """
        from orbexa.proofs.attitude import AttitudeFlowCertificate

        if (
            not isinstance(attitude_certificate, AttitudeFlowCertificate)
            or not attitude_certificate.proven
            or attitude_certificate.context.get("clock_fingerprint")
            != self.clock.fingerprint
            or attitude_certificate.context.get("plant_fingerprint")
            != self.model.fingerprint
            or not attitude_certificate.initial_body_rate.contains(self.omega)
        ):
            raise ValueError(
                "Angular-acceleration gate requires a same-model attitude inclusion containing the retained rate prior"
            )
        if (
            attitude_certificate.observed_rotation != self.rotation
            or attitude_certificate.observed_error != self.rotation_error
        ):
            raise ValueError(
                "Attitude inclusion does not bind the retained observed rotation support"
            )
        maximum = attitude_certificate.angular_acceleration
        if maximum > self.acceleration_bound:
            raise ValueError(
                "Declared target angular-acceleration bound is smaller than the admitted physical attitude inclusion"
            )
        self.attitude_flow = attitude_certificate
        return {
            "status": "ANGULAR_ACCELERATION_BOUND_VERIFIED",
            "attitude_flow_id": attitude_certificate.fingerprint,
            "physical_acceleration_upper_rad_s2": str(maximum),
            "declared_bound_rad_s2": str(self.acceleration_bound),
        }
