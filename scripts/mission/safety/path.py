"""path.py: Planned fleet path that a fallback route follows before it retreats.

The optimizer's planned states are a proposal. A route that follows them first keeps
ordinary flight inside its tube for several updates, so one proved route serves more
than one update. The states carry no proof: tracking, force, fuel, geometry and entry
are proved for the complete route.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from fractions import Fraction

from orbexa.common.intervals import _exact
from orbexa.control.fallback.polynomial import PolynomialReferencePiece
from orbexa.control.fallback.refuge import _vec
from orbexa.mission.safety.reference import quintic_piece


@dataclass(frozen=True)
class RouteDeparture:
    """Anomaly and reference jets at which every chaser starts its retreat.

    ``states`` holds position and velocity (m, m/rad) and ``accelerations`` the
    reference acceleration (m/rad^2) at ``start``. ``pieces`` is the exact path flown
    before ``start`` and ``node`` the planned node reached there. A retreat from the
    current states has neither pieces nor accelerations and node 0.
    """

    start: Fraction
    states: Mapping[str, Sequence]
    accelerations: Mapping[str, Sequence] | None = None
    pieces: Mapping[str, PolynomialReferencePiece] = field(default_factory=dict)
    node: int = 0

    def path_pieces(self, key):
        """Return the pieces of one chaser before the departure, at most one."""
        return (self.pieces[key],) if key in self.pieces else ()

    def acceleration(self, key, default=(0, 0, 0)):
        """Return the reference acceleration of one chaser at the departure.

        A departure without a path has none, and the route chooses ``default``.
        """
        return default if self.accelerations is None else self.accelerations[key]


@dataclass(frozen=True)
class PlannedFleetPath:
    """Planned states of every chaser at equally spaced anomalies.

    ``start`` is the anomaly of node 0 and ``step`` the spacing (rad). ``nodes`` maps
    each chaser to its planned six-state nodes (m, m/rad).
    """

    start: Fraction
    step: Fraction
    nodes: Mapping[str, Sequence]

    def __post_init__(self):
        """Store exact values; raise ValueError for a step or node list without a path.

        The step must be positive, and every chaser needs the same number of nodes, at
        least two.
        """
        nodes = {
            key: tuple(_vec(state, 6, "planned state") for state in states)
            for key, states in self.nodes.items()
        }
        for name, value in (
            ("start", _exact(self.start)),
            ("step", _exact(self.step)),
            ("nodes", nodes),
        ):
            object.__setattr__(self, name, value)
        counts = {len(states) for states in nodes.values()}
        if self.step <= 0 or len(counts) != 1 or min(counts) < 2:
            raise ValueError("A planned path needs a positive step and common nodes")

    @classmethod
    def from_plans(cls, start, step, plans):
        """Return the path of one planning step's state trajectories.

        Inputs: ``plans`` maps each chaser to a plan whose result holds a 6 by node
        ``state_trajectory``.
        """
        return cls(
            start,
            step,
            {
                key: plan.result.state_trajectory.T.tolist()
                for key, plan in plans.items()
            },
        )

    @property
    def last_node(self):
        """Return the index of the final planned node."""
        return len(next(iter(self.nodes.values()))) - 1

    def departure(self, q, states, node):
        """Join the current fleet states to one planned node.

        Inputs: ``q`` is the current anomaly (rad) and ``states`` the current six-state
        of every chaser; ``node`` lies after ``q``.
        Outputs: RouteDeparture at the node. One quintic per chaser starts at the
        current position and velocity with the planned acceleration and takes the
        planned position, velocity and acceleration at the node. Raises ValueError for
        another fleet or a node outside the path.
        """
        q, end = _exact(q), self.start + node * self.step
        if (
            set(states) != set(self.nodes)
            or node > self.last_node
            or not self.start <= q < end
        ):
            raise ValueError("The planned path has another fleet or no such node ahead")
        current = (q - self.start) // self.step
        joined, ending, accelerations = {}, {}, {}
        for key, state in states.items():
            state = _vec(state, 6, "current state")
            final = self.nodes[key][node]
            accelerations[key] = self._acceleration(key, node - 1, node + 1)
            joined[key] = quintic_piece(
                q,
                end,
                (state[:3], state[3:], self._acceleration(key, current, current + 1)),
                (final[:3], final[3:], accelerations[key]),
            )
            ending[key] = final
        return RouteDeparture(end, ending, accelerations, joined, node)

    def _acceleration(self, key, first, last):
        """Return the mean planned acceleration between two nodes (m/rad^2).

        A last node past the end of the path is replaced by the final one. The value is
        a double, which keeps the exact arithmetic of the routes short.
        """
        last = min(last, self.last_node)
        width = (last - first) * self.step
        return tuple(
            _exact(float((after - before) / width))
            for before, after in zip(
                self.nodes[key][first][3:], self.nodes[key][last][3:]
            )
        )
