# /***********************************************************
# *                                                         *
# * Copyright (c) 2021                                      *
# *                                                         *
# * Dept. of Electrical Engineering                         *
# * Indian Institute of Technology Bombay                   *
# *                                                         *
# * Authors: Aaron John Sabu                                *
# * Contact: aaronjs@ucla.edu                               *
# *                                                         *
# ***********************************************************/


"""greedy.py: Local goal-swap policy with its original distance heuristic.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass

from orbexa.common.geometry.algebra import calc_distance
from orbexa.mission.coordination.allocation.contracts import AgentState, Network, Vec


@dataclass
class GreedySwapPolicy:
    """
    Greedy local swapping policy based on intersection heuristic.

    Note: This directly swaps neighbor goals (state mutation).
    For realism, replace this with message-based proposals.
    """

    def initialize(
        self, agents: list[AgentState], tasks: Sequence[Vec], network: Network
    ) -> None:
        """Do nothing; this policy needs no initial memory."""
        return

    @staticmethod
    def _intersections_for(
        agent_w: AgentState, agents: list[AgentState], neighbors: Iterable[int]
    ) -> list[int]:
        """Return the neighbor ids whose goal exchange with agent_w shortens the paths.

        A neighbor qualifies when the summed start-to-goal distances of the two agents
        after swapping goals are strictly smaller than before.
        """
        w0 = agent_w.start_pos
        wT = agent_w.goal_pos

        intersecting: list[int] = []
        for i in neighbors:
            ai = agents[i]
            i0 = ai.start_pos
            iT = ai.goal_pos

            straight = calc_distance(iT, i0) + calc_distance(wT, w0)
            crossed = calc_distance(wT, i0) + calc_distance(iT, w0)
            if crossed < straight:
                intersecting.append(i)
        return intersecting

    def step(
        self,
        agents: list[AgentState],
        tasks: Sequence[Vec],
        network: Network,
        agent_id: int,
    ) -> int:
        """Swap goals with intersecting neighbors of agent_id and return the swap count.

        Stores the current intersecting neighbors on the agent, then goes through them
        in turn, recomputing after every swap. A neighbor that no longer intersects is
        skipped, so every swap shortens the summed start-to-goal distance. Stops once
        none remain. Mutates goal_pos of the agent and the swapped neighbors.
        """
        agent = agents[agent_id]
        nbrs = network.neighbors(agent_id)

        agent.intersecting_neighbors = self._intersections_for(agent, agents, nbrs)
        interactions = 0

        for j in list(agent.intersecting_neighbors):
            if j not in agent.intersecting_neighbors:
                continue
            tmp = agent.copy_goal()
            agent.goal_pos = agents[j].copy_goal()
            agents[j].goal_pos = tmp
            interactions += 1

            # Recompute and possibly early exit
            agent.intersecting_neighbors = self._intersections_for(agent, agents, nbrs)
            if not agent.intersecting_neighbors:
                break

        return interactions

    def has_converged(
        self, agents: list[AgentState], tasks: Sequence[Vec], network: Network
    ) -> bool:
        """Return True when no agent has an intersecting neighbor."""
        for w in range(len(agents)):
            if self._intersections_for(agents[w], agents, network.neighbors(w)):
                return False
        return True
