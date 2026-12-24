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


"""demo.py: Optional allocation figures and explicit demonstration.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np
from orbexa.mission.coordination.allocation.networks import KNNNetwork
from orbexa.mission.coordination.allocation.policies.auction import (
    DistributedAuctionPolicy,
)
from orbexa.mission.coordination.allocation.policies.greedy import GreedySwapPolicy
from orbexa.mission.coordination.allocation.system import (
    TaskAllocationSystem,
    make_agents,
)


class AllocationDemo:
    """The greedy and the auction policy on one fixed example with ten agents."""

    START_POSITIONS = (
        (4, 6),
        (7, 2),
        (-8, -5),
        (-8, 7),
        (4, -4),
        (2, -3),
        (-7, 1),
        (1, 1),
        (-3, -3),
        (-5, 5),
    )
    TARGET_POSITIONS = (
        (-2, -1),
        (-5, -6),
        (7, -3),
        (-6, -3),
        (-9, 1),
        (2, 5),
        (-2, 7),
        (-5, 3),
        (4, 2),
        (6, -1),
    )

    def __call__(self) -> None:
        """Run both policies and plot their assignments.

        Each policy runs on a 4-nearest-neighbor network over the start positions, for
        up to 100 (greedy) or 400 (auction) iterations, stopping at the first converged
        iteration. Prints the iteration count on convergence and opens one plot window
        per policy.
        """
        self._run("Greedy", GreedySwapPolicy(), 100)
        # The auction may converge slowly, depending on the network.
        self._run("Auction", DistributedAuctionPolicy(epsilon_std=0.01), 400)

    def _run(self, label, policy, iterations) -> None:
        """Iterate one policy until it converges or reaches the limit, then plot it."""
        agents = make_agents(self.START_POSITIONS, self.TARGET_POSITIONS)
        system = TaskAllocationSystem(
            agents=agents,
            tasks=[np.asarray(p, dtype=float) for p in self.TARGET_POSITIONS],
            network=KNNNetwork([agent.start_pos for agent in agents], k=4),
            policy=policy,
        )
        for iteration in range(iterations):
            interactions = system.step_all()
            if system.has_converged():
                print(
                    f"[{label}] converged in {iteration + 1} iterations; interactions this iter={interactions}"
                )
                break
        self._plot(system, f"{type(policy).__name__} (kNN network)")

    @staticmethod
    def _plot(system, title) -> None:
        """Plot a straight segment from each start to its goal and show the figure."""
        plt.figure()
        for agent, goal in zip(system.agents, system.current_goals()):
            start, goal = np.asarray(agent.start_pos), np.asarray(goal)
            plt.plot([start[0], goal[0]], [start[1], goal[1]])
        plt.title(title)
        plt.axis("equal")
        plt.show()


demo_main = AllocationDemo()
