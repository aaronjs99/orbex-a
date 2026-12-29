"""last_burn.py: One small burn of every chaser after which the fleet can drift.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.proofs.clearance import TARGET, nearest_direction
from scipy.optimize import linprog


class _FleetPaths:
    """The admitted paths of all pairs of a ``FleetClearance`` in one set of arrays.

    Only the intervals from the first one in which a pair is clear count, so a chaser that
    starts beside the target may leave first. The paths move linearly with the burns.
    """

    def __init__(self, fleet, chasers, first):
        """Collect the paths of the intervals that must be clear.

        Inputs: the FleetClearance, the names of the chasers and, for each pair, the index
        of its first interval that counts.
        """
        parts, signs = [], []
        for pair, start in zip(fleet.pairs, first):
            paths = pair.paths
            count = len(paths.centers_m) - start
            sign = np.zeros((count, len(chasers)))
            sign[:, chasers.index(pair.second)] = 1.0
            if pair.first != TARGET:
                sign[:, chasers.index(pair.first)] = -1.0
            signs.append(sign)
            parts.append(
                (
                    paths.centers_m[start:],
                    paths.spreads_m[start:],
                    paths.velocity_rad[start:],
                    paths.bend_m[start:] + pair.required_m,
                )
            )
        self.signs = np.concatenate(signs)
        self.centers, self.spreads, self.slopes, self.needed = map(
            np.concatenate, zip(*parts)
        )

    def moved(self, change):
        """Return the centers (m) after a change of the burns (chasers, 3) in m/rad."""
        return self.centers + np.einsum(
            "neab,nc,cb->nea", self.slopes, self.signs, change
        )

    def margins(self, change):
        """Return the directions of the best bounds after a change, and their parts (m).

        Outputs: for each interval the direction, and for each of its ends the center and
        the spread in this direction.
        """
        centers = self.moved(change)
        aims = nearest_direction(centers, self.spreads)
        along = np.einsum("na,nea->ne", aims, centers)
        spread = np.abs(np.einsum("na,neac->nec", aims, self.spreads)).sum(axis=2)
        return aims, along, spread


class LastBurn:
    """Find small burns after which a fleet without thrust is proved to stay clear.

    A pair of spacecraft must stay clear from the first time at which it is proved clear
    without a burn. The burns come from a sequence of linear programs on the binary64 paths
    of the last proof, which make the largest component small. Only the next proof decides
    whether they are good enough. If they are not, the search starts again from its paths.

    Inputs: ``trust`` is the largest first change of a component (m/rad) in a program.
    """

    proofs, programs = 6, 40
    # The share of the uncertainty that is added to it, times the number of the attempt.
    # A burn also makes the uncertainty larger, and the paths do not include that.
    reserve = 0.03

    def __init__(self, trust=100.0):
        """Store the first trust region."""
        self.trust = float(trust)

    def __call__(self, chasers, prove):
        """Return the burns, an array (chasers, 3) in m/rad, and the proof with them.

        Inputs: the names of the chasers, and ``prove`` that returns the FleetClearance
        for burns at the start. Raises ValueError when no burns are found.
        """
        burns = np.zeros((len(chasers), 3))
        fleet = prove(burns)
        first = [
            next((k for k, clear in enumerate(pair.clear) if clear), len(pair.clear))
            for pair in fleet.pairs
        ]
        for attempt in range(1, self.proofs):
            if all(all(p.clear[start:]) for p, start in zip(fleet.pairs, first)):
                return burns, fleet
            paths = _FleetPaths(fleet, chasers, first)
            starts = [burns]
            if attempt == 1:
                starts.append(self._ranked(fleet, chasers))
            found = [self._descend(paths, burns, s, attempt) for s in starts]
            found = [item for item in found if item is not None]
            if not found:
                break
            burns = min(found, key=lambda item: np.abs(item).max())
            fleet = prove(burns)
        raise ValueError("No last burn was found after which the drift is proved clear")

    @staticmethod
    def _ranked(fleet, chasers):
        """Return burns after which the spacecraft drift apart along the orbit.

        They keep their order at the end of the drift. Each one gets the room that it
        needs there from its neighbor on the side of the target.
        """
        pairs = {frozenset((p.first, p.second)): p for p in fleet.pairs}
        ends = {c: pairs[frozenset((TARGET, c))].paths for c in chasers}
        left, gain, right = np.linalg.svd(ends[chasers[0]].velocity_rad[-1, 1])
        along = left[:, 0]
        place = {c: along @ path.centers_m[-1, 1] for c, path in ends.items()}
        burns = np.zeros((len(chasers), 3))
        for side in (1, -1):
            inner, reached = TARGET, 0.0
            for chaser in sorted(chasers, key=lambda c: side * place[c]):
                if side * place[chaser] < 0:
                    continue
                pair = pairs[frozenset((inner, chaser))]
                room = pair.required_m + pair.paths.bend_m[-1]
                room += np.abs(along @ pair.paths.spreads_m[-1, 1]).sum()
                goal = max(side * place[chaser], reached + 1.1 * room)
                change = side * goal - place[chaser]
                burns[chasers.index(chaser)] = change / gain[0] * right[0]
                inner, reached = chaser, goal
        return burns

    def _descend(self, paths, present, burns, attempt):
        """Return the smallest burns found from a start, or None.

        Inputs: the paths, the burns that belong to them and the start of the search.
        """
        best, trust = None, self.trust
        for _ in range(self.programs):
            aims, along, spread = paths.margins(burns - present)
            slack = along - spread * (1 + attempt * self.reserve)
            slack -= paths.needed[:, None]
            size = np.abs(burns).max()
            # The programs reach the edge only to their accuracy. The proof decides.
            enough = slack.min() >= -0.01
            if enough and (best is None or size < np.abs(best).max()):
                best = burns
            rows = np.einsum("na,neab,nc->necb", aims, paths.slopes, paths.signs)
            following = self._program(rows, slack, burns, trust)
            if following is None or np.abs(following - burns).max() < 1e-3:
                break
            burns, trust = following, 0.8 * trust
        return best

    @staticmethod
    def _program(rows, slack, burns, trust):
        """Solve one linear program and return the next burns, or None.

        Inputs: the change of the ``slack`` (m) of every end with every component of the
        burns, and the trust region of a component (m/rad). The variables are the positive
        and the negative parts of the burns, their largest one and the largest violation.
        """
        size = burns.size
        rows, slack = rows.reshape(-1, size), slack.ravel()
        close = slack < trust * np.abs(rows).sum(axis=1)
        rows, slack = rows[close], slack[close]
        none = np.zeros((size, 1))
        same = np.eye(size)
        table = np.block(
            [
                [-rows, rows, np.zeros((len(rows), 1)), -np.ones((len(rows), 1))],
                [same, same, none - 1, none],
                [same, -same, none, none],
                [-same, same, none, none],
            ]
        )
        flat = burns.ravel()
        limits = np.concatenate(
            [slack - rows @ flat, np.zeros(size), trust + flat, trust - flat]
        )
        cost = np.concatenate([np.full(2 * size, 0.01 / size), [1.0, 100.0]])
        result = linprog(cost, A_ub=table, b_ub=limits, method="highs")
        if result.x is None:
            return None
        return (result.x[:size] - result.x[size : 2 * size]).reshape(burns.shape)
