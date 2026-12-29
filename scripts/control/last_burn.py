"""last_burn.py: One small burn of every chaser after which the fleet can drift.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np
from orbexa.proofs.clearance import TARGET, nearest_direction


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
    of the last proof, which make the largest burn small, measured by the sum of its
    absolute components. Only the next proof decides whether the burns are good enough. If
    they are not, the search starts again from its paths.

    Inputs: ``solve(cost, table, limits)`` returns the variables x >= 0 with the least cost
    under ``table @ x <= limits``, or None. ``error`` is the share of its length by which every component of a burn may be
    wrong, as ``prove`` takes it. ``trust`` is the largest first change of a component
    (m/rad) in a program.
    """

    proofs, programs = 6, 40
    # The share of the uncertainty that is added to it, because the motion is not quite
    # linear in the burns. It doubles with every attempt.
    reserve = 0.03
    # The room (m) beyond the needed distance, times the number of the attempt. It is also
    # the accuracy to which the linear programs must reach their goal.
    margin_m = 0.01

    def __init__(self, solve, error=0.0, trust=100.0):
        """Store the linear solver, the error of a burn and the first trust region."""
        self.solve = solve
        self.error, self.trust = float(error), float(trust)

    def __call__(self, chasers, prove, duration_s):
        """Return the burns, an array (chasers, 3) in m/rad, and the proof with them.

        Inputs: the names of the chasers, ``prove`` that returns the FleetClearance for
        burns at the start, and the time (s) that the proof must cover. Raises ValueError
        when no burns are found, when a proof ends earlier, or when a pair is not proved
        clear at any time without a burn.
        """
        burns = np.zeros((len(chasers), 3))
        fleet = prove(burns)
        if not all(any(pair.clear) for pair in fleet.pairs):
            raise ValueError("Two spacecraft are never proved clear without a burn")
        first = [pair.clear.index(True) for pair in fleet.pairs]
        for attempt in range(1, self.proofs + 1):
            if fleet.times_s[-1] < duration_s:
                raise ValueError(
                    "The proof of the drift ends too early for a last burn"
                )
            if all(all(p.clear[start:]) for p, start in zip(fleet.pairs, first)):
                return burns, fleet
            if attempt == self.proofs:
                break
            paths = _FleetPaths(fleet, chasers, first)
            starts = (burns, self._ranked(fleet, chasers, burns))
            found = [self._descend(paths, burns, s, attempt) for s in starts]
            found = [item for item in found if item is not None]
            if not found:
                break
            burns = min(found, key=self._size)
            fleet = prove(burns)
        raise ValueError("No last burn was found after which the drift is proved clear")

    @staticmethod
    def _size(burns):
        """Return the largest sum of the absolute components of a burn (m/rad)."""
        return np.abs(burns).sum(axis=1).max()

    @staticmethod
    def _ranked(fleet, chasers, present):
        """Return burns after which the spacecraft drift apart along the orbit.

        They keep the order that they have at the end of the drift with the ``present``
        burns. Each one gets the room that it needs there from its neighbor on the side of
        the target.
        """
        pairs = {frozenset((p.first, p.second)): p for p in fleet.pairs}
        ends = {c: pairs[frozenset((TARGET, c))].paths for c in chasers}
        left, gain, right = np.linalg.svd(ends[chasers[0]].velocity_rad[-1, 1])
        along = left[:, 0]
        place = {c: along @ path.centers_m[-1, 1] for c, path in ends.items()}
        burns = present.copy()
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
                burns[chasers.index(chaser)] += change / gain[0] * right[0]
                inner, reached = chaser, goal
        return burns

    def _descend(self, paths, present, burns, attempt):
        """Return the smallest burns found from a start, or None.

        Inputs: the paths, the burns that belong to them and the start of the search.
        """
        best, trust = None, self.trust
        for _ in range(self.programs):
            aims, along, spread = paths.margins(burns - present)
            rows = np.einsum("na,neab,nc->necb", aims, paths.slopes, paths.signs)
            longer = np.linalg.norm(burns, axis=1) - np.linalg.norm(present, axis=1)
            spread += self.error * np.abs(rows).sum(axis=3) @ longer
            slack = along - spread * (1 + 2 ** (attempt - 1) * self.reserve)
            slack -= paths.needed[:, None] + attempt * self.margin_m
            enough = slack.min() >= -self.margin_m
            if enough and (best is None or self._size(burns) < self._size(best)):
                best = burns
            following = self._program(rows, slack, burns, trust)
            if following is None or np.abs(following - burns).max() < 1e-3:
                break
            burns, trust = following, 0.8 * trust
        return best

    def _program(self, rows, slack, burns, trust):
        """Set up one linear program and return the next burns, or None.

        Inputs: the change of the ``slack`` (m) of every end with every component of the
        burns, and the trust region of a component (m/rad). The variables are the positive
        and the negative parts of the burns, their size and the largest violation.
        """
        size, count = burns.size, len(burns)
        rows, slack = rows.reshape(-1, size), slack.ravel()
        close = slack < trust * np.abs(rows).sum(axis=1)
        rows, slack = rows[close], slack[close]
        none, one = np.zeros((size, 1)), np.ones((count, 1))
        same, sums = np.eye(size), np.repeat(np.eye(count), 3, axis=1)
        table = np.block(
            [
                [-rows, rows, np.zeros((len(rows), 1)), -np.ones((len(rows), 1))],
                [sums, sums, -one, 0 * one],
                [same, -same, none, none],
                [-same, same, none, none],
            ]
        )
        flat = burns.ravel()
        limits = np.concatenate(
            [slack - rows @ flat, np.zeros(count), trust + flat, trust - flat]
        )
        cost = np.concatenate([np.full(2 * size, 0.01 / size), [1.0, 100.0]])
        parts = self.solve(cost, table, limits)
        if parts is None:
            return None
        return (parts[:size] - parts[size : 2 * size]).reshape(burns.shape)
