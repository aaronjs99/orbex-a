"""last_burn.py: One small burn of every chaser after which the fleet can drift.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.proofs.clearance import TARGET, nearest_direction
from orbexa.proofs.turning_body import TurnedCorners


@dataclass(frozen=True)
class ShortBurn:
    """A burn with constant thrust that starts when all other engines stop.

    ``acceleration`` (m/rad^2) is its least strength. Every component of the velocity change
    is wrong by at most the share ``error`` of its length.

    A burn u of the duration T moves a chaser by ``u t^2 / (2 T)`` until t <= T, and by
    ``u (t - T/2)`` afterwards. At every time it is therefore on one of the paths that
    have the whole velocity change from the start and begin up to ``u T / 2`` behind.
    """

    acceleration: float
    error: float = 0.0

    def __post_init__(self):
        """Raise ValueError for an acceleration or a share outside its range."""
        if not self.acceleration > 0 or not 0 <= self.error < 1:
            raise ValueError(
                "A burn needs an acceleration and an error below its length"
            )

    def lag(self, burn):
        """Return how far behind (m) the paths of a burn (m/rad) begin at most."""
        return np.linalg.norm(burn) * np.asarray(burn) / (2 * self.acceleration)

    def __call__(self, box, burn):
        """Return the box of the starts for a relative state box (m, m/rad)."""
        lower, upper = (
            np.array([*map(float, side)]) for side in (box.lower, box.upper)
        )
        if np.any(burn):
            lag, wrong = self.lag(burn), self.error * np.linalg.norm(burn)
            late = 4 * self.error * (1 + self.error) * np.linalg.norm(lag)
            lower += np.concatenate([-np.maximum(lag, 0) - late, burn - wrong])
            upper += np.concatenate([-np.minimum(lag, 0) + late, burn + wrong])
            lower, upper = np.nextafter(lower, -np.inf), np.nextafter(upper, np.inf)
        return IntervalBox(tuple(lower.tolist()), tuple(upper.tolist()))


class _FleetPaths:
    """The admitted paths of all pairs of a ``FleetClearance`` in one set of arrays.

    Only the intervals from the first one in which a pair is clear count, so a chaser that
    touches the target may leave first. An interval in which a chaser is not far enough
    from the target needs the paths beside its body, if there are any. The paths move
    linearly with the burns.
    """

    def __init__(self, fleet, chasers, first):
        """Collect the paths of the intervals that must be clear.

        Inputs: the FleetClearance, the names of the chasers and, for each pair, the index
        of its first interval that counts.
        """
        sets = []
        for pair, start in zip(fleet.pairs, first):
            sign = np.zeros(len(chasers))
            sign[chasers.index(pair.second)] = 1.0
            if pair.first != TARGET:
                sign[chasers.index(pair.first)] = -1.0
            far, beside = self._chosen(pair, start)
            sets.append(self._set(pair.paths, far, pair.required_m, sign))
            if len(beside):
                body = pair.body
                sets.append(self._set(body.paths, beside, body.required_m, sign))
        *sets, corners = zip(*sets)
        self.centers, self.spreads, self.slopes, self.needed, self.signs = map(
            np.concatenate, sets
        )
        self.corners = TurnedCorners(*map(np.concatenate, zip(*corners)))

    @staticmethod
    def _chosen(pair, start):
        """Return the indices of the sets in the paths of a pair and beside the body."""
        far, windows = [], set()
        for index, times in enumerate(pairwise(pair.times_s)):
            if index < start:
                continue
            near = None
            if pair.body is not None and pair.proved_m[index] <= pair.required_m:
                near = pair.body.during(*times)
            if near is None:
                far.append(index)
            else:
                windows.update(range(near.start, near.stop))
        if not windows:
            return far, []
        parts = len(pair.body.paths.bend_m) // len(pair.body.windows_s)
        return far, [parts * w + part for w in sorted(windows) for part in range(parts)]

    @staticmethod
    def _set(paths, index, required_m, sign):
        """Return the arrays of the chosen sets of ``AdmittedPaths``."""
        index = np.array(index, dtype=int)
        if paths.corners is None:
            point = np.zeros((len(index), 8, 3))
            corners = point, point, point[..., 0], point[:, 0, 0]
        else:
            chosen = paths.corners[index]
            corners = (
                chosen.centers_m,
                chosen.spreads_m,
                chosen.lengths_m,
                chosen.angles,
            )
        return (
            paths.centers_m[index],
            # The sets beside the body have fewer columns.
            np.pad(
                paths.spreads_m[index],
                ((0, 0), (0, 0), (0, 0), (0, 14 - paths.spreads_m.shape[3])),
            ),
            paths.velocity_rad[index],
            paths.bend_m[index] + required_m,
            np.tile(sign, (len(index), 1)),
            corners,
        )

    def thinned(self, step):
        """Return the paths with every step-th set only."""
        few = object.__new__(_FleetPaths)
        for name, value in vars(self).items():
            setattr(few, name, value[slice(None, None, step)])
        return few

    def moved(self, change):
        """Return the centers (m) after a change of the burns (chasers, 3) in m/rad."""
        return self.centers + np.einsum(
            "neab,nc,cb->nea", self.slopes, self.signs, change
        )

    def margins(self, change):
        """Return the directions of the best bounds after a change, and their parts (m).

        Outputs: for each set the direction, and for each of its ends the center, less the
        reach of the body, and the spread in this direction.
        """
        centers = self.moved(change)
        aims = nearest_direction(centers, self.spreads, self.corners.centers_m)
        along = np.einsum("na,nea->ne", aims, centers)
        along -= self.corners.support(aims)[:, None]
        spread = np.abs(np.einsum("na,neac->nec", aims, self.spreads)).sum(axis=2)
        return aims, along, spread


class LastBurn:
    """Find small burns after which a fleet without thrust is proved to stay clear.

    A pair of spacecraft must stay clear from the first time at which it is proved clear
    without a burn. For a chaser that misses the body of the target at the stop, this is the
    stop itself. The burns come from a sequence of linear programs on the binary64 paths
    of the last proof, which make the largest burn small, measured by the sum of its
    absolute components. Only the next proof decides whether the burns are good enough. If
    they are not, the search starts again from its paths.

    Inputs: ``solve(cost, table, limits)`` returns the variables x >= 0 with the least cost
    under ``table @ x <= limits``, or None. ``effect`` is the ShortBurn that ``prove`` uses.
    ``trust`` is the largest first change of a component (m/rad) in a program.
    """

    proofs, programs = 6, 40
    # The share of the uncertainty that is added to it, because the motion is not quite
    # linear in the burns. It doubles with every attempt.
    reserve = 0.03
    # The room (m) beyond the needed distance, times the number of the attempt. It is also
    # the accuracy to which the linear programs must reach their goal.
    margin_m = 0.01
    # The common pushes that may start a search (m/rad), and the share of the sets that
    # choose among them.
    pushes, thinning = (100.0, 200.0, 400.0), 4
    # Programs in a row that may miss the largest violation by a tenth or more.
    patience = 8

    def __init__(self, solve, effect, trust=100.0):
        """Store the linear solver, the ShortBurn and the first trust region."""
        self.solve, self.effect, self.trust = solve, effect, float(trust)

    def __call__(self, chasers, prove, duration_s):
        """Return the burns, an array (chasers, 3) in m/rad, and the proof with them.

        Inputs: the names of the chasers, ``prove`` that returns the FleetClearance for
        burns at the start, and the time (s) that the proof must cover. Raises ValueError
        when no burns are found, when a proof ends earlier, or when a pair is not proved
        clear at any time without a burn.
        """
        burns = np.zeros((len(chasers), 3))
        fleet = prove(burns)
        first = [self._first(pair) for pair in fleet.pairs]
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
            following = None
            if attempt > 1:
                following = self._descend(paths, burns, burns, attempt)
            if following is None:
                following = self._search(paths, fleet, chasers, burns, attempt)
            if following is None:
                break
            burns = following
            fleet = prove(burns)
        raise ValueError("No last burn was found after which the drift is proved clear")

    def _search(self, paths, fleet, chasers, present, attempt):
        """Return the smallest burns found from several starts, or None.

        A part of the sets is enough to compare the starts.
        """
        few = paths.thinned(self.thinning)
        starts = [present, self._ranked(fleet, chasers, present)]
        starts += self._pushed(few, fleet, present, attempt)
        found = [self._descend(few, present, start, attempt) for start in starts]
        for start in sorted((f for f in found if f is not None), key=self._size):
            burns = self._descend(paths, present, start, attempt)
            if burns is not None:
                return burns
        return None

    @staticmethod
    def _first(pair):
        """Return the index of the interval from which on a pair must stay clear.

        Raises ValueError when the pair is not proved clear at any time without a burn.
        """
        body = pair.body
        if body is not None and body.proved_m[0] > body.required_m:
            return 0
        if not any(pair.clear):
            raise ValueError("Two spacecraft are never proved clear without a burn")
        return pair.clear.index(True)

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

    def _pushed(self, paths, fleet, present, attempt):
        """Return the best burns with one push of the whole fleet, if it helps.

        The pushes go away from the target, across, and between these directions. They
        lead past the body where the small changes of a program end in front of it.
        """
        body = next((pair.body for pair in fleet.pairs if pair.body is not None), None)
        if body is None:
            return []
        places = [p.paths.centers_m[0, 0] for p in fleet.pairs if p.first == TARGET]
        middle = np.mean(places, axis=0)
        axes = np.linalg.svd(middle[:, None])[0][:, 1:]
        away, *sides = np.linalg.solve(
            body.paths.velocity_rad[-1, 1], np.column_stack([middle, axes])
        ).T
        away /= max(np.linalg.norm(away), 1e-9)
        sides = [side / np.linalg.norm(side) for side in (*sides, *(-s for s in sides))]
        aims = [away, *sides, *((away + side) / math.sqrt(2) for side in sides)]
        pushes = [present + size * aim for size in self.pushes for aim in aims]
        worst = [self._slack(paths, present, push, attempt)[1].min() for push in pushes]
        return [pushes[int(np.argmax(worst))]]

    def _slack(self, paths, present, burns, attempt):
        """Return how the room of every set changes with the burns, and the room (m).

        Inputs: the paths, the burns that belong to them, other burns and the number of the
        attempt. Outputs: the change (m) with every component of the burns, and the room
        beyond the one that this attempt asks for, both for each end of a set.
        """
        aims, along, spread = paths.margins(burns - present)
        rows = np.einsum("na,neab,nc->necb", aims, paths.slopes, paths.signs)
        longer = np.linalg.norm(burns, axis=1) - np.linalg.norm(present, axis=1)
        spread += self.effect.error * np.abs(rows).sum(axis=3) @ longer
        slack = along - spread * (1 + 2 ** (attempt - 1) * self.reserve)
        slack -= paths.needed[:, None] + attempt * self.margin_m
        later = self._lags(burns) - self._lags(present)
        return rows, slack - (np.abs(paths.signs) @ later)[:, None]

    def _descend(self, paths, present, burns, attempt):
        """Return the smallest burns found from a start, or None.

        Inputs: the paths, the burns that belong to them and the start of the search.
        """
        best, trust = None, self.trust
        least, waited = -np.inf, 0
        for _ in range(self.programs):
            rows, slack = self._slack(paths, present, burns, attempt)
            if slack.min() >= -self.margin_m:
                if best is None or self._size(burns) < self._size(best):
                    best = burns
            elif best is None:
                waited = 0 if slack.min() > 0.9 * least else waited + 1
                least = max(least, slack.min())
                if waited == self.patience:
                    break
            following = self._program(rows, slack, burns, trust)
            if following is None or np.abs(following - burns).max() < 1e-3:
                break
            burns, trust = following, 0.8 * trust
        return best

    def _lags(self, burns):
        """Return how far behind the path of each chaser begins (m)."""
        return np.array([np.linalg.norm(self.effect.lag(burn)) for burn in burns])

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
