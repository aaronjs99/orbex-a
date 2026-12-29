"""last_burn.py: One small burn of every chaser after which the fleet can drift.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import product
from typing import NamedTuple

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.proofs.clearance import TARGET, NearestDirections
from orbexa.proofs.turning_body import TurnedCorners


@dataclass(frozen=True)
class ShortBurn:
    """A burn with constant thrust that starts when all other engines stop.

    ``acceleration`` (m/rad^2) is its least strength. Every component of the velocity change
    is wrong by at most the share ``error`` of its length. ``eccentricity`` is that of the
    reference orbit.

    The thrust keeps its direction in inertial axes. A burn u of the duration T (rad) moves
    a chaser by ``u t^2 / (2 T)`` until t <= T, and by ``u (t - T/2)`` afterwards. At every
    time it is therefore on one of the paths that have the whole velocity change from the
    start and begin up to ``u T / 2`` behind. The gravity differs between the real path and
    the last one of them by at most g times their distance ``u (T - t)^2 / (2 T)``. A central
    body has g <= 2 / (1 - e) rad^-2 on an orbit of eccentricity e. With 3 in place of 2 the
    bound also covers J2 and a target beside its reference orbit. This changes the velocity
    by at most the share ``g T^2 / 6``, which is added to the error.
    """

    acceleration: float
    error: float
    eccentricity: float

    def __post_init__(self):
        """Raise ValueError for an acceleration or a share outside its range."""
        if not self.acceleration > 0 or not 0 <= self.error < 1:
            raise ValueError(
                "A burn needs an acceleration and an error below its length"
            )

    def lag(self, burns):
        """Return how far the paths of burns (..., 3) in m/rad begin behind at most.

        Outputs: the lag of the position (m) and that of the velocity (m/rad). The second
        one belongs to the first, because the reference frame turns by 1 rad/rad.
        """
        sizes = np.linalg.norm(burns, axis=-1, keepdims=True)
        lag = sizes * burns / (2 * self.acceleration)
        return lag, np.stack([lag[..., 1], -lag[..., 0], 0 * lag[..., 2]], axis=-1)

    def __call__(self, box, burn):
        """Return the box of the starts for a relative state box (m, m/rad)."""
        lower, upper = (
            np.array([*map(float, side)]) for side in (box.lower, box.upper)
        )
        if np.any(burn):
            size = np.linalg.norm(burn)
            gradient = 3 / (1 - self.eccentricity)
            share = self.error + gradient * (size / self.acceleration) ** 2 / 6
            behind = -np.concatenate(self.lag(burn))
            late = 4 * share * (1 + share) * np.linalg.norm(behind[:3])
            wrong = np.repeat([late, late + share * size], 3)
            burn = np.concatenate([np.zeros(3), burn])
            lower += burn + np.minimum(behind, 0) - wrong
            upper += burn + np.maximum(behind, 0) + wrong
            lower, upper = np.nextafter(lower, -np.inf), np.nextafter(upper, np.inf)
        return IntervalBox(tuple(lower.tolist()), tuple(upper.tolist()))


class _FleetPaths:
    """The admitted paths of all pairs of a ``FleetClearance`` in one set of arrays.

    The intervals of each pair count from a given first one on. If a chaser is not far
    enough from the target in one of them, it has two kinds of sets with the same number in
    ``interval``: the one of the center of the target, and those ``beside`` its body. One
    kind must be clear. The paths move linearly with the burns.
    """

    def __init__(self, fleet, chasers, first):
        """Collect the paths of the intervals that must be clear.

        Inputs: the FleetClearance, the names of the chasers and, for each pair, the index
        of its first interval that counts.
        """
        sets, count = [], 0
        for pair, start in zip(fleet.pairs, first):
            sign = np.zeros(len(chasers))
            sign[chasers.index(pair.second)] = 1.0
            if pair.first != TARGET:
                sign[chasers.index(pair.first)] = -1.0
            index = np.arange(start, len(pair.proved_m))
            number = count + index - start
            sets.append(self._set(pair, pair.times_s, index, number, sign))
            if pair.body is not None:
                body, parts = pair.body, pair.body.parts
                near = [[], []]
                for row, name in zip(index, number):
                    if pair.proved_m[row] > pair.required_m:
                        continue
                    found = body.during(*pair.times_s[row : row + 2])
                    if found is not None:
                        near[0].extend(range(parts * found.start, parts * found.stop))
                        near[1].extend([name] * parts * (found.stop - found.start))
                index, number = np.array(near, dtype=int)
                times = np.repeat(body.windows_s[:, 0], parts)
                sets.append(self._set(body, times, index, number, sign))
            count += len(pair.proved_m)
        *sets, corners = zip(*sets)
        (
            self.starts,
            self.interval,
            self.beside,
            self.centers,
            self.spreads,
            self.slopes,
            self.needed,
            self.signs,
        ) = map(np.concatenate, sets)
        self.corners = TurnedCorners(*map(np.concatenate, zip(*corners)))
        self._directions = NearestDirections(self.spreads, self.corners.centers_m)

    @staticmethod
    def _set(bounds, times, index, number, sign):
        """Return the arrays of some sets in the paths of a pair or of its body.

        Inputs: the PairClearance or the BodyClearance, the start (s) of every set of its
        paths, the indices of the sets, the numbers of their intervals and the sign of
        every chaser in the vector between the two spacecraft.
        """
        paths = bounds.paths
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
            np.array(times)[index],
            number,
            np.full(len(index), paths.corners is not None),
            paths.centers_m[index],
            # The sets beside the body have fewer columns.
            np.pad(
                paths.spreads_m[index],
                ((0, 0), (0, 0), (0, 0), (0, 14 - paths.spreads_m.shape[3])),
            ),
            paths.velocity_rad[index],
            paths.bend_m[index] + bounds.required_m,
            np.tile(sign, (len(index), 1)),
            corners,
        )

    def counting(self, room):
        """Return which sets count: in every interval the kind with the larger room.

        Inputs: the least room (m) of every set.
        """
        least = np.full((self.interval.max() + 1, 2), np.inf)
        kind = self.beside.astype(int)
        np.minimum.at(least, (self.interval, kind), room)
        least[np.isinf(least)] = -np.inf
        return kind == least.argmax(axis=1)[self.interval]

    def thinned(self, share):
        """Return the paths with a share of the sets beside the body.

        The multiples of the golden ratio spread the chosen sets evenly over the windows and
        over the parts of the body. The other sets are few, and none can stand for another.
        """
        ratio = (math.sqrt(5) - 1) / 2
        chosen = ratio * np.arange(len(self.needed)) % 1 < share
        return self._where(chosen | ~self.beside)

    def before(self, time_s):
        """Return the paths with the sets that begin before a time (s) only."""
        return self._where(self.starts < time_s)

    def _where(self, chosen):
        """Return the paths with the chosen sets."""
        few = object.__new__(_FleetPaths)
        for name, value in vars(self).items():
            if name != "_directions":
                setattr(few, name, value[chosen])
        few._directions = NearestDirections(few.spreads, few.corners.centers_m)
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
        aims = self._directions(centers)
        along = np.einsum("na,nea->ne", aims, centers)
        along -= self.corners.support(aims)[:, None]
        spread = np.abs(np.einsum("na,neac->nec", aims, self.spreads)).sum(axis=2)
        return aims, along, spread


class _Trial(NamedTuple):
    """Burns (chasers, 3) in m/rad and what is known about them.

    ``cost`` is the one of the linear programs, and ``missing_m`` the largest violation.
    ``rows`` is the change (m) of the ``slack`` (m) of every end with every component of the
    burns.
    """

    cost: float
    burns: np.ndarray
    missing_m: float
    rows: np.ndarray
    slack: np.ndarray


class LastBurn:
    """Find small burns after which a fleet without thrust is proved to stay clear.

    A pair of spacecraft that is apart at the stop must stay clear from then on. Any other
    pair must stay clear from the first time at which it is proved clear without a burn.
    The burns come from a sequence of linear programs on the binary64 paths of the last
    proof, which make the largest burn small, measured by the sum of its absolute
    components. Only the next proof decides whether the burns are good enough. If they are
    not, the search starts again from its paths.

    Inputs: ``solve(cost, table, limits)`` returns the variables x >= 0 with the least cost
    under ``table @ x <= limits``, or None. ``effect`` is the ShortBurn that ``prove`` uses.
    """

    proofs, programs = 6, 40
    # The largest change of a component (m/rad) in the first program, and the change of a
    # component or of the cost that ends a search.
    trust, step = 100.0, 0.005
    # The cost (m/rad) of 1 m by which the largest violation misses the goal. A burn of
    # 1000 m/rad moves a chaser by 1 m within the first second, so it is cheaper to miss
    # nothing.
    penalty = 1000.0
    # The share of the uncertainty that is added to it, because the motion is not quite
    # linear in the burns. It doubles with every attempt.
    reserve = 0.03
    # The room (m) beyond the needed distance, times the number of the attempt. It is also
    # the accuracy to which the linear programs must reach their goal.
    margin_m = 0.01
    # A search tries its starts with this share of the sets beside the body.
    share = 0.25
    # The time (s) after the stop in which the fleet leaves the target.
    near_s = 300.0
    # Two ways past the body are the same if no component differs by more (m/rad).
    same = 1.0
    # The sizes of the common pushes (m/rad) that start a search.
    pushes = 100.0, 200.0, 400.0

    def __init__(self, solve, effect):
        """Store the linear solver and the ShortBurn."""
        self.solve, self.effect = solve, effect

    def __call__(self, chasers, prove, duration_s):
        """Return the burns, an array (chasers, 3) in m/rad, and the proof with them.

        Inputs: the names of the chasers, ``prove`` that returns the FleetClearance for
        burns at the start, and the time (s) that the proof must cover. Raises ValueError
        when no burns are found, when a proof ends earlier, or when a pair is not apart at
        the stop and never proved clear without a burn.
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
        """Return the first burns found from several starts, or None.

        The way past the body of the target is found first. It is then changed for the rest
        of the drift, after a small change that puts the fleet in order along the orbit. If
        that leads to no burns, the whole drift counts at once. A part of the sets is
        enough to try a start. Most starts lead to the same way past the body, and the
        rest of the drift is tried once for each way.
        """
        few, known = paths.thinned(self.share), []
        near = few.before(self.near_s)
        if not len(near.needed):
            near = few

        def ways():
            """Yield the burns from which the rest of the drift is tried."""
            yield present
            yield self._ranked(fleet, chasers, present, present)
            yield from self._pushed(near, fleet, present, attempt)

        for start in ways():
            passing = self._descend(near, present, start, attempt)
            if passing is None:
                continue
            tries = [start]
            if all(np.abs(passing - other).max() > self.same for other in known):
                known.append(passing)
                tries.insert(0, self._ranked(fleet, chasers, present, passing))
            for burns in tries:
                for sets in (few, paths):
                    burns = self._descend(sets, present, burns, attempt)
                    if burns is None:
                        break
                else:
                    return burns
        return None

    @staticmethod
    def _first(pair):
        """Return the index of the interval from which on a pair must stay clear.

        That is the first one if the two are apart at the stop, and otherwise the first one
        that is proved clear without a burn. Raises ValueError when there is none.
        """
        body, paths = pair.body, pair.paths
        if body is not None and body.proved_m[0] > body.required_m:
            return 0
        reach = np.linalg.norm(np.abs(paths.spreads_m[0, 0]).sum(axis=1))
        if np.linalg.norm(paths.centers_m[0, 0]) - reach > pair.required_m:
            return 0
        if not any(pair.clear):
            raise ValueError("Two spacecraft are never proved clear without a burn")
        return pair.clear.index(True)

    @staticmethod
    def _size(burns):
        """Return the largest sum of the absolute components of a burn (m/rad)."""
        return np.abs(burns).sum(axis=1).max()

    @staticmethod
    def _ranked(fleet, chasers, present, burns):
        """Return burns after which the spacecraft drift apart along the orbit.

        They differ from the given ``burns`` along one direction and keep the order that the
        spacecraft have at the end of the drift with those. Each one gets the room that it
        needs there from its neighbor on the side of the target. The FleetClearance belongs
        to the ``present`` burns.
        """
        pairs = {frozenset((p.first, p.second)): p for p in fleet.pairs}
        ends = {c: pairs[frozenset((TARGET, c))].paths for c in chasers}
        left, gain, right = np.linalg.svd(ends[chasers[0]].velocity_rad[-1, 1])
        along = left[:, 0]
        place = {
            c: along @ (path.centers_m[-1, 1] + path.velocity_rad[-1, 1] @ change)
            for (c, path), change in zip(ends.items(), burns - present)
        }
        burns = burns.copy()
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
        """Return burns with one common push of the whole fleet, the best ones first.

        The pushes go away from the target, across, and between these directions. They
        lead past the body where the small changes of a program end in front of it. A share
        of the given sets beside the body is enough to rank them.
        """
        body = next((pair.body for pair in fleet.pairs if pair.body is not None), None)
        if body is None:
            return []
        places = [p.paths.centers_m[0, 0] for p in fleet.pairs if p.first == TARGET]
        away = np.mean(places, axis=0)[:, None]
        axes = np.hstack([away, np.linalg.svd(away)[0][:, 1:]])
        axes = np.linalg.solve(body.paths.velocity_rad[-1, 1], axes).T
        axes /= np.maximum(np.linalg.norm(axes, axis=1, keepdims=True), 1e-9)
        aims = [
            np.array(parts) @ axes / np.linalg.norm(parts)
            for parts in product((0, 1), (-1, 0, 1), (-1, 0, 1))
            if any(parts)
        ]
        pushes = [present + size * aim for size in self.pushes for aim in aims]
        few = paths.thinned(self.share)
        worst = [self._slack(few, present, push, attempt)[1].min() for push in pushes]
        return [pushes[index] for index in np.argsort(worst)[::-1]]

    def _slack(self, paths, present, burns, attempt):
        """Return how the room of every set changes with the burns, and the room (m).

        Inputs: the paths, the burns that belong to them, other burns and the number of the
        attempt. Outputs: the change (m) with every component of the burns, and the room
        beyond the one that this attempt asks for, both for each end of a set. The room is
        infinite for the sets that do not count.
        """
        aims, along, spread = paths.margins(burns - present)
        rows = np.einsum("na,neab,nc->necb", aims, paths.slopes, paths.signs)
        longer = np.linalg.norm(burns, axis=1) - np.linalg.norm(present, axis=1)
        spread += self.effect.error * np.abs(rows).sum(axis=3) @ longer
        slack = along - spread * (1 + 2 ** (attempt - 1) * self.reserve)
        slack -= paths.needed[:, None] + attempt * self.margin_m
        (place, speed), (first, slow) = map(self.effect.lag, (burns, present))
        later = np.linalg.norm(place, axis=1) - np.linalg.norm(first, axis=1)
        slack -= (np.abs(paths.signs) @ later)[:, None]
        faster = np.abs(speed) - np.abs(slow)
        slack -= np.einsum("necb,cb->ne", np.abs(rows), faster)
        slack[~paths.counting(slack.min(axis=1))] = np.inf
        return rows, slack

    def _descend(self, paths, present, burns, attempt):
        """Return the smallest burns found from a start, or None.

        Every program starts from the best burns so far. Its result is kept only if it lowers
        the cost. If it does not, the next step is a quarter as long.

        Inputs: the paths, the burns that belong to them, the start of the search and the
        number of the attempt.
        """

        def tried(burns):
            """Return the _Trial of some burns."""
            rows, slack = self._slack(paths, present, burns, attempt)
            missing = max(0.0, -self.margin_m - slack.min())
            cost = self.penalty * missing + self._size(burns)
            return _Trial(cost, burns, missing, rows, slack)

        best, trust = tried(burns), self.trust
        for _ in range(self.programs):
            burns = self._program(best, trust)
            if burns is None or np.abs(burns - best.burns).max() < self.step:
                break
            trial = tried(burns)
            gain = best.cost - trial.cost
            if gain > 0:
                best = trial
            else:
                trust = np.abs(burns - best.burns).max() / 4
            if 0 < gain < self.step and not best.missing_m:
                break
        return None if best.missing_m else best.burns

    def _program(self, trial, trust):
        """Set up one linear program and return the next burns, or None.

        Inputs: the _Trial of the present burns and the largest change of a component
        (m/rad). The variables are the positive and the negative parts of the burns, their
        size and the largest violation.
        """
        burns, rows, slack = trial.burns, trial.rows, trial.slack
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
        cost = np.concatenate([np.full(2 * size, 0.01 / size), [1.0, self.penalty]])
        parts = self.solve(cost, table, limits)
        if parts is None:
            return None
        return (parts[:size] - parts[size : 2 * size]).reshape(burns.shape)
