"""clearance.py: Proof that spacecraft without thrust keep clear of each other for orbits.

One coast proof covers the target and all chasers. The distance of two of them follows from
the difference of their starts, which the navigation knows far better than either orbit.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from contextlib import suppress
from dataclasses import dataclass, replace
from functools import cached_property
from itertools import combinations, pairwise, starmap

import numpy as np
from orbexa.common.intervals import _ARB_LOCK, _Arithmetic
from orbexa.proofs.coast import CoastSensitivityProof
from orbexa.proofs.turning_body import TurnedCorners

TARGET = "target"


def _windows(times_s, clear):
    """Return the longest time windows (s) in which every interval is clear.

    Inputs: the output times and one truth value for each interval between two of them.
    """
    windows = []
    for start, end, good in zip(times_s, times_s[1:], clear):
        if good and windows and windows[-1][1] == start:
            windows[-1] = (windows[-1][0], end)
        elif good:
            windows.append((start, end))
    return tuple(windows)


class NearestDirections:
    """Find the direction in which each set of admitted vectors is farthest from zero.

    Every set is the convex hull of two ends, and an end is a center plus the columns of
    its spread, each times a number between -1 and 1. With ``corners``, the set holds the
    differences between these vectors and the points of a convex body. The direction points
    to the element of the set that is nearest to zero.

    The GJK algorithm finds this element. Each round adds the element that reaches least
    along the present direction to at most three others, and goes on from the point of
    their simplex that is nearest to zero. Any direction gives a valid bound, so the best
    one so far is returned.

    No direction keeps a set around zero away from it. The one that leads from the middle
    of the body to the path is returned then. It is nearly the same for all windows, so a
    search for burns moves the whole path to one side.
    """

    # The accuracy (m) of a bound, unless it needs more rounds. The recorded missions
    # needed up to 12.
    accuracy_m, rounds = 1e-3, 40
    # The faces of a simplex with its new element, by the numbers of the other elements.
    faces = tuple(list(f) for size in (1, 2, 3) for f in combinations(range(3), size))

    def __call__(self, centers, spreads, corners=None):
        """Return the directions (sets, 3), shorter than unit vectors by the rounding.

        Inputs: ``centers`` (m) of the shape (sets, 2, 3), ``spreads`` (m) of the shape
        (sets, 2, 3, columns) and ``corners`` (m) of the shape (sets, corners, 3).
        """
        if corners is None:
            corners = np.zeros((len(centers), 1, 3))
        point = self._between(centers - corners.mean(axis=1)[:, None])
        others = np.repeat(point[:, None], 3, axis=1)
        aims, best = self._unit(point), np.zeros(len(centers))
        rows, sets = np.arange(len(centers)), (centers, spreads, corners)
        for _ in range(self.rounds):
            aim, length = self._unit(point), np.linalg.norm(point, axis=1)
            bound, element = self._support(aim, *sets)
            better = bound > best[rows]
            best[rows[better]], aims[rows[better]] = bound[better], aim[better]
            far = np.minimum(length, length - bound) > self.accuracy_m
            if not far.any():
                break
            rows, sets = rows[far], tuple(part[far] for part in sets)
            element, others = element[far], others[far]
            shares = self._shares(element, others)
            simplex = np.concatenate([element[:, None], others], axis=1)
            point = np.einsum("ni,nia->na", shares, simplex)
            order = np.argsort(-shares, axis=1)[:, :3]
            others = np.take_along_axis(simplex, order[..., None], axis=1)
        return (1 - 1e-12) * aims

    @staticmethod
    def _unit(points):
        """Return the unit vectors to points (m), and shorter vectors within 1 um."""
        return points / np.maximum(np.linalg.norm(points, axis=1), 1e-6)[:, None]

    @staticmethod
    def _between(centers):
        """Return the point nearest to zero on the line between two centers (m)."""
        first, step = centers[:, 0], centers[:, 1] - centers[:, 0]
        square = np.sum(step**2, axis=1)
        share = -np.sum(first * step, axis=1) / np.where(square > 0, square, 1.0)
        return first + np.clip(share, 0.0, 1.0)[:, None] * step

    @staticmethod
    def _support(aims, centers, spreads, corners):
        """Return the least reach (m) of each set along a direction, and its element (m)."""
        rows = np.arange(len(aims))
        reach = np.einsum("na,neac->nec", aims, spreads)
        ends = np.einsum("na,nea->ne", aims, centers) - np.abs(reach).sum(axis=2)
        end = np.argmin(ends, axis=1)
        body = np.einsum("na,nca->nc", aims, corners)
        corner = np.argmax(body, axis=1)
        offset = np.einsum("nac,nc->na", spreads[rows, end], np.sign(reach[rows, end]))
        return (
            ends[rows, end] - body[rows, corner],
            centers[rows, end] - offset - corners[rows, corner],
        )

    def _shares(self, element, others):
        """Return the shares of a new element and three others in the nearest point.

        This is the point nearest to zero on the faces of their simplex that have the new
        element. If the simplex reaches zero, all four have a share. Inputs: ``element``
        (sets, 3) and ``others`` (sets, 3, 3) in m.
        """
        sides = others - element[:, None]
        table = np.einsum("nia,nja->nij", sides, sides)
        goal = -np.einsum("nia,na->ni", sides, element)
        # The others may be equal or lie on a line.
        ridge = 1e-13 * np.trace(table, axis1=1, axis2=2) + np.finfo(float).tiny
        table += ridge[:, None, None] * np.eye(3)
        least, shares = np.sum(element**2, axis=1), np.zeros((len(element), 3))
        for face in self.faces:
            part = np.linalg.solve(table[:, face][:, :, face], goal[:, face, None])
            part = part[..., 0]
            point = element + np.einsum("ni,nia->na", part, sides[:, face])
            square = np.sum(point**2, axis=1)
            good = (part >= 0).all(axis=1) & (part.sum(axis=1) <= 1) & (square < least)
            if len(face) == 3:
                good &= square < self.accuracy_m**2
            least[good], shares[good] = square[good], 0.0
            shares[np.ix_(good, face)] = part[good]
        return np.column_stack([1 - shares.sum(axis=1), shares])


nearest_directions = NearestDirections()


@dataclass(frozen=True)
class AdmittedPaths:
    """Binary64 sets of the distance vector of two spacecraft, to look for better starts.

    For each interval and both of its ends: ``centers_m`` (intervals, 2, 3) and the
    columns ``spreads_m`` (intervals, 2, 3, columns) as in ``NearestDirections``, and
    ``velocity_rad`` (intervals, 2, 3, 3), by which a change of the start velocity (m/rad,
    in the reference frame) moves the center. ``bend_m`` is the distance by which the path
    can bend from the line between the ends. ``corners`` are the TurnedCorners of the body
    that the path must miss, or None for a sphere. These numbers are not proved.
    """

    centers_m: np.ndarray
    spreads_m: np.ndarray
    velocity_rad: np.ndarray
    bend_m: np.ndarray
    corners: TurnedCorners | None = None


@dataclass(frozen=True)
class BodyClearance:
    """Proved distance of a chaser's center from the turning body of the target.

    ``windows_s`` (windows, 2) are the starts and the ends of short windows (s) that follow
    each other from the stop on. ``proved_m`` holds one lower bound (m) for each of them,
    and ``required_m`` is the radius of the chaser. ``paths`` has a set for each window and
    part of the body, window by window.
    """

    windows_s: np.ndarray
    required_m: float
    proved_m: np.ndarray
    paths: AdmittedPaths

    @property
    def parts(self) -> int:
        """Return the number of parts of the body."""
        return len(self.paths.bend_m) // len(self.windows_s)

    def during(self, start_s, end_s):
        """Return the slice of the windows that meet an interval, None if it is longer."""
        if end_s > self.windows_s[-1, 1]:
            return None
        first = np.searchsorted(self.windows_s[:, 1], start_s, side="right")
        return slice(int(first), int(np.searchsorted(self.windows_s[:, 0], end_s)))

    def margin_m(self, start_s, end_s):
        """Return the least room (m) beside the body in an interval, or -inf."""
        windows = self.during(start_s, end_s)
        if windows is None:
            return -math.inf
        return float(self.proved_m[windows].min()) - self.required_m


@dataclass(frozen=True)
class PairClearance:
    """Proved distance between the centres of two spacecraft without thrust.

    ``times_s`` are the output times (s). ``proved_m`` holds one lower bound (m) for each
    interval between two of them, and ``required_m`` is the distance that the two need.
    ``paths`` are the sets behind the bounds. ``body`` is the BodyClearance of a chaser from
    the target if the rotation of the target is proved, and otherwise None.
    """

    first: str
    second: str
    times_s: tuple
    required_m: float
    proved_m: tuple
    paths: AdmittedPaths
    body: BodyClearance | None = None

    @cached_property
    def margins_m(self) -> tuple:
        """Return for each interval the proved room (m) between the two.

        It is the larger one of the room between the spheres around them and the room
        between the chaser and the body of the target. A negative one proves nothing.
        """
        margins = [bound - self.required_m for bound in self.proved_m]
        if self.body is not None:
            beside = starmap(self.body.margin_m, pairwise(self.times_s))
            margins = map(max, margins, beside)
        return tuple(margins)

    @property
    def clear(self) -> tuple:
        """Return for each interval whether the two are proved clear."""
        return tuple(margin > 0 for margin in self.margins_m)


@dataclass(frozen=True)
class FleetClearance:
    """Proved distances of a fleet without thrust.

    ``times_s`` are the output times (s) after the start. The proof ends with the last of
    them, which may be earlier than the requested one.
    """

    times_s: tuple
    pairs: tuple

    @property
    def windows_s(self) -> tuple:
        """Return the time windows (s) in which every pair is proved clear."""
        return _windows(self.times_s, map(all, zip(*(p.clear for p in self.pairs))))

    def as_dict(self) -> dict:
        """Return the result as a JSON-compatible dictionary without its histories."""
        return {
            "proved_s": self.times_s[-1],
            "clear_windows_s": self.windows_s,
            "pairs": [
                {
                    "spacecraft": (pair.first, pair.second),
                    "required_m": pair.required_m,
                    "smallest_proved_m": max(0.0, min(pair.proved_m)),
                    "smallest_margin_m": min(pair.margins_m),
                    "clear_windows_s": _windows(self.times_s, pair.clear),
                }
                for pair in self.pairs
            ],
        }


class FleetCoastClearance:
    """Prove the distances of a target and its chasers that all fly without thrust.

    Inputs:
        model: ``NonlinearModelBounds``; its drag intervals hold for the whole coast.
        clock: ``ReferenceClockFrame`` of the relative states.
        target_distance_m, peer_distance_m: the distance between the centres that a
            chaser needs from the target and from another chaser (m).
        disturbance_m_s2: bound on any acceleration that the plant leaves out.
        steps_s: first and longest interval between two output times (s). The intervals
            grow, because the spacecraft pass each other closely only near the start. The
            last one may be a fifth longer.
        body: the ``TurningBody`` of the target, for chasers inside its sphere.
    """

    # J2 and drag move the perigee and the apogee. The proof is refused if an orbit leaves
    # the radius range of its start by more than this distance.
    orbit_margin_m = 30000.0
    # The coast is proved for starts that are farther from the center by this much (m, m/s),
    # because a search for burns asks for almost the same starts again and again.
    room = 0.5, 0.05
    # The Taylor order of the coast. One more takes a third longer and gains centimeters.
    order = 6

    def __init__(
        self,
        model,
        clock,
        *,
        target_distance_m,
        peer_distance_m,
        disturbance_m_s2=1e-8,
        steps_s=(5.0, 60.0),
        body=None,
    ):
        """Store the declarations."""
        self.model, self.clock = model, clock
        self.target_distance_m = float(target_distance_m)
        self.peer_distance_m = float(peer_distance_m)
        self.disturbance_m_s2 = float(disturbance_m_s2)
        self.steps_s = tuple(map(float, steps_s))
        self.body = body
        self._last = None

    @property
    def period_s(self):
        """Return the period (s) of the reference orbit."""
        axis, mu = self.clock.semi_major_axis_m, self.clock.mu_m3_s2
        return 2 * math.pi * math.sqrt(axis**3 / mu)

    def __call__(self, q, target_box, relative_boxes, duration_s, pose=None):
        """Return the ``FleetClearance`` for engines that stop at anomaly ``q``.

        Inputs: ``target_box`` holds the target's inertial position (m) and velocity (m/s)
        at ``q`` (rad), ``relative_boxes`` the position (m) and its derivative (m/rad) of
        every chaser in the reference frame. With ``pose``, the TargetPose at ``q``, a
        chaser may also be proved clear beside the target, in the intervals in which the
        TurningBody proves the rotation. The proof may end before ``duration_s``.
        Raises ValueError when not even the first step can be proved, or when the air
        anywhere on the proved coast is too dense for the bound between two output times.
        """
        import flint

        with _ARB_LOCK, flint.ctx.workprec(128):
            ar = _Arithmetic(flint)
            boxes = {TARGET: flint.arb_mat(6, 1)}
            boxes.update(
                (key, flint.arb_mat([[v] for v in ar.vector(box)]))
                for key, box in relative_boxes.items()
            )
            turn = self._to_inertial(q, ar)
            low, high = self._hull(ar.vector(target_box), turn, boxes.values())
        sigma = {
            key: self.model.sigma_target if key == TARGET else self.model.sigma_chaser
            for key in boxes
        }
        drag = (
            max(0.0, math.nextafter(float(min(v[0] for v in sigma.values())), 0)),
            math.nextafter(float(max(v[1] for v in sigma.values())), math.inf),
        )
        model, widths, samples = self._coast(low, high, drag, duration_s)
        times = tuple(sample.time_s for sample in samples)
        turning = None
        if pose is not None:
            with suppress(ValueError):
                turning = self.body(q, target_box, pose)
        with _ARB_LOCK, flint.ctx.workprec(128):
            maps = _DifferenceMaps(samples, turn, widths, flint)
            bend = _Bend(model, samples, self.disturbance_m_s2)
            pairs = []
            for first, second in combinations(boxes, 2):
                relative = boxes[second] - boxes[first]
                bounds, paths = maps.distances(
                    relative,
                    ar.interval(sigma[second]) - ar.interval(sigma[first]),
                    bend,
                )
                required, body = self.peer_distance_m, None
                if first == TARGET:
                    required = self.target_distance_m
                    if turning is not None:
                        # Two chasers need two radii.
                        radius = self.peer_distance_m / 2
                        body = maps.beside(relative, *turning, radius, bend)
                pairs.append(
                    PairClearance(first, second, times, required, bounds, paths, body)
                )
        return FleetClearance(times, tuple(pairs))

    def _coast(self, low, high, drag, duration_s):
        """Return the model, the half-widths of the start box and the coast samples.

        The last coast is used again if its box of starts contains the new one.

        Inputs: the bounds (m, m/s) of the inertial starts, the interval of the drag
        parameters (m^2/kg) and the duration (s).
        """

        def reach(center):
            """Return how far the starts are from a center, with room for the rounding."""
            return np.maximum(high - center, center - low) + 1e-8

        if self._last is not None:
            (center, widths, *same), result = self._last
            if np.all(reach(center) <= widths) and same == [drag, duration_s]:
                return result
        center = (low + high) / 2
        widths = reach(center) + np.repeat(self.room, 3)
        model = replace(self.model, radius_domain_m=self._radii(center))
        proof = CoastSensitivityProof(
            model, disturbance_m_s2=self.disturbance_m_s2, order=self.order
        )
        times = self._times(duration_s)
        samples = proof(center, widths, drag, times, partial=True)
        self._last = (center, widths, drag, duration_s), (model, widths, samples)
        return self._last[1]

    def _times(self, duration_s):
        """Return the output times (s). Each interval is a fifth longer than the last."""
        step, longest = self.steps_s
        times = [0.0]
        while duration_s - times[-1] > 1.2 * step:
            times.append(times[-1] + step)
            step = min(longest, 1.2 * step)
        return [*times, float(duration_s)]

    def _to_inertial(self, q, ar):
        """Return the matrix from a relative state in the reference frame to inertial axes."""
        import flint

        rotation, rate, _ = self.clock.evaluate(ar.scalar(q), ar)
        rotation = flint.arb_mat([list(row) for row in rotation])
        cross = flint.arb_mat([[0, -1, 0], [1, 0, 0], [0, 0, 0]])
        blocks = (rotation, rotation * 0, rotation * cross * rate, rotation * rate)
        rows = [block.tolist() for block in blocks]
        return flint.arb_mat(
            [a + b for a, b in zip(rows[0], rows[1])]
            + [a + b for a, b in zip(rows[2], rows[3])]
        )

    @staticmethod
    def _hull(target, turn, boxes):
        """Return the lower and the upper bounds of a box around every spacecraft."""
        states = [
            [t + v[0] for t, v in zip(target, (turn * box).tolist())] for box in boxes
        ]
        low = [min(float(s[i].lower()) for s in states) for i in range(6)]
        high = [max(float(s[i].upper()) for s in states) for i in range(6)]
        return np.nextafter(low, -np.inf), np.nextafter(high, np.inf)

    def _radii(self, state):
        """Return the radius range (m) for the proof, inside that of the model.

        It is the range of the Kepler orbit through the centre with a margin.
        """
        mu = float(self.model.mu_m3_s2[1])
        position, velocity = state[:3], state[3:]
        radius = np.linalg.norm(position)
        axis = 1 / (2 / radius - velocity @ velocity / mu)
        momentum = np.cross(position, velocity)
        shape = math.sqrt(max(0.0, 1 - momentum @ momentum / (mu * axis)))
        low, high = map(float, self.model.radius_domain_m)
        return (
            max(low, axis * (1 - shape) - self.orbit_margin_m),
            min(high, axis * (1 + shape) + self.orbit_margin_m),
        )


class _Bend:
    """Bound on how far the distance vector of two spacecraft bends from a straight path.

    With central gravity ``mu/r^3`` and ``c = 3 J2 mu R^2 / 2``, the gravity gradient is at
    most ``2 mu/r^3 + 68 c/r^5``: the three terms of the J2 acceleration have gradients of
    at most 50, 6 and 12 times ``c/r^5``. The rest of the relative acceleration is the drag
    of both and twice the unmodelled acceleration.
    """

    # Covers the rounding of the binary64 arithmetic below.
    guard = 1.000001

    def __init__(self, model, samples, disturbance_m_s2):
        """Bound the drag for the radius range of ``model`` and all samples."""
        self.low, high = map(float, model.radius_domain_m)
        self.mu = float(model.mu_m3_s2[1])
        self.flattening = 1.5 * float(max(map(abs, model.j2))) * self.mu
        self.flattening *= float(model.gravity_reference_radius_m) ** 2
        # The three terms of the J2 acceleration are at most 5, 1 and 2 times c/r^4.
        pull = self.mu / self.low**2 + 8 * self.flattening / self.low**4
        step = max(np.diff([s.time_s for s in samples]))
        speed = max(
            np.linalg.norm(
                np.abs(s.center[3:6])
                + np.abs(s.frame[3:6]).sum(axis=1)
                + np.abs(s.basis[3:6]) @ (s.spread.sum(axis=1) + s.offset)
            )
            for s in samples
        )
        air = model.atmosphere
        wind = high * np.linalg.norm(
            [float(max(map(abs, v))) for v in air.rotation_rad_s]
        ) + np.linalg.norm([float(max(map(abs, v))) for v in air.wind_m_s])
        # Between two output times the speed changes by at most the acceleration times the
        # step. A tenth of the gravity is left for the drag, which is checked below.
        speed += step * (1.1 * pull + disturbance_m_s2) + wind
        thickest = max(
            math.exp((float(air.reference_radius_m) - self.low) / float(height))
            for height in air.scale_height_m
        )
        density = float(air.rho0_kg_m3[1]) * thickest
        chaser = float(model.sigma_chaser[1])
        largest = chaser + max(chaser, float(model.sigma_target[1]))
        drag = largest * density * speed**2 / 2
        if drag > 0.1 * pull:
            raise ValueError("The air is too dense for the distance bound")
        self.rest = self.guard * (drag + 2 * disturbance_m_s2)
        self.most = self.guard * 2 * pull + self.rest

    def __call__(self, factor, distance):
        """Return how far the distance vector can bend from a straight path (m).

        Inputs: the largest distance on the path (m), and the ``factor`` (s^2) by which
        a relative acceleration moves the vector away from it. That is ``h^2/8`` for the
        chord of a step h, and ``t^2/2`` for a path that keeps the first velocity until t.
        Raises ValueError when the spacecraft are too far apart or the path is too long.
        """
        # The distance that the accelerations of both allow at most, without a gradient.
        widest = distance + factor * self.most
        # The straight line between two spacecraft dips below both of them.
        low = self.low * (1 - (widest / self.low) ** 2 / 4)
        if low <= self.low / 2:
            raise ValueError("The spacecraft are too far apart")
        gradient = 2 * self.mu / low**3 + 68 * self.flattening / low**5
        share = self.guard * gradient * factor
        if share >= 0.5:
            raise ValueError("The step is too long for the distance bound")
        between = (distance + self.rest * factor) / (1 - share)
        return self.guard**2 * factor * (gradient * between + self.rest)


class _DifferenceMaps:
    """Maps from the start difference of two spacecraft to their later distance vector.

    Inputs: the coast samples, the matrix from relative to inertial states, and the
    half-widths of the start box.
    """

    # Until this time after the start (s), the first velocity alone also gives a bound.
    # It is the better one at first, because the maps start from a box around the fleet.
    straight_s = 300.0

    def __init__(self, samples, turn, widths, flint):
        """Prepare the matrices of every output time."""
        self.flint = flint
        matrix, arb = flint.arb_mat, flint.arb

        def exact(array):
            """Return a binary64 array as an Arb matrix."""
            return matrix([[arb(float(v)) for v in row] for row in array])

        units = [1 / arb(float(v)) for v in widths]
        self.start = matrix(
            [[v * u for v in row] for row, u in zip(turn.tolist(), units)]
        )
        self.place, self.place_rate = (
            matrix(turn.tolist()[first : first + 3]) for first in (0, 3)
        )
        self.drag_unit = 1 / arb(float(samples[0].frame[6, 6]))
        self.times = [sample.time_s for sample in samples]
        self.states = [exact(s.frame[:3, :6]) * self.start for s in samples]
        self.drags = [exact(s.frame[:3, 6:]) for s in samples]
        self.bases = [exact(s.basis[:3]) for s in samples]
        self.spreads = [
            matrix([[arb(0, float(v)) for v in row] for row in s.spread])
            for s in samples
        ]
        self.forced = [
            matrix([[arb(0, 2 * float(v))] for v in s.forced]) for s in samples
        ]

    def distances(self, relative, sigma, bend):
        """Return a lower bound on the distance (m) in every interval, and the sets.

        Inputs: ``relative`` is the difference of the two states in the reference frame,
        ``sigma`` that of the drag parameters (m^2/kg), both as balls. Each bound is the
        better one of two: from the maps, and from the first velocity of the spacecraft.
        """
        matrix = self.flint.arb_mat
        push = matrix([[sigma * self.drag_unit]])
        start = matrix([*(self.start * relative).tolist(), push.tolist()[0]])
        times = np.array(self.times)
        mapped = self._bounds(
            [
                ((state, relative), (drag, push), (basis, spread * start + forced))
                for state, drag, basis, spread, forced in zip(
                    self.states, self.drags, self.bases, self.spreads, self.forced
                )
            ],
            np.diff(times) ** 2 / 8,
            bend,
            since_start=False,
        )
        early = int(np.sum(times <= self.straight_s))
        straight = self._bounds(
            [
                ((self.place + self.place_rate * self.flint.arb(t), relative),)
                for t in self.times[:early]
            ],
            times[1:early] ** 2 / 2,
            bend,
            since_start=True,
        )
        for index, bound in enumerate(straight[0]):
            if bound > mapped[0][index]:
                for all_mapped, all_straight in zip(mapped, straight):
                    all_mapped[index] = all_straight[index]
        bounds, *paths = mapped
        return tuple(bounds), AdmittedPaths(*map(np.array, paths))

    def beside(self, relative, windows_s, corners, radius_m, bend):
        """Return the BodyClearance of a chaser on the path of its first velocity.

        Inputs: ``relative`` as in ``distances``, the windows and the TurnedCorners of
        ``TurningBody``, and the radius of the chaser (m).
        """
        place, rate, start, spread = (
            np.array([[float(part(v)) for v in row] for row in m.tolist()])
            for m, part in (
                (self.place, self.flint.arb.mid),
                (self.place_rate, self.flint.arb.mid),
                (relative, self.flint.arb.mid),
                (relative, self.flint.arb.rad),
            )
        )
        maps = place + rate * windows_s[..., None, None]
        centers, spreads = (maps @ start)[..., 0], maps * spread[:, 0]
        reach = np.linalg.norm(np.abs(centers) + np.abs(spreads).sum(axis=3), axis=2)
        farthest = bend.guard * np.maximum.accumulate(reach.max(axis=1))
        bends = np.array(
            [bend(t**2 / 2, far) for t, far in zip(windows_s[:, 1], farthest)]
        )
        parts = len(corners.angles) // len(windows_s)
        sets = (centers, spreads, maps[..., 3:], bends)
        paths = AdmittedPaths(
            *(np.repeat(part, parts, axis=0) for part in sets), corners
        )
        aims = nearest_directions(paths.centers_m, paths.spreads_m, corners.centers_m)
        along = np.einsum("na,nea->ne", aims, paths.centers_m)
        along -= np.abs(np.einsum("na,neac->nec", aims, paths.spreads_m)).sum(axis=2)
        room = along.min(axis=1) - paths.bend_m - corners.support(aims)
        return BodyClearance(
            windows_s, radius_m, room.reshape(-1, parts).min(axis=1), paths
        )

    def _bounds(self, places, factors, bend, *, since_start):
        """Return the bounds (m) of a description of the path and its ``AdmittedPaths``.

        Inputs: ``places`` holds for each output time the pairs of a matrix and a vector
        whose products add up to the position. ``factors`` are those of ``_Bend``. The
        path bends during the interval, or ``since_start``: then the largest distance
        since the first output time counts.
        Outputs: lists with an entry for each interval.
        """
        sets = [self._set(terms) for terms in places]
        centers, spreads, velocity = (
            np.array([[a[k], b[k]] for a, b in pairwise(sets)]) for k in range(3)
        )
        bounds, bends = [], []
        aims = nearest_directions(centers, spreads) if len(centers) else ()
        for index, (aim, factor) in enumerate(zip(aims, factors)):
            row = self.flint.arb_mat([[self.flint.arb(float(v)) for v in aim]])
            along = min(
                float(sum(((row * m) * v)[0, 0] for m, v in terms).lower())
                for terms in places[index : index + 2]
            )
            first = 0 if since_start else index
            farthest = max(end[3] for end in sets[first : index + 2])
            bends.append(bend(factor, bend.guard * farthest))
            bounds.append(math.nextafter(along - bends[-1], -math.inf))
        return bounds, list(centers), list(spreads), list(velocity), bends

    def _set(self, terms):
        """Return the center, the spread, the velocity map and the largest length (m)."""
        columns = [
            np.array([[float(v.mid()) for v in row] for row in m.tolist()])
            for m, _ in terms
        ]
        vectors = [[row[0] for row in v.tolist()] for _, v in terms]
        center = sum(m @ [float(v.mid()) for v in u] for m, u in zip(columns, vectors))
        spread = np.zeros((3, 14))
        parts = [m * [float(v.rad()) for v in u] for m, u in zip(columns, vectors)]
        parts = np.hstack(parts)
        spread[:, : parts.shape[1]] = parts
        whole = sum((m * v for m, v in terms), self.flint.arb_mat(3, 1)).tolist()
        length = np.linalg.norm([float(abs(row[0]).upper()) for row in whole])
        return center, spread, columns[0][:, 3:], length
