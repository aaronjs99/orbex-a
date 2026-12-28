"""clearance.py: Proof that spacecraft without thrust keep clear of each other for orbits.

One coast proof covers the target and all chasers. The distance of two of them follows from
the difference of their starts, which the navigation knows far better than either orbit.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from itertools import combinations

import numpy as np
from orbexa.common.intervals import _ARB_LOCK, _Arithmetic
from orbexa.proofs.coast import CoastSensitivityProof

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


@dataclass(frozen=True)
class PairClearance:
    """Proved distance between the centres of two spacecraft without thrust.

    ``proved_m`` holds one lower bound (m) for each interval between two output times, and
    ``required_m`` is the distance that the two need.
    """

    first: str
    second: str
    required_m: float
    proved_m: tuple

    @property
    def clear(self) -> tuple:
        """Return for each interval whether the proved distance is large enough."""
        return tuple(bound > self.required_m for bound in self.proved_m)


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
                    "smallest_proved_m": min(pair.proved_m),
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
    """

    # J2 and drag move the perigee and the apogee. The proof is refused if an orbit leaves
    # the radius range of its start by more than this distance.
    orbit_margin_m = 30000.0

    def __init__(
        self,
        model,
        clock,
        *,
        target_distance_m,
        peer_distance_m,
        disturbance_m_s2=1e-8,
        steps_s=(5.0, 60.0),
    ):
        """Store the declarations."""
        self.model, self.clock = model, clock
        self.target_distance_m = float(target_distance_m)
        self.peer_distance_m = float(peer_distance_m)
        self.disturbance_m_s2 = float(disturbance_m_s2)
        self.steps_s = tuple(map(float, steps_s))

    def __call__(self, q, target_box, relative_boxes, duration_s):
        """Return the ``FleetClearance`` for engines that stop at anomaly ``q``.

        Inputs: ``target_box`` holds the target's inertial position (m) and velocity (m/s)
        at ``q`` (rad), ``relative_boxes`` the position (m) and its derivative (m/rad) of
        every chaser in the reference frame. The proof may end before ``duration_s`` (s).
        Raises ValueError when not even the first step can be proved.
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
            start, widths = self._hull(ar.vector(target_box), turn, boxes.values())
        sigma = {
            key: self.model.sigma_target if key == TARGET else self.model.sigma_chaser
            for key in boxes
        }
        drag = (
            max(0.0, math.nextafter(float(min(v[0] for v in sigma.values())), 0)),
            math.nextafter(float(max(v[1] for v in sigma.values())), math.inf),
        )
        model = replace(self.model, radius_domain_m=self._radii(start))
        samples = CoastSensitivityProof(model, disturbance_m_s2=self.disturbance_m_s2)(
            start, widths, drag, self._times(duration_s), partial=True
        )
        times = tuple(sample.time_s for sample in samples)
        with _ARB_LOCK, flint.ctx.workprec(128):
            maps = _DifferenceMaps(samples, turn, widths, flint)
            bend = _Bend(model, samples, self.disturbance_m_s2)
            pairs = []
            for first, second in combinations(boxes, 2):
                bounds = maps.distances(
                    boxes[second] - boxes[first],
                    ar.interval(sigma[second]) - ar.interval(sigma[first]),
                    bend,
                )
                required = (
                    self.target_distance_m if first == TARGET else self.peer_distance_m
                )
                pairs.append(PairClearance(first, second, required, bounds))
        return FleetClearance(times, tuple(pairs))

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
        """Return the centre and half-widths of a box around every spacecraft."""
        states = [
            [t + v[0] for t, v in zip(target, (turn * box).tolist())] for box in boxes
        ]
        low = [min(float(s[i].lower()) for s in states) for i in range(6)]
        high = [max(float(s[i].upper()) for s in states) for i in range(6)]
        center = (np.array(low) + np.array(high)) / 2
        reach = np.maximum(high - center, center - low)
        return center, np.nextafter(reach * (1 + 1e-12) + 1e-9, np.inf)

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
    """Bound on how far the distance vector of two spacecraft bows from its chord.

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

    def __call__(self, step, distance):
        """Return how far the distance vector can bow from its chord in one step (m).

        Inputs: the length of the step (s) and the larger distance at its ends (m).
        Raises ValueError when the spacecraft are too far apart or the step is too long.
        """
        eighth = step**2 / 8
        # The distance that the accelerations of both allow at most, without a gradient.
        widest = distance + eighth * self.most
        # The straight line between two spacecraft dips below both of them.
        low = self.low * (1 - (widest / self.low) ** 2 / 4)
        if low <= self.low / 2:
            raise ValueError("The spacecraft are too far apart")
        gradient = 2 * self.mu / low**3 + 68 * self.flattening / low**5
        share = self.guard * gradient * eighth
        if share >= 0.5:
            raise ValueError("The step is too long for the distance bound")
        between = (distance + self.rest * eighth) / (1 - share)
        return self.guard**2 * eighth * (gradient * between + self.rest)


class _DifferenceMaps:
    """Maps from the start difference of two spacecraft to their later distance vector.

    Inputs: the coast samples, the matrix from relative to inertial states, and the
    half-widths of the start box.
    """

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
        """Return a lower bound on the distance (m) in every interval.

        Inputs: ``relative`` is the difference of the two states in the reference frame,
        ``sigma`` that of the drag parameters (m^2/kg), both as balls.
        """

        def unit(vector):
            """Return the direction of a vector, or zero for a zero vector."""
            return vector / (np.linalg.norm(vector) or 1.0)

        matrix = self.flint.arb_mat
        push = matrix([[sigma * self.drag_unit]])
        start = matrix([*(self.start * relative).tolist(), push.tolist()[0]])
        rests = [s * start + f for s, f in zip(self.spreads, self.forced)]
        parts = list(zip(self.states, self.drags, self.bases, rests))
        vectors = [
            (a * relative + b * push + c * rest).tolist() for a, b, c, rest in parts
        ]
        middle = [np.array([float(row[0].mid()) for row in v]) for v in vectors]
        outer = [
            np.linalg.norm([float(abs(row[0]).upper()) for row in v]) for v in vectors
        ]
        result = []
        for index, step in enumerate(np.diff(self.times)):
            aim = (1 - 1e-12) * unit(unit(middle[index]) + unit(middle[index + 1]))
            row = matrix([[self.flint.arb(float(v)) for v in aim]])
            along = min(
                float(
                    ((row * a) * relative + (row * b) * push + (row * c) * rest)[
                        0, 0
                    ].lower()
                )
                for a, b, c, rest in parts[index : index + 2]
            )
            bow = bend(step, bend.guard * max(outer[index : index + 2]))
            result.append(max(0.0, math.nextafter(along - bow, -math.inf)))
        return tuple(result)
