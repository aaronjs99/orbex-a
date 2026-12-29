"""turning_body.py: Room that a turning body leaves beside straight paths past it.

The room is proved for short windows after a start. In each window the parts of the body
are convex, and a direction separates a part from the path if the path reaches farther
along it than every corner of the part.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from fractions import Fraction
from itertools import pairwise

import numpy as np
from orbexa.common.intervals import _ARB_LOCK, _Arithmetic
from orbexa.models.dynamics.reference_frame import exact
from orbexa.proofs.attitude import AttitudeFlowEncloser
from orbexa.proofs.nonlinear import NonlinearFlowEncloser
from orbexa.proofs.reachability import ReachabilityConfig


@dataclass(frozen=True)
class TurnedCorners:
    """Corners of convex bodies whose attitude is known up to a small turn.

    Each of the n sets has the same number of corners. ``centers_m`` and ``spreads_m``
    (n, corners, 3) enclose the corners in the nominal attitude, ``lengths_m`` (n, corners)
    bounds their distance from the center of the turn, and ``angles`` (n) bounds the further
    turn about any axis (rad).
    """

    centers_m: np.ndarray
    spreads_m: np.ndarray
    lengths_m: np.ndarray
    angles: np.ndarray

    # Covers the rounding of the binary64 arithmetic behind these arrays and in ``support``.
    guard_m = 1e-6

    def __getitem__(self, index):
        """Return the chosen sets."""
        parts = self.centers_m, self.spreads_m, self.lengths_m, self.angles
        return TurnedCorners(*(part[index] for part in parts))

    def support(self, aims):
        """Return how far each body reaches along a direction at most (m).

        A turn by the angle a moves a corner to a direction that is at most a closer to the
        given one. Input: directions (n, 3), not longer than a unit vector.
        """
        along = np.einsum("na,nca->nc", aims, self.centers_m)
        along += np.einsum("na,nca->nc", np.abs(aims), self.spreads_m)
        along = np.clip(along, -self.lengths_m, self.lengths_m)
        turn = np.minimum(self.angles, np.pi)[:, None]
        across = np.sqrt(self.lengths_m**2 - along**2)
        turned = along * np.cos(turn) + across * np.sin(turn)
        whole = along >= self.lengths_m * np.cos(turn)
        return np.where(whole, self.lengths_m, turned).max(axis=1) + self.guard_m


class TurningBody:
    """Place the parts of a drifting target in short windows after a stop of the engines.

    Inputs: ``parts`` holds for each convex part the corners (m) in body axes about the
    center of mass, ``inertia`` is the 3x3 inertia (kg m^2) about it, and ``model`` and
    ``clock`` are the ``NonlinearModelBounds`` and the ``ReferenceClockFrame``.
    """

    # The first and the longest window (rad), and the growth from one to the next. A chaser
    # may start centimeters beside the body, where a long window hides the room.
    first, longest, growth = Fraction(1, 8000), Fraction(1, 1000), Fraction(9, 8)
    # The windows end after this time (rad), or earlier with the proof of the rotation.
    span = Fraction(31, 100)

    def __init__(self, parts, inertia, model, clock):
        """Store the corners (parts, corners, 3) as binary64 numbers and the models."""
        self.parts = np.array([[list(map(float, v)) for v in part] for part in parts])
        self.inertia, self.model, self.clock = inertia, model, clock
        config = ReachabilityConfig(max_step=self.longest)
        self.orbit = NonlinearFlowEncloser(config)
        self.rotation = AttitudeFlowEncloser(config)
        self._last = None

    def __call__(self, q, target_box, pose):
        """Return the windows (s) and the TurnedCorners in them, in inertial axes.

        The result for the last arguments is kept, because a search for burns asks for it
        again and again.

        Inputs: the anomaly (rad) of the stop, and the inertial state box and the TargetPose
        of the target there.
        Outputs: an array (windows, 2) with outward bounds of the start and the end of
        every window, and the corners with one set for each window and part, window by
        window. The end of the last window is a lower bound. Raises ValueError when the
        rotation is not proved for the first piece.
        """
        if self._last is None or self._last[0] != (q, target_box, pose):
            self._last = (q, target_box, pose), self._windows(q, target_box, pose)
        return self._last[1]

    def _windows(self, q, target_box, pose):
        """Compute the result of ``__call__``."""
        import flint

        start, end = exact(q), exact(q) + self.span
        clock = replace(self.clock, q_domain=(start, end))
        orbit = self.orbit.enclose_target(
            target_box, start, self.span, self.model, clock
        )
        rotation = self.rotation.enclose(
            pose.rotation,
            pose.error,
            pose.body_rate,
            orbit,
            self.inertia,
            self.model,
            clock,
            partial=True,
        )
        if not rotation.proven:
            raise ValueError("No rotation of the target is proved: " + rotation.reason)
        cuts, step = [start], self.first
        while cuts[-1] < rotation.segments[-1].anomaly[1]:
            cuts.append(min(rotation.segments[-1].anomaly[1], cuts[-1] + step))
            step = min(self.longest, step * self.growth)
        times, elapsed, turns, angles = [], (0, 0), [], []
        for cut, following in pairwise(cuts):
            passed = clock.elapsed_bounds(cut, following)
            later = elapsed[0] + passed.lower[0], elapsed[1] + passed.upper[0]
            times.append((elapsed[0], later[1]))
            elapsed = later
            with _ARB_LOCK, flint.ctx.workprec(128):
                ar = _Arithmetic(flint)
                nominal, angle = rotation.nominal_box(cut, following, ar)
                nominal = list(map(ar.interval, zip(nominal.lower, nominal.upper)))
                nominal = [nominal[row : row + 3] for row in (0, 3, 6)]
                frame = clock.rotation(ar.interval((cut, following)), ar)
                turn = flint.arb_mat([list(row) for row in frame])
                turn = (turn * flint.arb_mat(nominal)).tolist()
                turns.append(
                    [[(float(v.mid()), float(v.rad())) for v in row] for row in turn]
                )
            angles.append(float(angle))
        times[-1] = times[-1][0], math.nextafter(elapsed[0], 0)
        turns, sets = np.array(turns), (-1, *self.parts.shape[1:])
        centers, spreads = (
            np.einsum("wab,pcb->wpca", turn, part).reshape(sets)
            for turn, part in (
                (turns[..., 0], self.parts),
                (turns[..., 1], np.abs(self.parts)),
            )
        )
        lengths = np.tile(np.linalg.norm(self.parts, axis=2), (len(turns), 1))
        corners = TurnedCorners(
            centers, spreads, lengths, np.repeat(np.array(angles), len(self.parts))
        )
        return np.array(times, dtype=float), corners
