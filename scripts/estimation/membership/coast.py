"""coast.py: Certified drag identification from satellite navigation on a coast.

A coast has no thrust, so no actuator error can hide the drag. The start of the coast is
known only as well as satellite navigation measures it. ``CoastDragIdentification``
answers two questions from one proved coast:

- before the flight: which drag difference can no admitted noise hide?
- after the flight: which drag values fit the recorded measurements?

Both use one argument. A weighted sum of all measurements depends on the drag parameter
with a coefficient near 1, and on the unknown start with coefficients near 0. A linear
program chooses the weights numerically. Every bound is then computed for these weights
with outward rounding, so an inexact optimum costs tightness and not validity.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np
from orbexa.common.intervals import _ARB_LOCK

DRAG = 6


@dataclass(frozen=True)
class CoastDragCertificate:
    """Largest drag difference that two motions with one common record can have.

    All drag parameters are in m^2/kg. ``guaranteed`` is True when
    ``unresolved_m2_kg`` is below the prior width: every record then excludes a part of
    the prior.
    """

    duration_s: float
    measurement_epochs: int
    prior_m2_kg: tuple
    unresolved_m2_kg: float
    guaranteed: bool

    def as_dict(self) -> dict:
        """Return the certificate as a JSON-compatible dictionary."""
        return asdict(self)


class CoastDragIdentification:
    """Identify the drag parameter of one coasting body from bounded measurements.

    Inputs: ``samples`` is the result of a ``CoastSensitivityProof``; ``half_widths`` are
    the six bounds on the measurement error, position (m) and velocity (m/s) in inertial
    axes; ``prior_m2_kg`` is the drag range of that proof. The start box of the proof must
    contain the true start. Measurements are taken at every sample.
    """

    def __init__(self, samples, half_widths, prior_m2_kg):
        """Store the proof and the measurement bounds; raise ValueError if invalid."""
        self.samples = tuple(samples)
        self.half_widths = np.asarray(half_widths, dtype=float)
        self.prior = tuple(map(float, prior_m2_kg))
        if (
            len(self.samples) < 2
            or self.half_widths.shape != (6,)
            or np.any(self.half_widths <= 0)
            or not 0 <= self.prior[0] < self.prior[1]
        ):
            raise ValueError("Identification needs a coast, noise bounds and a prior")
        self._rows = np.concatenate([s.frame[:6] for s in self.samples])
        # The drag parameter is its middle plus the drag coordinate times its reach.
        self._middle = self.samples[0].center[DRAG]
        self._reach = self.samples[0].frame[DRAG, DRAG]

    def _weights(self, center, limits, start_limit):
        """Return weights whose sum of measurements bounds the drag coordinate above.

        Inputs: ``center`` and ``limits`` describe the numerical constraints
        ``|rows r - center| <= limits``; ``start_limit`` bounds every coordinate.
        """
        from scipy.optimize import linprog

        scaled = self._rows / limits[:, None]
        cost = np.zeros(7)
        cost[DRAG] = -1
        result = linprog(
            cost,
            A_ub=np.vstack((scaled, -scaled)),
            b_ub=np.r_[center / limits + 1, 1 - center / limits],
            bounds=[(-start_limit, start_limit)] * 7,
            method="highs",
        )
        if not result.success:
            return None
        marginals = result.ineqlin.marginals
        count = len(limits)
        return (marginals[count:] - marginals[:count]) / limits

    def _combine(self, weights, start_limit, record=None, sign=1):
        """Return an upper bound on the drag coordinate for the given weights.

        Inputs: ``start_limit`` bounds the start coordinates. ``record`` holds measured
        states, one row per sample; ``sign`` -1 then bounds the negated coordinate.
        Without a record the bound is for the difference of two motions that share one.
        Outputs: an Arb upper bound, or None when the weights do not isolate the drag.
        """
        import flint

        arb = flint.arb
        coefficients = [arb(0)] * 7
        total = arb(0)
        noise = [arb(float(v)) * (2 if record is None else 1) for v in self.half_widths]
        weights = weights.reshape(-1, 6)
        for index, (sample, row) in enumerate(zip(self.samples, weights)):
            if not np.any(row):
                continue
            row = [arb(float(v)) for v in row]
            pulled = [
                sum(row[i] * arb(float(sample.frame[i, j])) for i in range(6))
                for j in range(7)
            ]
            turned = [
                sum(row[i] * arb(float(sample.basis[i, j])) for i in range(6))
                for j in range(7)
            ]
            coefficients = [
                c
                + pulled[j]
                + sum(p * arb(0, float(e)) for p, e in zip(turned, sample.spread[:, j]))
                for j, c in enumerate(coefficients)
            ]
            total += sum(abs(v) * n for v, n in zip(row, noise))
            if record is None:
                total += sum(
                    2 * abs(p) * float(e) for p, e in zip(turned, sample.forced)
                )
            else:
                total += sum(
                    sign * w * (arb(float(y)) - arb(float(c)))
                    for w, y, c in zip(row, record[index], sample.center)
                )
                total += sum(abs(p) * float(e) for p, e in zip(turned, sample.offset))
        gain = coefficients.pop(DRAG)
        if not gain > 0:
            return None
        total += sum(abs(v) for v in coefficients) * start_limit
        # A negative total is divided by the largest gain, a positive one by the least.
        return max(total / gain.lower(), total / gain.upper(), key=lambda v: v.upper())

    def _limits(self, factor):
        """Return the constraint half-widths with the proved nonlinear part added."""
        return np.concatenate(
            [
                factor * self.half_widths
                + factor * (np.abs(s.basis[:6]) @ (s.spread.sum(axis=1) + s.offset))
                for s in self.samples
            ]
        )

    def _to_drag(self, bound):
        """Return a bound on the drag coordinate as an Arb drag difference (m^2/kg)."""
        import flint

        return bound * flint.arb(float(self._reach))

    def certificate(self) -> CoastDragCertificate:
        """Bound the drag difference that some admitted record cannot reveal."""
        import flint

        low, high = self.prior
        unresolved = float(np.nextafter(high - low, np.inf))
        limits = self._limits(2.0)
        weights = self._weights(np.zeros(len(limits)), limits, 2.0)
        with _ARB_LOCK, flint.ctx.workprec(128):
            bound = None if weights is None else self._combine(weights, 2)
            if bound is not None:
                unresolved = min(
                    unresolved,
                    float(np.nextafter(float(self._to_drag(bound).upper()), np.inf)),
                )
        return CoastDragCertificate(
            self.samples[-1].time_s,
            len(self.samples),
            self.prior,
            unresolved,
            unresolved < high - low,
        )

    def contract(self, record) -> tuple:
        """Return the drag range (m^2/kg) that fits a measured record.

        Inputs: ``record`` has one row of six measured components per sample.
        Outputs: the outward-rounded range, inside the prior. It contains the true
        parameter when the proof, the noise bounds and the start box hold.
        Raises ValueError for a record of another shape or one that no admitted motion fits.
        """
        import flint

        record = np.asarray(record, dtype=float)
        if record.shape != (len(self.samples), 6) or not np.all(np.isfinite(record)):
            raise ValueError("The record needs six finite components for every sample")
        shift = np.concatenate([y - s.center[:6] for y, s in zip(record, self.samples)])
        limits, bounds = self._limits(1.0), []
        for sign in (1, -1):
            weights = self._weights(sign * shift, limits, 1.0)
            if weights is None:
                raise ValueError("No admitted motion fits the measured record")
            with _ARB_LOCK, flint.ctx.workprec(128):
                bound = self._combine(weights, 1, record, sign)
                bounds.append(None if bound is None else self._to_drag(bound))
        low, high = self.prior
        with _ARB_LOCK, flint.ctx.workprec(128):
            middle = flint.arb(float(self._middle))
            upper, lower = high, low
            if bounds[0] is not None:
                upper = min(
                    high,
                    float(np.nextafter(float((middle + bounds[0]).upper()), np.inf)),
                )
            if bounds[1] is not None:
                lower = max(
                    low,
                    float(np.nextafter(float((middle - bounds[1]).lower()), -np.inf)),
                )
        if lower > upper:
            raise ValueError("No admitted motion fits the measured record")
        return lower, upper
