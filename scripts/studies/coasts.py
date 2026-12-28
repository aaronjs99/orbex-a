"""coasts.py: Certify drag identification on the coasts of a recorded disposal.

The arcs between the disposal burns are read from a saved mission. Each gets a proof of
its motion, a certificate that holds for every admitted measurement record, and the drag
range that one synthetic record gives.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import replace

import numpy as np
from orbexa.estimation.membership.coast import CoastDragIdentification
from orbexa.proofs.coast import CoastSensitivityProof


class RecordedCoastIdentification:
    """Certify and run drag identification on every coast of a saved disposal.

    Inputs: ``model`` is the plant of the study; ``sensor`` supplies the satellite
    navigation error bounds; ``prior_m2_kg`` is the drag range of the captured assembly;
    ``disturbance_m_s2`` bounds the acceleration that the plant leaves out; ``seed`` sets
    the synthetic measurement noise.
    """

    # The shortest time between two measurements that are used.
    measurement_period_s = 19.5
    # The last recorded state may lie just below the entry altitude, where the radius
    # domain of the mission ends.
    domain_margin_m = 5000.0

    def __init__(self, model, sensor, prior_m2_kg, disturbance_m_s2, *, seed=0):
        """Store the declarations."""
        self.model, self.prior = model, tuple(prior_m2_kg)
        self.half_widths = np.r_[
            np.full(3, sensor.gnss_position_error_m),
            np.full(3, sensor.gnss_velocity_error_m_s),
        ]
        self.disturbance_m_s2, self.seed = float(disturbance_m_s2), int(seed)

    @staticmethod
    def arcs(disposal):
        """Return the (start, end) times (s) of the arcs between the recorded burns."""
        burns = [
            (row["time_s"], row["time_s"] + row["duration_s"])
            for row in disposal["controls"]
            if row["phase"] == "finite_burn"
        ]
        starts = [disposal["history"][0]["time_s"], *(end for _, end in burns)]
        ends = [*(start for start, _ in burns), disposal["history"][-1]["time_s"]]
        return [(a, b) for a, b in zip(starts, ends) if b - a > 1.0]

    def __call__(self, disposal):
        """Return the record of all coasts of a saved ``deorbit`` stage.

        An arc whose proof fails is reported with the reason and no certificate.
        """
        low, high = map(
            float,
            disposal["audit"]["environment_contract"]["source_model"][
                "radius_domain_m"
            ],
        )
        domain = (low - self.domain_margin_m, high + self.domain_margin_m)
        proof = CoastSensitivityProof(
            replace(self.model, radius_domain_m=domain),
            disturbance_m_s2=self.disturbance_m_s2,
        )
        times = np.array([row["time_s"] for row in disposal["history"]])
        states = np.array(
            [
                [*row["position_eci_m"], *row["velocity_eci_m_s"]]
                for row in disposal["history"]
            ]
        )
        generator, coasts = np.random.default_rng(self.seed), []
        for start, end in self.arcs(disposal):
            nodes = [int(np.abs(times - start).argmin())]
            for index in np.flatnonzero((times > start) & (times <= end)):
                if times[index] - times[nodes[-1]] >= self.measurement_period_s:
                    nodes.append(int(index))
            if len(nodes) < 2:
                continue
            truth = states[nodes]
            noise = generator.uniform(-1, 1, truth.shape) * self.half_widths
            coasts.append(self._coast(proof, times[nodes], truth, truth + noise))
        return {
            "drag_prior_m2_kg": self.prior,
            "measurement_half_widths": self.half_widths.tolist(),
            "domain_margin_m": self.domain_margin_m,
            "measurement_period_s": self.measurement_period_s,
            "disturbance_m_s2": self.disturbance_m_s2,
            "noise_seed": self.seed,
            "coasts": coasts,
            "scope": (
                "A guaranteed certificate holds for every measurement error inside the "
                "bounds on the recorded motion. It assumes the declared gravity and atmosphere, so an unknown "
                "air density changes only the product of density and drag parameter. "
                "The identified range uses recorded simulated states with synthetic "
                "noise."
            ),
        }

    def _coast(self, proof, times, truth, record):
        """Return the certificate and the identified range of one coast.

        Inputs: the measurement times (s), and the recorded and measured states then.
        """
        result = {
            "start_s": float(times[0]),
            "duration_s": float(times[-1] - times[0]),
            "lowest_radius_m": float(np.linalg.norm(truth[:, :3], axis=1).min()),
        }
        try:
            # Every first measurement of this motion admits only starts inside this box.
            samples = proof(
                truth[0], 2 * self.half_widths, self.prior, times - times[0]
            )
            identification = CoastDragIdentification(
                samples, self.half_widths, self.prior
            )
            return result | {
                "certificate": identification.certificate().as_dict(),
                "identified_range_m2_kg": identification.contract(record),
            }
        except ValueError as error:
            return result | {"certificate": None, "reason": str(error)}
