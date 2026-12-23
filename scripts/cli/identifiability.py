"""identifiability.py: command line that bounds drag identifiability for a study.

``orbexa-identifiability --config C --study S`` builds the declared plant and
sensor supports of a study and writes, for each chaser-to-target range, the
duration up to which no estimator can guarantee separating any two drag
candidates of the prior, together with the certificates at chosen durations.
The output defaults to ``results/identifiability/<study_id>/``.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.common.serialization import digest


class IdentifiabilityCommand:
    """Parse ``orbexa-identifiability`` arguments and write the bound record."""

    def __call__(self, argv=None) -> int:
        """Run the command.

        Inputs: ``argv`` as for ``argparse``; ``None`` reads ``sys.argv``.
        Outputs: writes ``drag-distinguishability.json``, prints it and returns
        0, or exits through ``argparse`` when an input is missing or invalid.
        """
        parser = argparse.ArgumentParser(
            description="Bound drag identifiability for a declared study."
        )
        parser.add_argument("--config", type=Path, required=True)
        parser.add_argument("--study", type=Path, required=True)
        parser.add_argument(
            "--ranges-m",
            type=float,
            nargs="+",
            default=[300.0, 30.0, 3.0, 0.3],
            help="Lower bounds on the chaser-to-target range, one arc each",
        )
        parser.add_argument(
            "--durations-s",
            type=float,
            nargs="+",
            default=[30.0, 60.0, 120.0, 600.0, 6000.0],
            help="Arc durations to certify",
        )
        parser.add_argument("--output-dir", type=Path)
        args = parser.parse_args(argv)
        try:
            record = self.record(
                args.config, args.study, args.ranges_m, args.durations_s
            )
            output = args.output_dir or (
                ProjectLayout.current().results_root
                / "identifiability"
                / record["study_id"]
            )
            output.mkdir(parents=True, exist_ok=True)
            text = json.dumps(record, indent=2, allow_nan=False)
            (output / "drag-distinguishability.json").write_text(text + "\n")
        except (OSError, ValueError, TypeError, KeyError) as error:
            parser.error(str(error))
        print(text)
        return 0

    @staticmethod
    def record(config_path, study_path, ranges_m, durations_s) -> dict:
        """Return the bound record of one study declaration.

        Inputs: the configuration and study paths, range lower bounds (m) and
        durations (s). Study options are resolved through
        ``NonlinearStudyOptions`` so omitted defaults apply. The arc radius
        interval is the configured semi-major axis scaled by the largest prior
        eccentricity and widened by the relative position limit of the study's
        plant. The semi-major axis bound is the configured axis plus that limit.
        Outputs: a JSON-compatible dictionary with the SHA-256 of both input
        files, the arc, and per range the whole-prior horizon (s) and one
        certificate per duration.
        """
        from orbexa.common.serialization import file_digest
        from orbexa.estimation.membership.distinguishability import (
            DragArc,
            DragDistinguishability,
            MeasurementAmbiguity,
        )
        from orbexa.estimation.navigation.records import StudySensorProfile
        from orbexa.mission.profile import (
            NonlinearStudyOptions,
            controller_prior,
            declared_position_limit_m,
            reference_environment,
        )
        from orbexa.models.configuration.model import SimulationConfig

        config = SimulationConfig.load(str(config_path))
        study = json.loads(Path(study_path).read_text())
        declared = dict(study["options"])
        declared.pop("scope", None)
        if "sensor" in declared:
            sensor = dict(declared["sensor"])
            sensor.pop("scope", None)
            declared["sensor"] = StudySensorProfile(**sensor)
        options = NonlinearStudyOptions(**declared)
        model = reference_environment(
            config,
            sigma_target=options.target_sigma_prior_m2_kg,
            sigma_chaser=options.chaser_sigma_prior_m2_kg,
            relative_position_limit_m=declared_position_limit_m(config, options),
        )
        ambiguity = MeasurementAmbiguity.from_profile(options.sensor)
        bound = DragDistinguishability(model, ambiguity)
        axis = float(config.orbit.semi_major_axis)
        eccentricity = float(
            controller_prior(config, options).feasible_sets["eccentricity"][1]
        )
        margin = float(model.relative_position_limit_m)
        radius = (
            axis * (1 - eccentricity) - margin,
            axis * (1 + eccentricity) + margin,
        )
        arcs = []
        for closest in ranges_m:
            arc = DragArc(radius, axis + margin, closest)
            arcs.append(
                {
                    "minimum_range_m": closest,
                    "prior_acceleration_gap_m_s2": bound.acceleration_gap(arc),
                    "prior_indistinguishable_horizon_s": bound.horizon_s(arc),
                    "certificates": [
                        bound.certificate(arc, duration).as_dict()
                        for duration in durations_s
                    ],
                }
            )
        return {
            "schema": "orbexa.drag_distinguishability.v1",
            "study_id": study["study_id"],
            "config_sha256": file_digest(config_path),
            "study_sha256": file_digest(study_path),
            "plant_fingerprint": digest(model.as_dict()),
            "radius_interval_m": radius,
            "semi_major_axis_upper_m": axis + margin,
            "measurement_ambiguity": {
                "range_noise_m": ambiguity.range_noise_m,
                "bearing_component_noise": ambiguity.bearing_component_noise,
                "gnss_position_error_m": ambiguity.gnss_position_error_m,
                "gnss_velocity_error_m_s": ambiguity.gnss_velocity_error_m_s,
            },
            "scope": (
                "Worst-case indistinguishability of the whole drag prior from "
                "the same state and commands; a True certificate proves no "
                "estimator can guarantee a support contraction on that arc, "
                "and a False one proves nothing. The arc bounds come from the "
                "configured orbit, the eccentricity prior and the relative "
                "position limit. They omit J2, drag and relative velocity, so "
                "each certificate assumes that the osculating orbits of both "
                "spacecraft stay inside them."
            ),
            "arcs": arcs,
        }


identifiability = IdentifiabilityCommand()


def main(argv=None) -> int:
    """Console entry point for ``orbexa-identifiability``."""
    return identifiability(argv)


if __name__ == "__main__":
    raise SystemExit(main())
