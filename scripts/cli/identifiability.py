"""identifiability.py: command line that bounds drag identifiability for a study.

``orbexa-identifiability --config C --study S`` builds the declared plant and
sensor supports of a study and writes, for each chaser-to-target range, the
duration up to which no estimator can guarantee separating any two drag
candidates of the prior, together with the certificates at chosen durations. It
gives each bound for equal applied inputs and for an actuator bias that may hide the
difference. ``--spacecraft`` adds the captured assembly coasting on satellite
navigation alone. ``--mission-record`` reads the
saved lifecycle of a mission, certifies the drag identification on each orbit arc
between its disposal burns and writes ``coast-identification.json`` as well.
``--approach-record`` reads the saved approach of a mission, compares the drag uncertainty
with the bound that drives its tubes and writes ``drag-relevance.json`` as well.
The output defaults to ``results/identifiability/<study_id>/``.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, replace
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.common.serialization import digest, file_digest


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
        parser.add_argument("--spacecraft", type=Path, help="Vehicle design JSON")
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
        parser.add_argument(
            "--orbit-margin-m",
            type=float,
            default=30000.0,
            help="Distance by which J2 may move the axis, perigee and apogee",
        )
        parser.add_argument(
            "--mission-record",
            type=Path,
            help="Saved lifecycle_data.json whose coasts are certified; needs --spacecraft",
        )
        parser.add_argument(
            "--approach-record",
            type=Path,
            help="Saved mission_data.json whose tubes are compared with the drag uncertainty",
        )
        parser.add_argument(
            "--disturbance-m-s2",
            type=float,
            default=1e-8,
            help="Bound on any acceleration that the plant leaves out of a coast",
        )
        parser.add_argument("--output-dir", type=Path)
        args = parser.parse_args(argv)
        if args.mission_record is not None and args.spacecraft is None:
            parser.error("--mission-record needs --spacecraft for the drag prior")
        try:
            record = self.record(
                args.config,
                args.study,
                args.ranges_m,
                args.durations_s,
                args.orbit_margin_m,
                args.spacecraft,
            )
            output = args.output_dir or (
                ProjectLayout.current().results_root
                / "identifiability"
                / record["study_id"]
            )
            output.mkdir(parents=True, exist_ok=True)
            text = json.dumps(record, indent=2, allow_nan=False)
            (output / "drag-distinguishability.json").write_text(text + "\n")
            if args.mission_record is not None:
                coasts = self.coasts(
                    args.config,
                    args.study,
                    args.mission_record,
                    record["assembly_coast"]["drag_prior_m2_kg"],
                    args.disturbance_m_s2,
                )
                text = json.dumps(coasts, indent=2, allow_nan=False)
                (output / "coast-identification.json").write_text(text + "\n")
            if args.approach_record is not None:
                relevance = self.relevance(record, args.approach_record)
                text = json.dumps(relevance, indent=2, allow_nan=False)
                (output / "drag-relevance.json").write_text(text + "\n")
        except (OSError, ValueError, TypeError, KeyError) as error:
            parser.error(str(error))
        print(text)
        return 0

    @staticmethod
    def declaration(config_path, study_path):
        """Return the configuration, study record, options and plant of a study.

        Study options are resolved through ``NonlinearStudyOptions``, so omitted defaults
        apply.
        """
        from orbexa.estimation.navigation.records import StudySensorProfile
        from orbexa.mission.profile import (
            NonlinearStudyOptions,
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
        return config, study, options, model

    def coasts(self, config_path, study_path, mission_path, prior, disturbance_m_s2):
        """Return the coast identification record of one saved mission.

        Inputs: the configuration and study paths, the path of ``lifecycle_data.json``, the
        assembly's drag prior (m^2/kg) and the bound on unmodelled acceleration (m/s^2).
        """
        from orbexa.studies.coasts import RecordedCoastIdentification

        _, study, options, model = self.declaration(config_path, study_path)
        mission = json.loads(Path(mission_path).read_text())["result"]
        identification = RecordedCoastIdentification(
            model, options.sensor, prior, disturbance_m_s2
        )
        return {
            "schema": "orbexa.coast_identification.v1",
            "study_id": study["study_id"],
            "config_sha256": file_digest(config_path),
            "study_sha256": file_digest(study_path),
            "mission_sha256": file_digest(mission_path),
        } | identification(mission["deorbit"])

    @staticmethod
    def relevance(record, approach_path):
        """Return the drag relevance record of one saved approach.

        Inputs: the bound record of its study and the path of ``mission_data.json``. The
        arc with the largest drag gap counts.
        """
        from orbexa.studies.relevance import DragRelevance

        approach = json.loads(Path(approach_path).read_text())["result"]
        compare = DragRelevance(
            max(arc["prior_acceleration_gap_m_s2"] for arc in record["arcs"]),
            record["actuator_nuisance"]["bias_m_s2"],
            record["slowest_anomaly_rate_rad_s"],
        )
        return {
            "schema": "orbexa.drag_relevance.v1",
            "study_id": record["study_id"],
            "config_sha256": record["config_sha256"],
            "study_sha256": record["study_sha256"],
            "approach_sha256": file_digest(approach_path),
        } | compare(approach)

    @staticmethod
    def record(
        config_path,
        study_path,
        ranges_m,
        durations_s,
        orbit_margin_m,
        spacecraft_path=None,
    ) -> dict:
        """Return the bound record of one study declaration.

        Inputs: the configuration and study paths, range lower bounds (m), durations
        (s), the orbit margin (m) and the optional vehicle design path. The arc radius
        interval is the configured semi-major axis scaled by the largest prior
        eccentricity and widened by the relative position limit of the study's plant and
        by the orbit margin. The semi-major axis bound is the configured axis plus both.
        Outputs: a JSON-compatible dictionary with the SHA-256 of both input files, the
        arc, and per range the whole-prior horizon (s) and one certificate per duration,
        with equal applied inputs and with a compensating actuator bias that is constant
        for the holds that the study's estimator links. A vehicle design adds the same
        for the assembly with full chaser tanks, whose drag prior is the widest.
        """
        from orbexa.estimation.membership.distinguishability import (
            DragArc,
            DragDistinguishability,
            MeasurementAmbiguity,
            SatelliteNavigationAmbiguity,
            assembly_drag_prior,
        )
        from orbexa.estimation.membership.nuisance import (
            ActuatorNuisance,
            CompensatedDragDistinguishability,
        )
        from orbexa.mission.lifecycle.configuration.design import (
            SpacecraftMissionDesign,
        )
        from orbexa.mission.profile import controller_prior, reference_clock

        config, study, options, model = IdentifiabilityCommand.declaration(
            config_path, study_path
        )
        ambiguity = MeasurementAmbiguity.from_profile(options.sensor)
        bound = DragDistinguishability(model, ambiguity)
        axis = float(config.orbit.semi_major_axis)
        eccentricity = float(
            controller_prior(config, options).feasible_sets["eccentricity"][1]
        )
        limit = float(model.relative_position_limit_m)
        margin = limit + orbit_margin_m
        rate = reference_clock(config, options).interval_bounds(
            (0, options.maximum_updates * config.anom_step)
        )["rate_s_inv"]
        slowest = math.nextafter(float(rate.lower[0]), 0)
        fastest = math.nextafter(float(rate.upper[0]), math.inf)
        inputs = [
            max(abs(bound["lower"]), abs(bound["upper"]))
            for bound in config.mpc.input_bounds
        ]
        linked_holds = (
            options.membership_window_holds
            if options.membership_policy == "linked-affine-window-v1"
            else 1
        )
        actuation = ActuatorNuisance(
            bias_m_s2=options.actuator_bias_m_per_rad2 * slowest**2,
            persistence_s=linked_holds
            * config.anom_step
            / config.tube.feedback_substeps
            / slowest,
            thrust_m_s2=2 * math.hypot(*inputs) * fastest**2,
            frame_rate_rad_s=fastest,
            maximum_range_m=math.sqrt(3) * limit,
        )
        compensated = CompensatedDragDistinguishability(model, ambiguity, actuation)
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
                    "compensated_horizon_s": compensated.horizon_s(arc),
                    "compensated_certificates": [
                        compensated.certificate(arc, duration).as_dict()
                        for duration in durations_s
                    ],
                }
            )
        assembly = None
        if spacecraft_path is not None:
            design = SpacecraftMissionDesign.from_json(Path(spacecraft_path))
            vehicle = design.chaser
            prior = assembly_drag_prior(
                model.sigma_target,
                model.sigma_chaser,
                design.target_mass_kg,
                config.num_chasers * (vehicle.dry_mass_kg + vehicle.fuel_kg),
            )
            coast = DragDistinguishability(
                replace(model, sigma_target=prior, sigma_chaser=prior[0]),
                SatelliteNavigationAmbiguity.from_profile(options.sensor),
            )
            arc = DragArc(radius, axis + margin, limit)
            assembly = {
                "drag_prior_m2_kg": tuple(map(float, prior)),
                "prior_indistinguishable_horizon_s": coast.horizon_s(arc),
                "certificates": [
                    coast.certificate(arc, duration).as_dict()
                    for duration in durations_s
                ],
            }
        return {
            "schema": "orbexa.drag_distinguishability.v2",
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
                "and a False one proves nothing. Each certificate assumes that "
                "both spacecraft keep their osculating perigee, apogee and axis "
                "inside the declared arc bounds."
            ),
            "slowest_anomaly_rate_rad_s": slowest,
            "actuator_nuisance": asdict(actuation),
            "arcs": arcs,
            "assembly_coast": assembly,
        }


identifiability = IdentifiabilityCommand()


def main(argv=None) -> int:
    """Console entry point for ``orbexa-identifiability``."""
    return identifiability(argv)


if __name__ == "__main__":
    raise SystemExit(main())
