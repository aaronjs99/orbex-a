"""passive_safety.py: command line that proves how long a fleet drifts clear without thrust.

``orbexa-passive-safety RUN`` reads the saved approach and the vehicle design of a recorded
mission. For every chosen update it takes all engines to stop there, and proves from the
navigation box of that moment in which time windows no two spacecraft can touch. It writes
``engines-off.json`` and a figure below ``results/passive-safety/<run name>/`` and prints
one line for each update.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.common.serialization import file_digest


class PassiveSafetyCommand:
    """Parse ``orbexa-passive-safety`` arguments and write the record of the drifts."""

    def __call__(self, argv=None) -> int:
        """Run the command.

        Inputs: ``argv`` as for ``argparse``; None reads ``sys.argv``.
        Outputs: writes the record and its figure and returns 0, or exits through
        ``argparse`` when an input is missing or invalid.
        """
        parser = argparse.ArgumentParser(
            description="Prove how long a recorded fleet stays clear without thrust."
        )
        parser.add_argument("run", type=Path, help="Folder of the recorded mission")
        parser.add_argument(
            "--updates",
            type=int,
            nargs="+",
            help="Updates at whose start all engines stop; default every --every",
        )
        parser.add_argument("--every", type=int, default=20)
        parser.add_argument("--orbits", type=float, default=1.0)
        parser.add_argument(
            "--disturbance-m-s2",
            type=float,
            default=1e-8,
            help="Bound on any acceleration that the plant leaves out",
        )
        parser.add_argument(
            "--last-burn",
            action="store_true",
            help="Also find the smallest burns after which the drift stays clear",
        )
        parser.add_argument(
            "--burn-error",
            type=float,
            default=0.005,
            help="Bound on the error of a last burn as a share of its length",
        )
        parser.add_argument("--output-dir", type=Path)
        args = parser.parse_args(argv)
        output = args.output_dir or (
            ProjectLayout.current().results_root / "passive-safety" / args.run.name
        )
        try:
            record = self.record(args)
            output.mkdir(parents=True, exist_ok=True)
            text = json.dumps(record, indent=2, allow_nan=False)
            (output / "engines-off.json").write_text(text + "\n")
            if sum("refused" not in stop for stop in record["stops"]) > 1:
                from orbexa.figures.data.drift import DriftFigure

                DriftFigure(record, output).render()
        except (OSError, ValueError, TypeError, LookupError) as error:
            parser.error(str(error))
        return 0

    @staticmethod
    def record(args) -> dict:
        """Return the record of all chosen stops and print a line for each of them.

        A stop that cannot be proved is recorded with the reason. Raises IndexError for an
        update that the mission did not reach.
        """
        from orbexa.mission.lifecycle.configuration.design import (
            SpacecraftMissionDesign,
        )
        from orbexa.studies.passive import RecordedPassiveSafety

        approach = args.run / "approach" / "mission_data.json"
        vehicle = args.run / "inputs" / "spacecraft.json"
        design = SpacecraftMissionDesign.from_json(vehicle)
        study = RecordedPassiveSafety(
            json.loads(approach.read_text())["result"]["metadata"],
            design,
            disturbance_m_s2=args.disturbance_m_s2,
            burn_error=args.burn_error,
        )
        updates = args.updates or range(0, len(study.history), args.every)
        stops = []
        for update in updates:
            try:
                stops.append(study(update, args.orbits, last_burn=args.last_burn))
            except ValueError as error:
                stops.append({"update": update, "refused": str(error)})
            print(study.line(stops[-1]), flush=True)
        return {
            "schema": "orbexa.passive_safety.v1",
            "approach_sha256": file_digest(approach),
            "spacecraft_sha256": file_digest(vehicle),
            "disturbance_m_s2": args.disturbance_m_s2,
            "burn_error": args.burn_error if args.last_burn else None,
            "orbit_s": study.period_s,
            "asked_s": args.orbits * study.period_s,
            "stops": stops,
        }


passive_safety = PassiveSafetyCommand()


def main(argv=None) -> int:
    """Console entry point for ``orbexa-passive-safety``."""
    return passive_safety(argv)


if __name__ == "__main__":
    raise SystemExit(main())
