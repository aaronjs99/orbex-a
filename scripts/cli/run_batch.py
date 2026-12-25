"""run_batch.py: command line that runs every arm of a study, across restarts.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
import signal
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.studies.batch import StudyBatch, StudyBatchArm


class RunBatchCommand:
    """Parse ``orbexa-run-batch`` arguments and run the selected arms."""

    arms = (
        "adaptive-dynamic",
        "adaptive-fixed",
        "frozen-dynamic",
        "frozen-fixed",
    )

    def __call__(self, argv=None) -> int:
        """Run the command.

        Inputs: ``argv`` as for ``argparse``; None reads ``sys.argv``.
        Outputs: prints one line per event and the final statuses as JSON. Returns 0
        when every arm has a result, also when a mission failed, 130 when it was
        stopped by Ctrl+C or a termination request, else 2. Exits through
        ``argparse`` for an unreadable study, an unknown case or a job count below one.
        """
        parser = argparse.ArgumentParser(
            description="Run every arm of a declared study, and continue the "
            "interrupted ones when it is started again."
        )
        for name in ("config", "spacecraft", "study"):
            parser.add_argument("--" + name, type=Path, required=True)
        parser.add_argument("--cases", nargs="+", help="Default: every declared case")
        parser.add_argument(
            "--arms", nargs="+", choices=self.arms, default=list(self.arms)
        )
        parser.add_argument(
            "--jobs", type=int, default=1, help="Arms that run at the same time"
        )
        parser.add_argument(
            "--output-dir",
            type=Path,
            help="Defaults to data/nonlinear/<study id>; use the same one to continue",
        )
        args = parser.parse_args(argv)
        try:
            batch = self._batch(args)
        except (OSError, ValueError, KeyError) as error:
            parser.error(str(error))
        # A termination request ends the batch like Ctrl+C, so its arms stop with it.
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        try:
            statuses = batch.run()
        except KeyboardInterrupt:
            print("Stopped. Start the same command again to continue.", flush=True)
            return 130
        print(json.dumps(statuses, indent=2), flush=True)
        open_states = {"INTERRUPTED", "NOT_STARTED", "RUNNING", "UNKNOWN"}
        return 2 if open_states & set(statuses.values()) else 0

    @staticmethod
    def _batch(args) -> StudyBatch:
        """Build the batch the parsed arguments describe."""
        inputs = {
            name: getattr(args, name).expanduser().resolve(strict=True)
            for name in ("config", "spacecraft", "study")
        }
        study = json.loads(inputs["study"].read_text(encoding="utf-8"))
        declared = [case["case_id"] for case in study["cases"]]
        cases = args.cases or declared
        if unknown := sorted(set(cases) - set(declared)):
            raise ValueError("The study declares no case " + ", ".join(unknown))
        root = args.output_dir or (
            ProjectLayout.current().data_root / "nonlinear" / study["study_id"]
        )
        root = root.expanduser().resolve()
        arms = [
            StudyBatchArm(case, *arm.split("-"), root / case / arm)
            for case in dict.fromkeys(cases)
            for arm in dict.fromkeys(args.arms)
        ]
        return StudyBatch(inputs, arms, args.jobs, lambda line: print(line, flush=True))


main = RunBatchCommand()


if __name__ == "__main__":
    raise SystemExit(main())
