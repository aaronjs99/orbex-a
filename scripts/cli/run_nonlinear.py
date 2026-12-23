"""run_nonlinear.py: Run or resume one explicit arm of a sensed nonlinear 2-by-2 study.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from orbexa.common.layout import ProjectLayout


class RunNonlinearCommand:
    """Parse ``orbexa-run-nonlinear`` arguments and execute the requested arm."""

    inputs = ("config", "spacecraft", "study")
    arm = ("case", "adaptation", "bandwidth")

    def __call__(self, argv=None, defaults=None):
        """Run one new arm, or resume an interrupted one, from the command line.

        Inputs:
            argv: argument list, or None for sys.argv.
            defaults: optional input paths by option name, used by a new arm for each
                input option that is absent.

        Outputs:
            Prepends --proof-deps to sys.path when given, runs the arm and prints its
            result as JSON. Returns 0 when the result succeeded, else 2. Exits through
            parser.error for a missing or conflicting option and on OSError,
            ValueError, TypeError or RuntimeError.
        """
        parser = self._parser()
        args = parser.parse_args(argv)
        given = [
            name
            for name in (*self.inputs, *self.arm, "output_dir", "steps")
            if getattr(args, name) is not None
        ]
        if args.resume is not None:
            if given:
                parser.error(
                    "--resume uses the inputs, arm and cap recorded in the run "
                    "directory; remove " + self._options(given)
                )
        else:
            for name, path in (defaults or {}).items():
                if getattr(args, name) is None:
                    setattr(args, name, path)
            missing = [
                name
                for name in (*self.inputs, *self.arm)
                if getattr(args, name) is None
            ]
            if missing:
                parser.error("a new arm requires " + self._options(missing))
        try:
            if args.proof_deps is not None:
                path = args.proof_deps.expanduser().resolve()
                if not path.is_dir():
                    raise ValueError("Missing explicit proof dependency directory")
                sys.path.insert(0, str(path))
            result = self._execute(args)
        except (OSError, ValueError, TypeError, RuntimeError) as error:
            parser.error(str(error))
        print(json.dumps(result, allow_nan=False), flush=True)
        return 0 if result["success"] else 2

    @staticmethod
    def _options(names):
        """Return option names as they are typed, separated by commas."""
        return ", ".join("--" + name.replace("_", "-") for name in names)

    @staticmethod
    def _execute(args):
        """Resume or start the arm the parsed arguments describe; return its result."""
        from orbexa.studies.api import (
            StudyArmRequest,
            resume_study_arm,
            run_study_arm,
        )

        if args.resume is not None:
            return resume_study_arm(args.resume)
        output = args.output_dir or ProjectLayout.current().run_directory(
            "nonlinear", args.case, f"{args.adaptation}-{args.bandwidth}"
        )
        return run_study_arm(
            StudyArmRequest(
                args.config,
                args.spacecraft,
                args.study,
                args.case,
                args.adaptation,
                args.bandwidth,
                output,
                args.steps,
            )
        )

    @staticmethod
    def _parser():
        """Return the argument parser."""
        parser = argparse.ArgumentParser(
            description="Run one explicit arm of a predeclared sensed nonlinear "
            "2-by-2 study, or resume an interrupted one."
        )
        parser.add_argument("--config", type=Path, help="Scenario YAML")
        parser.add_argument("--spacecraft", type=Path, help="Vehicle design JSON")
        parser.add_argument(
            "--study",
            type=Path,
            help="Prospective study JSON with explicit options and all cases",
        )
        parser.add_argument(
            "--case",
            help="Exact predeclared case_id; no case is selected automatically",
        )
        parser.add_argument("--adaptation", choices=("adaptive", "frozen"))
        parser.add_argument("--bandwidth", choices=("dynamic", "fixed"))
        parser.add_argument(
            "--output-dir",
            type=Path,
            help="New arm directory; defaults to data/nonlinear/<case>/<arm>/<UTC run id>",
        )
        parser.add_argument(
            "--steps",
            type=int,
            help="Positive execution cap; does not shorten the prospective reference domain",
        )
        parser.add_argument(
            "--resume",
            type=Path,
            metavar="RUN_DIR",
            help="Continue the interrupted arm in RUN_DIR from its last snapshot, "
            "with its own frozen source and inputs",
        )
        parser.add_argument(
            "--proof-deps",
            type=Path,
            help="Optional explicit python-flint dependency directory",
        )
        return parser


main = RunNonlinearCommand()


if __name__ == "__main__":
    raise SystemExit(main())
