"""results.py: command line that lists, shows and removes recorded runs.

``orbexa-results list`` writes ``results/index.jsonl`` and prints one line per study run
below ``data/``. It leaves out the Studio jobs in ``data/live-jobs/``. ``show`` prints the full entry of one run, with its host, solver
versions and deadline misses. ``table`` prints the main numbers of several runs side by
side. ``clean`` deletes the named runs.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from orbexa.common.layout import ProjectLayout
from orbexa.studies.catalog import RunCatalog, RunRecord
from orbexa.studies.table import RunTable


class ResultsCommand:
    """Parse ``orbexa-results`` arguments and run one catalog action."""

    def __call__(self, argv=None) -> int:
        """Run the command.

        Inputs: ``argv`` as for ``argparse``; None reads ``sys.argv``.
        Outputs: prints to standard output and returns 0, or exits through
        ``argparse`` when a run is missing, damaged or still running.
        """
        layout = ProjectLayout.current()
        parser = argparse.ArgumentParser(
            description="List, show or remove recorded runs."
        )
        actions = parser.add_subparsers(dest="action", required=True)
        listing = actions.add_parser(
            "list", help="Index every study run below the root"
        )
        listing.add_argument(
            "--index", type=Path, default=layout.results_root / "index.jsonl"
        )
        show = actions.add_parser("show", help="Print the entry of one run as JSON")
        show.add_argument("run", type=Path)
        table = actions.add_parser(
            "table", help="Print the main numbers of several runs as Markdown"
        )
        table.add_argument("runs", type=Path, nargs="+")
        clean = actions.add_parser("clean", help="Delete the named runs")
        clean.add_argument("runs", type=Path, nargs="+")
        clean.add_argument(
            "--yes", action="store_true", help="Delete; without it only name the runs"
        )
        for action in (listing, clean):
            action.add_argument("--root", type=Path, default=layout.data_root)
        args = parser.parse_args(argv)
        try:
            getattr(self, "_" + args.action)(args)
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            parser.error(str(error))
        return 0

    @staticmethod
    def _list(args):
        """Write the index and print status, arm, updates, misses and path per run."""
        for entry in RunCatalog(args.root).index(args.index):
            timing = entry["timing"] or {}
            rate = timing.get("deadline_miss_rate")
            print(
                f"{entry['status']:<12} {entry['case']:<10} "
                f"{entry['adaptation']}/{entry['bandwidth']:<8} "
                f"updates {entry['completed_updates'] or 0:>5}  "
                f"misses {'-' if rate is None else format(rate, '.1%'):>6}  "
                f"{entry['directory']}"
            )

    @staticmethod
    def _show(args):
        """Print the catalog entry of one run."""
        print(json.dumps(RunRecord(args.run).as_dict(), indent=2, allow_nan=False))

    @staticmethod
    def _table(args):
        """Print one table with a column per run, in the order of the arguments."""
        print(RunTable([RunRecord(run) for run in args.runs]).markdown())

    @staticmethod
    def _clean(args):
        """Delete the named runs, or only name them without ``--yes``."""
        catalog = RunCatalog(args.root)
        for run in args.runs:
            if args.yes:
                print(f"Deleted {catalog.remove(run)}")
            else:
                print(f"Would delete {RunRecord(run).directory}")


main = ResultsCommand()


if __name__ == "__main__":
    raise SystemExit(main())
