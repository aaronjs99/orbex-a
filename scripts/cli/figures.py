"""figures.py: command line that renders figures from recorded runs into results/.

``orbexa-figures mission RUN`` renders one run's mission plots and, when states of
the attached assembly were recorded, its lifecycle plots and replay data; with
``--animate`` also the lifecycle GIF and MP4.
``orbexa-figures comparison NAME ARM...`` renders a matched comparison of study
arms; with ``--case`` only of the named cases of the study.
``orbexa-figures cases NAME RUN...`` puts the main numbers of several runs beside their
limits, for example the cases of a sweep.
Outputs default to ``results/missions/...`` and ``results/comparisons/NAME``.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from orbexa.common.layout import ProjectLayout


class FiguresCommand:
    """Parse ``orbexa-figures`` arguments and render the requested figures."""

    def __call__(self, argv=None) -> int:
        """Run the command.

        Inputs: ``argv`` as for ``argparse``; ``None`` reads ``sys.argv``.
        Outputs: prints a JSON summary and returns 0, or exits through
        ``argparse`` with a message when a source is missing or unreadable.
        """
        parser = argparse.ArgumentParser(
            description="Render figures from recorded runs into results/."
        )
        commands = parser.add_subparsers(dest="command", required=True)
        mission = commands.add_parser("mission", help="Render one recorded run")
        mission.add_argument("run", type=Path, help="Run directory under data/")
        mission.add_argument("--output-dir", type=Path)
        mission.add_argument(
            "--animate",
            action="store_true",
            help="Also write the lifecycle GIF and MP4",
        )
        comparison = commands.add_parser(
            "comparison", help="Render a matched comparison of study arms"
        )
        cases = commands.add_parser(
            "cases", help="Put the main numbers of several runs beside their limits"
        )
        for command in (comparison, cases):
            command.add_argument("name", help="Folder name under results/comparisons/")
            command.add_argument("runs", type=Path, nargs="+")
            command.add_argument("--output-dir", type=Path)
        comparison.add_argument(
            "--case",
            action="append",
            dest="selected",
            help="Compare only this case of the study; repeat for more cases",
        )
        args = parser.parse_args(argv)
        layout = ProjectLayout.current()
        try:
            if args.command == "mission":
                output = args.output_dir or layout.results_directory(
                    "missions", args.run
                )
                summary = self.mission(args.run, output, args.animate)
            else:
                output = (
                    args.output_dir or layout.results_root / "comparisons" / args.name
                )
                selected = {}
                if args.command == "comparison":
                    selected["cases"] = args.selected
                summary = getattr(self, args.command)(args.runs, output, **selected)
        except (OSError, ValueError, KeyError) as error:
            parser.error(str(error))
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 0

    @staticmethod
    def mission(run: Path, output: Path, animate: bool = False) -> dict:
        """Render mission plots, and lifecycle plots when assembly states exist.

        A run without a lifecycle, or whose attachment failed, has no assembly
        states; its lifecycle artifacts are reported as skipped. ``animate``
        also writes the lifecycle animation.

        Outputs: a summary with the output folder, written artifacts and the
        artifacts skipped for missing data.
        """
        from orbexa.evidence.records.lifecycle import assembly_history
        from orbexa.figures.plots.nonlinear import NonlinearMissionPlots
        from orbexa.figures.renderers.lifecycle import LifecycleRenderer

        output = Path(output)
        plots = NonlinearMissionPlots.from_directory(run, output / "plots")
        written = [str(path) for path, _label in plots.render()]
        skipped = dict(plots.skipped_artifacts)
        if plots.lifecycle is None or not assembly_history(plots.lifecycle):
            skipped["lifecycle"] = "No recorded assembly states are available"
        else:
            lifecycle = LifecycleRenderer(output / "lifecycle")
            lifecycle.render(plots.lifecycle, animate=animate)
            written.append(str(output / "lifecycle"))
            skipped.update(lifecycle.skipped_artifacts)
        return {"output_dir": str(output), "artifacts": written, "skipped": skipped}

    @staticmethod
    def comparison(arms, output: Path, cases=None) -> dict:
        """Render the matched comparison of the given study arm directories.

        Inputs: ``cases`` names the declared cases to compare; None compares all.
        Outputs: a summary with the output folder and written artifacts.
        """
        from orbexa.figures.data.comparison import MatchedNonlinearComparison

        report = MatchedNonlinearComparison(arms, output, cases=cases)
        written = [str(path) for path, _label in report.render()]
        return {"output_dir": str(output), "artifacts": written}

    @staticmethod
    def cases(runs, output: Path) -> dict:
        """Render the main numbers of the given run directories beside their limits.

        Outputs: a summary with the output folder and written artifacts.
        """
        from orbexa.figures.data.cases import CaseFigure
        from orbexa.studies.catalog import RunRecord

        figure = CaseFigure([RunRecord(run) for run in runs], output)
        written = [str(path) for path, _label in figure.render()]
        return {"output_dir": str(output), "artifacts": written}


main = FiguresCommand()
