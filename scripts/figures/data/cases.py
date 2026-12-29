"""cases.py: Figure that puts the main numbers of several runs beside their limits.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
from orbexa.figures.plots.canvas import artifact_subplots
from orbexa.figures.style import _INK, _MUTED, _STYLE, chaser_color
from orbexa.studies.table import RunTable


@dataclass(frozen=True)
class Panel:
    """One quantity of every run.

    ``label`` is its row in ``RunTable``. With ``others``, further rows, the panel shows the
    largest of all. With ``share_of``, another row, it shows the quotient of the two. It
    shows nothing when the run lacks one of these rows.
    """

    label: str
    title: str
    limit: float | None = None
    limit_name: str = ""
    share_of: str = ""
    others: tuple[str, ...] = ()

    def value(self, numbers):
        """Return the value of one run and its text, or None and an empty text.

        Inputs: ``numbers`` is what ``RunTable.numbers`` returns.
        """
        value, form, _ = numbers[self.label]
        if self.others:
            values = [value, *(numbers[label][0] for label in self.others)]
            value = None if None in values else max(values)
        if self.share_of:
            whole, form = numbers[self.share_of][0], ".2f"
            value = value / whole if value is not None and whole else None
        return value, "" if value is None else f"{value:{form}}"


class CaseFigure:
    """One dot per run and quantity; runs that did not complete have an open dot."""

    filename = "nonlinear_cases.png"

    def __init__(self, runs, output_dir, *, dpi=180):
        """Read the metrics of the runs.

        Inputs: ``runs`` are ``RunRecord`` objects, drawn from top to bottom. Raises
        ValueError for a run without metrics or without a record of its approach.
        """
        self.output_dir = Path(output_dir)
        self.dpi = dpi
        self.names, self.completed, self.numbers, radii = [], [], [], set()
        for run in runs:
            entry, metrics = run.as_dict(), run.metrics()
            if metrics is None:
                raise ValueError(f"The run has no metrics yet: {run.directory}")
            if "continuous_execution" not in metrics:
                raise ValueError(
                    f"The run has no record of its approach ({entry['status']}): "
                    f"{run.directory}"
                )
            self.completed.append(entry["status"] == "COMPLETED")
            self.names.append(
                entry["case"] + ("" if self.completed[-1] else "\n(not completed)")
            )
            self.numbers.append(RunTable.numbers(metrics))
            radii.add(metrics["continuous_execution"]["body_radius_m"])
        if len(radii) != 1:
            raise ValueError("The runs do not share one body radius")
        self.panels = (
            Panel(
                "Smallest sampled clearance to the target",
                "Smallest clearance to the target (m)",
                0.0,
                "contact",
            ),
            Panel(
                "Smallest sampled spacing",
                "Smallest distance of two centers (m)",
                2 * radii.pop(),
                "spheres touch",
            ),
            Panel("Largest position tube radius", "Largest position tube radius (m)"),
            Panel(
                "Largest translation fuel bound",
                "Largest fuel bound of a chaser, approach (kg)",
            ),
            Panel(
                "Proved pad load in the lock, of its capacity",
                "Largest pad load, of its capacity",
                1.0,
                "capacity",
                others=(
                    "Largest pad load in detumbling, of its capacity",
                    "Largest pad load in disposal, of its capacity",
                ),
            ),
            Panel(
                "Fuel used in disposal",
                "Fuel used in disposal, of the fuel on board",
                1.0,
                "all fuel",
                "Fuel on board before disposal",
            ),
        )

    def render(self):
        """Write the figure and return its path and label in a list."""
        self.output_dir.mkdir(parents=True, exist_ok=True)
        path = self.output_dir / self.filename
        with plt.rc_context(_STYLE):
            figure, axes = artifact_subplots(
                2, 3, figsize=(13, 2.4 + 0.62 * len(self.names)), sharey=True
            )
            for axis, panel in zip(axes.flat, self.panels, strict=True):
                self._panel(axis, panel)
            figure.tight_layout(h_pad=2.0, w_pad=2.0)
            figure.savefig(path, dpi=self.dpi)
        return [(path, "Main numbers of the runs beside their limits")]

    def _panel(self, axis, panel):
        """Draw the dots of one quantity from zero, with its limit as a line."""
        entries = [panel.value(numbers) for numbers in self.numbers]
        right = max([v for v, _ in entries if v is not None] + [panel.limit or 0.0])
        axis.set_xlim(-0.03 * right, 1.22 * right)
        axis.set_ylim(len(entries) - 0.4, -0.8)
        axis.set_yticks(range(len(entries)), self.names)
        axis.set_title(panel.title, loc="left")
        axis.grid(axis="x")
        axis.set_axisbelow(True)
        axis.tick_params(length=0)
        if panel.limit is not None:
            axis.axvline(panel.limit, color=_MUTED, linewidth=1.5, linestyle="--")
            self._text(axis, panel.limit_name, panel.limit, -0.55, _MUTED)
        for row, ((value, text), completed) in enumerate(
            zip(entries, self.completed, strict=True)
        ):
            if value is None:
                self._text(axis, "no record", 0, row, _MUTED)
                continue
            axis.plot(
                value,
                row,
                "o",
                markersize=8,
                color=chaser_color(0),
                markerfacecolor=chaser_color(0) if completed else "white",
                markeredgewidth=1.8,
            )
            self._text(axis, text, value, row, _INK)

    @staticmethod
    def _text(axis, text, x, y, color):
        """Write ``text`` to the right of the point (x, y), over any line there."""
        axis.annotate(
            text,
            (x, y),
            xytext=(9, 0),
            textcoords="offset points",
            va="center",
            color=color,
            fontsize=9,
            bbox={"facecolor": "white", "edgecolor": "none", "pad": 1},
        )
