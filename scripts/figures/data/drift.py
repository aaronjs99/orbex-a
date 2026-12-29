"""drift.py: Figure of the times in which a fleet without thrust is not proved clear.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from orbexa.figures.plots.canvas import artifact_subplots
from orbexa.figures.style import _STYLE, chaser_color
from orbexa.proofs.clearance import TARGET


class DriftFigure:
    """One column per stop of the engines, coloured where two spacecraft may touch.

    The part of a drift that has no proof is gray. A second plot shows the largest last
    burn if the record contains such burns.
    """

    filename = "engines_off.png"
    kinds = ("chaser and target", "two chasers")

    def __init__(self, record, output_dir, *, dpi=180):
        """Read the stops of a record of ``orbexa-passive-safety``.

        Raises ValueError when the record has fewer than two proved stops.
        """
        self.output_dir, self.dpi = Path(output_dir), dpi
        self.asked_s = record["asked_s"]
        self.stops = [stop for stop in record["stops"] if "refused" not in stop]
        if len(self.stops) < 2:
            raise ValueError("The record needs at least two proved stops")

    @staticmethod
    def gaps(stop, kind):
        """Return the (start, end) times (s) in which a pair of a kind is not clear.

        Inputs: a stop of the record, and 0 for the pairs with the target or 1 for two
        chasers.
        """
        gaps = []
        for pair in stop["pairs"]:
            if (pair["spacecraft"][0] != TARGET) != bool(kind):
                continue
            edges = [0.0, *np.ravel(pair["clear_windows_s"]), stop["proved_s"]]
            gaps += [(a, b) for a, b in zip(edges[::2], edges[1::2]) if b > a]
        return gaps

    def render(self):
        """Write the figure and return its path and label in a list."""
        self.output_dir.mkdir(parents=True, exist_ok=True)
        path = self.output_dir / self.filename
        times = np.array([stop["time_s"] for stop in self.stops])
        burns = [stop.get("last_burn", {}).get("largest_m_s") for stop in self.stops]
        rows = 1 if all(burn is None for burn in burns) else 2
        width = 0.42 * np.diff(times).min()
        with plt.rc_context(_STYLE):
            figure, axes = artifact_subplots(
                rows,
                figsize=(10, 4.6 + 2.4 * (rows - 1)),
                squeeze=False,
                sharex=True,
                height_ratios=(2, 1)[:rows],
            )
            axes = axes[:, 0]
            self._gaps(axes[0], times, width)
            if rows == 2:
                self._burns(axes[1], times, burns, width)
            axes[0].set_xlim(times[0] - 2 * width, times[-1] + 2 * width)
            axes[-1].set_xlabel("Time at which all engines stop (s)")
            figure.tight_layout()
            figure.savefig(path, dpi=self.dpi)
        return [(path, "Times in which a fleet without thrust is not proved clear")]

    def _gaps(self, axis, times, width):
        """Draw the times (min) in which contact is not excluded without a burn."""
        ends = np.array([stop["proved_s"] for stop in self.stops])
        short = ends < self.asked_s
        if short.any():
            axis.bar(
                times[short],
                (self.asked_s - ends[short]) / 60,
                2 * width,
                ends[short] / 60,
                color="0.8",
                label="no proof",
            )
        spans = {
            kind: [
                (time, start / 60, (end - start) / 60)
                for time, stop in zip(times, self.stops)
                for start, end in self.gaps(stop, kind)
            ]
            for kind in range(len(self.kinds))
        }
        drawn = [kind for kind, found in spans.items() if found]
        for place, kind in enumerate(drawn):
            x, bottom, height = map(np.array, zip(*spans[kind]))
            axis.bar(
                x + (place - (len(drawn) - 1) / 2) * width,
                height,
                width,
                bottom,
                color=chaser_color(kind),
                label=self.kinds[kind],
            )
        axis.set_ylim(0, self.asked_s / 60)
        axis.set_ylabel("Time after the stop (min)")
        axis.set_title("Times in which contact is not excluded", loc="left")
        axis.grid(axis="y")
        axis.set_axisbelow(True)
        if axis.get_legend_handles_labels()[0]:
            axis.legend(
                frameon=False, loc="lower right", bbox_to_anchor=(1, 1), ncols=3
            )

    @staticmethod
    def _burns(axis, times, burns, width):
        """Draw the largest burn (cm/s) of each stop, and a cross where none was found."""
        sizes = np.array([np.nan if burn is None else 100 * burn for burn in burns])
        axis.bar(times, sizes, width, color=chaser_color(2))
        missing = times[np.isnan(sizes)]
        if len(missing):
            axis.plot(
                missing,
                0 * missing,
                "x",
                color="0.4",
                clip_on=False,
                label="none found",
            )
            axis.legend(frameon=False, loc="lower right", bbox_to_anchor=(1, 1))
        axis.set_ylim(bottom=0)
        axis.set_ylabel("Velocity change (cm/s)")
        axis.set_title(
            "Largest last burn after which every pair stays clear once it is clear",
            loc="left",
        )
        axis.grid(axis="y")
        axis.set_axisbelow(True)
