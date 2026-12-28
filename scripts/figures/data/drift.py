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
    """One column per stop of the engines, coloured where two spacecraft may touch."""

    filename = "engines_off.png"
    kinds = ("chaser and target", "two chasers")

    def __init__(self, record, output_dir, *, dpi=180):
        """Read the stops of a record of ``orbexa-passive-safety``.

        Raises ValueError when the record has fewer than two proved stops.
        """
        self.output_dir, self.dpi = Path(output_dir), dpi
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
        width = 0.42 * np.diff(times).min()
        with plt.rc_context(_STYLE):
            figure, axis = artifact_subplots(figsize=(10, 4.6))
            for kind, name in enumerate(self.kinds):
                spans = [
                    (time + (kind - 0.5) * width, start / 60, (end - start) / 60)
                    for time, stop in zip(times, self.stops)
                    for start, end in self.gaps(stop, kind)
                ]
                if spans:
                    x, bottom, height = zip(*spans)
                    axis.bar(
                        x, height, width, bottom, color=chaser_color(kind), label=name
                    )
            axis.set_ylim(0, max(stop["proved_s"] for stop in self.stops) / 60)
            axis.set_xlim(times[0] - 2 * width, times[-1] + 2 * width)
            axis.set_xlabel("Time at which all engines stop (s)")
            axis.set_ylabel("Time after the stop (min)")
            axis.set_title("Times in which contact is not excluded", loc="left")
            axis.grid(axis="y")
            axis.set_axisbelow(True)
            if axis.get_legend_handles_labels()[0]:
                axis.legend(
                    frameon=False, loc="lower right", bbox_to_anchor=(1, 1), ncols=2
                )
            figure.tight_layout()
            figure.savefig(path, dpi=self.dpi)
        return [(path, "Times in which a fleet without thrust is not proved clear")]
