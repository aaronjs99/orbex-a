"""nonlinear.py: Static diagnostics from aligned, saved nonlinear mission observations.

Plots are numerical readouts of the retained records. They do not replay a
controller, create contact/lifecycle states, or establish a new certificate.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import itertools
import json
from collections.abc import Mapping
from fractions import Fraction
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from orbexa.common.serialization import file_digest
from orbexa.figures.plots.canvas import artifact_subplots
from orbexa.figures.style import _STYLE, chaser_color


def _get(value, key, default=None):
    """Return ``key`` from a mapping, or the attribute of that name otherwise."""
    return (
        value.get(key, default)
        if isinstance(value, Mapping)
        else getattr(value, key, default)
    )


def _array(value, shape, label):
    """Return ``value`` as a float array of ``shape``.

    Outputs:
        Raises ValueError naming ``label`` if the shape differs or a value is
        not finite.
    """
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.all(np.isfinite(result)):
        raise ValueError(
            label + " must have finite, exactly aligned shape " + str(shape)
        )
    return result


def _box(value, dimension, label):
    """Return the (lower, upper) arrays of a saved interval box of ``dimension``.

    Outputs:
        Raises ValueError naming ``label`` if ``value`` is not a mapping, an
        array is misaligned or not finite, or any lower bound exceeds its upper.
    """
    if not isinstance(value, Mapping):
        raise ValueError(label + " lacks its saved interval box")  # noqa: TRY004 - refused input is a ValueError
    lower, upper = (
        _array(value.get(name), (dimension,), label + " " + name)
        for name in ("lower", "upper")
    )
    if np.any(lower > upper):
        raise ValueError(label + " has reversed bounds")
    return lower, upper


def _number(value):
    """Return ``value`` as a float, parsing strings as exact fractions."""
    return float(Fraction(value)) if isinstance(value, str) else float(value)


def reference_density_coefficient(model):
    """Declared alpha=(rho_reference*radius_reference/2)*sigma mapping."""
    atmosphere = model["atmosphere"]
    rho = atmosphere["rho0_kg_m3"]
    if len(rho) != 2 or Fraction(rho[0]) != Fraction(rho[1]):
        raise ValueError("Physical marginal widths require a point reference density")
    coefficient = _number(rho[0]) * _number(atmosphere["reference_radius_m"]) / 2
    if not np.isfinite(coefficient) or coefficient <= 0:
        raise ValueError(
            "Physical marginal widths require a positive reference density/radius"
        )
    return coefficient


class NonlinearMissionPlots:
    """Export saved navigation, tube, parameter and execution diagnostics.

    ``render()`` returns ``[(path, label), ...]`` and writes an explicit
    alignment/skipped-artifact manifest. An unavailable or misaligned series
    is refused, never truncated, interpolated, or replaced with a zero series.
    """

    def __init__(self, result, output_dir, *, dpi=180, lifecycle=None):
        """Validate the saved result and store the aligned reference nodes and times.

        Inputs:
            result: saved nonlinear mission result, mapping or object.
            output_dir: directory that receives figures and the manifest.
            dpi: integer figure resolution, at least 50.
            lifecycle: optional saved completion lifecycle result.

        Outputs:
            Raises ValueError for an invalid dpi, a model_version or state_frame
            other than the nonlinear reference-orbit record, non-increasing
            anomaly or elapsed times, or no chaser trajectories.
        """
        if not isinstance(dpi, int) or isinstance(dpi, bool) or dpi < 50:
            raise ValueError("dpi must be an integer of at least 50")
        self.result, self.output_dir, self.dpi = result, Path(output_dir), dpi
        self.metadata = _get(result, "metadata", {})
        if self.metadata.get("model_version") != "nonlinear-reference-relative-v1":
            raise ValueError(
                "Nonlinear plots require saved NonlinearMissionRunner data"
            )
        if self.metadata.get("state_frame") != "reference-orbit-frame-v1":
            raise ValueError(
                "Nonlinear plots require explicitly recorded reference-orbit-frame states"
            )
        self.ids = tuple(_get(result, "actual_trajectories", {}))
        self.q = np.asarray(_get(result, "anom_history", []), dtype=float)
        if (
            self.q.ndim != 1
            or not len(self.q)
            or not np.all(np.isfinite(self.q))
            or np.any(np.diff(self.q) <= 0)
        ):
            raise ValueError(
                "Saved reference anomaly nodes must be finite and strictly increasing"
            )
        self.time = _array(
            self.metadata.get("elapsed_time_seconds"),
            self.q.shape,
            "Saved physical times",
        )
        if np.any(np.diff(self.time) <= 0):
            raise ValueError(
                "Saved physical times must increase with reference anomaly"
            )
        if not self.ids:
            raise ValueError("Saved nonlinear data has no declared chaser trajectories")
        self.artifacts, self.skipped_artifacts, self.alignment = [], {}, {}
        self.source, self.lifecycle, self.lifecycle_source = None, lifecycle, None

    @classmethod
    def from_directory(cls, directory, output_dir, **kwargs):
        """Build the plots from a saved run directory or a mission data file.

        Reads approach/mission_data.json, and completion/lifecycle_data.json when
        present and no ``lifecycle`` keyword is given, recording each file's path
        and SHA-256 as the source.

        Inputs:
            directory: run directory, or a path to a saved approach file.
            output_dir: directory that receives figures and the manifest.
            **kwargs: forwarded to the constructor.

        Outputs:
            Raises ValueError if the lifecycle has an unknown schema or names another
            approach file.
        """
        from orbexa.evidence.records.lifecycle import MissionLifecycleStore
        from orbexa.evidence.records.results import MissionResultStore

        directory = Path(directory)
        path = (
            directory / "approach" / "mission_data.json"
            if directory.is_dir()
            else directory
        )
        lifecycle_path = (
            directory / "completion" / "lifecycle_data.json"
            if directory.is_dir()
            else None
        )
        loaded_lifecycle = (
            lifecycle_path is not None
            and lifecycle_path.is_file()
            and "lifecycle" not in kwargs
        )
        approach = MissionResultStore.load(path)
        if loaded_lifecycle:
            kwargs["lifecycle"] = MissionLifecycleStore.load(
                lifecycle_path, path, vars(approach)
            )
        result = cls(approach, output_dir, **kwargs)
        result.source = {
            "path": str(path.resolve()),
            "sha256": file_digest(path),
        }
        if loaded_lifecycle:
            result.lifecycle_source = {
                "path": str(lifecycle_path.resolve()),
                "sha256": file_digest(lifecycle_path),
            }
        return result

    def _save(self, figure, filename, label):
        """Tighten the layout, save the figure into the output directory and clear it.

        Outputs:
            Writes the PNG at ``dpi`` and appends (path, label) to ``artifacts``.
        """
        try:
            figure.tight_layout(rect=(0, 0.035, 1, 1))
            path = self.output_dir / filename
            figure.savefig(path, dpi=self.dpi)
        finally:
            figure.clear()
        self.artifacts.append((path, label))

    def _decorate(self, figure, title):
        """Set the figure title and footnote, marking complete or prefix approaches."""
        complete = bool(
            _get(self.result, "success") and self.metadata.get("mission_complete")
        )
        figure.suptitle(
            title
            + " — "
            + ("approach complete" if complete else "approach not complete"),
            fontsize=13,
        )
        figure.text(
            0.02,
            0.008,
            "From the saved records of a simulated mission.",
            fontsize=7,
            color="#687580",
        )

    @staticmethod
    def _axes(axes, xlabel="Time after the release (s)"):
        """Grid every axes, label the last row and add a legend where one is missing."""
        for axis in np.asarray(axes, dtype=object).flat:
            axis.grid(True, alpha=0.6)
            if axis.get_subplotspec().is_last_row():
                axis.set_xlabel(xlabel)
            if axis.get_legend_handles_labels()[0] and axis.get_legend() is None:
                axis.legend(fontsize=8, ncol=4)

    def _fleet_range(self, axis, values):
        """Plot the largest value of the fleet above the range between all chasers.

        Inputs: ``values`` has one row per chaser and one column per saved node; NaN marks
        a missing value.
        """
        smallest, largest = (f.reduce(values, axis=0) for f in (np.fmin, np.fmax))
        axis.fill_between(
            self.time,
            smallest,
            largest,
            color="#0072B2",
            alpha=0.25,
            linewidth=0,
            label="From the smallest to the largest",
        )
        axis.plot(
            self.time,
            largest,
            color="#0072B2",
            linewidth=1,
            label="Largest of the fleet",
        )

    def render(self):
        """Write every available figure and the plot manifest.

        A figure whose records are missing or misaligned is skipped, with the
        error text kept in ``skipped_artifacts``.

        Outputs:
            Writes up to seven PNG figures and nonlinear-plot-manifest.json into
            ``output_dir``; resets and sets ``artifacts``, ``skipped_artifacts`` and
            ``alignment``; returns the list of (path, label) artifacts.
        """
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.artifacts, self.skipped_artifacts, self.alignment = [], {}, {}
        with plt.rc_context(_STYLE):
            for name, method in (
                ("nonlinear_navigation.png", self._navigation),
                (
                    "nonlinear_navigation_allowance.png",
                    self._navigation_allowance,
                ),
                ("nonlinear_tubes_bandwidth.png", self._tubes),
                ("nonlinear_physical_set_widths.png", self._widths),
                ("nonlinear_execution_timeline.png", self._execution),
                ("nonlinear_command_timing.png", self._command_timing),
                ("nonlinear_finite_contact.png", self._contact),
            ):
                try:
                    method()
                except (ValueError, KeyError, TypeError, IndexError) as error:
                    self.skipped_artifacts[name] = str(error)
        record = {
            "schema": "orbexa.nonlinear-plot-manifest.v1",
            "source": self.source,
            "lifecycle_source": self.lifecycle_source,
            "model": self.metadata.get("model_version"),
            "clock_fingerprint": self.metadata.get("reference_clock_fingerprint"),
            "approach_complete": bool(
                _get(self.result, "success") and self.metadata.get("mission_complete")
            ),
            "recorded_nodes": len(self.q),
            "artifacts": [
                {"path": path.name, "label": label} for path, label in self.artifacts
            ],
            "skipped_artifacts": self.skipped_artifacts,
            "alignment": self.alignment,
            "scope": "Numerical diagnostics from saved matched records; no missing data or completed lifecycle is synthesized",
        }
        (self.output_dir / "nonlinear-plot-manifest.json").write_text(
            json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        return list(self.artifacts)

    def navigation_series(self):
        """Return matched numerical error/bound images in m and m/s."""
        from orbexa.models.dynamics.reference_frame import ReferenceClockFrame

        record = self.metadata["reference_clock"]
        if (
            record.get("model") != "commanded-reference-orbit-clock-v1"
            or record.get("frame") != "reference-orbit-frame-v1"
        ):
            raise ValueError(
                "Unknown saved clock/frame cannot define a physical navigation error"
            )
        fields = (
            "semi_major_axis_m",
            "eccentricity",
            "alpha",
            "mu_m3_s2",
            "phase",
            "epoch_orientation",
            "q_domain",
        )
        clock = ReferenceClockFrame(**{key: record[key] for key in fields})
        actual = {
            key: _array(
                _get(self.result, "actual_trajectories")[key],
                (len(self.q), 6),
                key + " actual states",
            )
            for key in self.ids
        }
        rows, refused = [], []
        seen = set()
        for row in self.metadata.get("navigation_history", []):
            if (
                row.get("clock_fingerprint")
                != self.metadata.get("reference_clock_fingerprint")
                or row.get("frame") != "reference-orbit-frame-v1"
            ):
                raise ValueError(
                    "Navigation record clock/frame differs from the saved physical-state coordinates"
                )
            exact_q = Fraction(row["exact_q"])
            matches = np.flatnonzero(self.q == float(exact_q))
            if len(matches) != 1 or exact_q in seen:
                raise ValueError(
                    "Navigation nodes must match one unique saved truth node, without interpolation"
                )
            seen.add(exact_q)
            index = int(matches[0])
            if row.get("status") != "VALID":
                refused.append(
                    {
                        "exact_q": str(exact_q),
                        "status": row.get("status"),
                        "reason": row.get("reason"),
                    }
                )
                continue
            time_lower, time_upper = _box(
                row["physical_time_box"], 1, "Navigation physical time"
            )
            tolerance = 1e-9 + 1e-10 * abs(self.time[index])
            if (
                not time_lower[0] - tolerance
                <= self.time[index]
                <= time_upper[0] + tolerance
            ):
                raise ValueError(
                    "Navigation physical time box disagrees with its matched saved truth node"
                )
            boxes, points = row["relative_state_boxes"], row["point_relative_by_agent"]
            if set(boxes) != set(self.ids) or set(points) != set(self.ids):
                raise ValueError("Navigation row must name the exact recorded fleet")
            per_agent = {}
            rate = clock.point(exact_q).rate_s_inv
            for key in self.ids:
                lo, hi = _box(boxes[key], 6, key + " navigation")
                point = _array(points[key], (6,), key + " observed point")
                if np.any(point < lo) or np.any(point > hi):
                    raise ValueError(
                        "Observed navigation point lies outside its own saved box"
                    )
                radius = np.maximum(point - lo, hi - point)
                error = actual[key][index] - point
                zp = np.array((-error[1], error[0], 0.0))
                velocity_radius = radius[3:] + np.array((radius[1], radius[0], 0.0))
                ratio = np.divide(
                    np.abs(error), radius, out=np.full(6, np.inf), where=radius > 0
                )
                ratio[(radius == 0) & (error == 0)] = 0
                per_agent[key] = {
                    "position_error_m": float(np.linalg.norm(error[:3])),
                    "position_bound_m": float(np.linalg.norm(radius[:3])),
                    "velocity_error_m_s": float(rate * np.linalg.norm(error[3:] + zp)),
                    "velocity_bound_m_s": float(rate * np.linalg.norm(velocity_radius)),
                    "component_ratio": None
                    if not np.all(np.isfinite(ratio))
                    else float(np.max(ratio)),
                    "zero_width_violation": bool(np.any(~np.isfinite(ratio))),
                }
            rows.append(
                {
                    "index": index,
                    "exact_q": str(exact_q),
                    "time_s": float(self.time[index]),
                    "agents": per_agent,
                }
            )
        if not rows:
            raise ValueError("No VALID navigation row matches retained numerical truth")
        if any(a["index"] >= b["index"] for a, b in itertools.pairwise(rows)):
            raise ValueError(
                "Matched navigation records are not in strictly increasing node order"
            )
        self.alignment["navigation"] = {
            "matched_nodes": len(rows),
            "saved_truth_nodes": len(self.q),
            "refused_statuses": refused,
            "exact_q": [row["exact_q"] for row in rows],
            "velocity_transform": "nu(q)*(error_reference_derivative + Z*error_position); upper image nu*norm(rv+abs(Z)*rp)",
            "semantics": "Bounds are numerical images of saved boxes, not a new outward interval proof",
        }
        return rows

    def _navigation(self):
        """Plot the largest navigation error and bound of the fleet, and their ratio.

        The ratio is formed for every chaser with its own bound. Uses
        ``navigation_series``; nodes without a VALID record are gaps. Saves
        nonlinear_navigation.png.
        """
        rows = self.navigation_series()
        time = self.time
        indices = [row["index"] for row in rows]

        def matched(values):
            """Return a NaN array over nodes with ``values`` at matched nodes."""
            result = np.full(len(self.q), np.nan)
            result[indices] = [np.nan if v is None else v for v in values]
            return result

        figure, axes = artifact_subplots(3, 1, figsize=(10.8, 10), sharex=True)
        self._decorate(figure, "Navigation error and its proved bound")
        for number, key in enumerate(self.ids):
            if any(row["agents"][key]["zero_width_violation"] for row in rows):
                axes[2].text(
                    0.01,
                    0.96 - 0.05 * number,
                    key + ": nonzero error at a zero-width bound",
                    transform=axes[2].transAxes,
                    color="#BA4D53",
                    fontsize=8,
                )

        def fleet(name):
            """Return the values of a quantity, one row per chaser."""
            return np.array(
                [
                    matched([row["agents"][key][name] for row in rows])
                    for key in self.ids
                ],
                dtype=float,
            )

        for axis, name, unit in (
            (axes[0], "position", "m"),
            (axes[1], "velocity", "m_s"),
        ):
            for part, color, label in (
                ("bound", "#D55E00", "Largest proved bound of the fleet"),
                ("error", "#0072B2", "Largest error of the fleet"),
            ):
                axis.plot(
                    time,
                    1000 * np.max(fleet(f"{name}_{part}_{unit}"), axis=0),
                    color=color,
                    linewidth=1,
                    label=label,
                )
        ratios = fleet("component_ratio")
        self._fleet_range(axes[2], ratios)
        axes[0].set_ylabel("Position (mm)")
        axes[1].set_ylabel("Velocity (mm/s)")
        axes[2].set_ylabel("Error, share of its own bound")
        axes[2].axhline(
            1, color="#BA4D53", linestyle="--", linewidth=1, label="Bound reached"
        )
        reached = ratios[np.isfinite(ratios)]
        axes[2].set_ylim(0, max(1.25, 1.05 * reached.max(initial=0)))
        self._axes(axes)
        self._save(
            figure,
            "nonlinear_navigation.png",
            "Largest navigation error and largest proved bound of the fleet, and every error as a share of its own bound.",
        )

    def _navigation_allowance(self):
        """Plot the navigation error that the plans allowed for beside the reached one.

        Reads planning_contexts and navigation_history. Both values belong to the axis
        and chaser with the largest box. Saves nonlinear_navigation_allowance.png.

        Outputs:
            Raises ValueError if no planning context records an allowance.
        """
        planned = {
            Fraction(row["exact_q"]): row
            for row in self.metadata.get("planning_contexts", [])
            if "observation_error_abs" in row
        }
        rows = [
            (planned[Fraction(row["exact_q"])], row["relative_state_boxes"].values())
            for row in self.metadata.get("navigation_history", [])
            if Fraction(row["exact_q"]) in planned
        ]
        if not rows:
            raise ValueError("No planning context records a navigation allowance")
        q = [float(Fraction(plan["exact_q"])) for plan, _ in rows]
        budgets = [row["observation_planning_allowance"] for row, _ in rows]
        allowed = np.array([plan["observation_error_abs"] for plan, _ in rows], float)
        reached = np.array(
            [
                np.max([np.subtract(b["upper"], b["lower"]) / 2 for b in boxes], axis=0)
                for _, boxes in rows
            ]
        )
        series = [(allowed, "Allowed in the plan", "#D55E00", "-")]
        if any("declared" in budget for budget in budgets):
            declared = np.array(
                [
                    budget.get("declared", plan)
                    for budget, plan in zip(budgets, allowed.tolist())
                ]
            )
            series.append((declared, "Allowance of the sensor model", "#687580", "--"))
        series.append((reached, "Reached by navigation", "#0072B2", "-"))
        figure, axes = artifact_subplots(2, 1, figsize=(10.8, 7), sharex=True)
        self._decorate(figure, "Navigation error in the plans and in flight")
        for axis, part, scale, label in (
            (axes[0], slice(3), 1000, "Largest position error (mm)"),
            (axes[1], slice(3, 6), 1, "Largest velocity error (m/rad)"),
        ):
            for values, name, color, style in series:
                axis.plot(
                    q,
                    scale * values[:, part].max(axis=1),
                    color=color,
                    linestyle=style,
                    linewidth=1.2,
                    label=name,
                )
            axis.set_yscale("log")
            axis.set_ylabel(label)
        self._axes(axes, "Reference anomaly (rad)")
        self.alignment["navigation_allowance"] = {
            "plans": len(rows),
            "median_reached_to_allowed": np.median(reached / allowed, axis=0).tolist(),
            "semantics": "Half-width of the widest observation box per axis at the start of an update, over the allowance of its plan",
        }
        self._save(
            figure,
            "nonlinear_navigation_allowance.png",
            "Navigation error that each plan allowed for, beside the error that navigation reached.",
        )

    def _tubes(self):
        """Plot the saved position and sliding tube radii and the bandwidth of the fleet.

        Reads tube_diagnostics omega, phi and bandwidth. Saves
        nonlinear_tubes_bandwidth.png.

        Outputs:
            Raises ValueError if the diagnostics do not name the saved fleet, are
            misaligned or are negative.
        """
        diagnostics = _get(self.result, "tube_diagnostics", {})
        if set(diagnostics) != set(self.ids):
            raise ValueError("Tube diagnostics do not name the exact saved fleet")
        data = {
            key: {
                name: _array(
                    diagnostics[key].get(name), (len(self.q), 3), key + " " + name
                )
                for name in ("omega", "phi", "bandwidth")
            }
            for key in self.ids
        }
        if any(
            np.any(values < 0) for agent in data.values() for values in agent.values()
        ):
            raise ValueError("Saved tube radii and bandwidths must be nonnegative")
        figure, axes = artifact_subplots(3, 1, figsize=(10.8, 9), sharex=True)
        self._decorate(figure, "Radii of the tubes and the bandwidth of the feedback")
        for axis, name in zip(axes, ("omega", "phi", "bandwidth")):
            values = np.array([data[key][name] for key in self.ids])
            self._fleet_range(
                axis,
                values.max(axis=2)
                if name == "bandwidth"
                else np.linalg.norm(values, axis=2),
            )
        for axis, label in zip(
            axes,
            (
                "Position radius ‖Ω‖ (m)",
                "Sliding radius ‖Φ‖ (m/rad)",
                "Bandwidth (1/rad)",
            ),
        ):
            axis.set_ylabel(label)
        self.alignment["tubes"] = {
            "nodes": len(self.q),
            "fleet": list(self.ids),
            "semantics": "Each agent uses exactly its own saved node arrays",
        }
        self._axes(axes)
        self._save(
            figure,
            "nonlinear_tubes_bandwidth.png",
            "Largest position and sliding tube radius of the fleet, and its largest component bandwidth.",
        )

    def _widths(self):
        """Plot the widths of the eccentricity, alpha and beta ranges as shares of the first.

        Reads feasible_set_history and the physical adaptation prior; alpha and
        beta widths are divided by the reference density coefficient. Saves
        nonlinear_physical_set_widths.png.

        Outputs:
            Raises ValueError if the history length differs from the saved nodes or an
            interval is reversed.
        """
        history = _get(self.result, "feasible_set_history", [])
        if len(history) != len(self.q):
            raise ValueError(
                "Feasible-set history must have one record per saved outer node"
            )
        adaptation = self.metadata["physical_adaptation"]
        coefficient = reference_density_coefficient(adaptation["physical_prior"])
        keys = ("eccentricity", "alpha", "beta")
        bands = {
            key: _array(
                [row[key] for row in history], (len(self.q), 2), key + " feasible sets"
            )
            for key in keys
        }
        if any(np.any(value[:, 1] < value[:, 0]) for value in bands.values()):
            raise ValueError("Saved feasible-set interval endpoints are reversed")
        widths = {key: value[:, 1] - value[:, 0] for key, value in bands.items()}
        figure, axes = artifact_subplots(3, 1, figsize=(10.8, 7.5), sharex=True)
        self._decorate(figure, "What the approach learned about the orbit and the drag")
        for axis, key, label, unit in zip(
            axes,
            keys,
            ("Eccentricity", "Drag of the target", "Drag of a chaser"),
            ("", " m²/kg", " m²/kg"),
        ):
            width = widths[key]
            known = width[0] == 0
            share = width if known else 100 * width / width[0]
            axis.step(self.time, share, where="post", color="#0072B2")
            axis.set_ylim(0, 110)
            axis.set_ylabel(label + "\n(% of the first range)")
            first = width[0] if key == "eccentricity" else width[0] / coefficient
            axis.set_title(
                "Known from the start"
                if known
                else f"First range {first:.3g}{unit}, {100 - share[-1]:.3g}% narrower at the end",
                fontsize=9,
                loc="right",
            )
        self.alignment["physical_set_widths"] = {
            "nodes": len(self.q),
            "coefficient_per_sigma": coefficient,
            "semantics": "Controller reference-density marginal intervals mapped with alpha/beta=(rho_reference*radius_reference/2)*sigma; not the volume of retained candidate sets",
        }
        self._axes(axes)
        self._save(
            figure,
            "nonlinear_physical_set_widths.png",
            "Width of the ranges kept for the initial eccentricity and for CdA/m at the reference density, as shares of the first width.",
        )

    def _execution(self):
        """Plot the source of every command and the computing time of every update.

        Reads fleet_hold_records and update_wall_timing. Saves
        nonlinear_execution_timeline.png.

        Outputs:
            Raises ValueError if holds are missing, not contiguous, lack a source
            or width, or update indices do not increase.
        """
        records = self.metadata.get("fleet_hold_records", [])
        if not records:
            raise ValueError("No exact completed hold index/records were retained")
        segments, previous = [], None
        for row in records:
            start, end = Fraction(row["exact_start"]), Fraction(row["exact_end"])
            if end <= start or (previous is not None and start != previous):
                raise ValueError(
                    "Saved completed holds must form a contiguous increasing exact clock prefix"
                )
            source = row.get("command_source", row.get("decision", {}).get("source"))
            if not isinstance(source, str):
                raise ValueError("Saved completed hold has no explicit command source")  # noqa: TRY004 - refused input is a ValueError
            if (
                Fraction(
                    row.get("hold_width", row.get("decision", {}).get("hold_width"))
                )
                != end - start
            ):
                raise ValueError(
                    "Saved completed hold width differs from its exact clock endpoints"
                )
            if segments and segments[-1][2] == source:
                segments[-1] = (segments[-1][0], end, source)
            else:
                segments.append((start, end, source))
            previous = end
        figure, axes = artifact_subplots(
            2, 1, figsize=(11, 6.5), sharex=True, height_ratios=(1, 2.5)
        )
        self._decorate(figure, "Source of the commands and computing time")
        names = {
            "PERFORMANCE": ("New plan", "#0072B2"),
            "FALLBACK_TRACK": ("Stored plan", "#D55E00"),
            "FALLBACK_HOLD": ("End of a stored plan", "#D99B00"),
        }
        first, step = segments[0][0], Fraction(self.metadata["anom_step"])
        sources = tuple(dict.fromkeys(segment[2] for segment in segments))
        for index, source in enumerate(sources):
            values = [
                (float((start - first) / step), float((end - start) / step))
                for start, end, value in segments
                if value == source
            ]
            color = names.get(source, (source, "#687580"))[1]
            axes[0].broken_barh(
                values, (index - 0.35, 0.7), facecolors=color, edgecolors=color
            )
        axes[0].set_yticks(
            range(len(sources)), [names.get(key, (key,))[0] for key in sources]
        )
        axes[0].set_ylim(-0.6, len(sources) - 0.4)
        axes[0].set_axisbelow(True)
        timing = self.metadata.get("update_wall_timing", [])
        full = bool(timing) and all("full_attempt_wall_s" in row for row in timing)
        if timing:
            updates = _array(
                [row["update"] for row in timing],
                (len(timing),),
                "Update timing indices",
            )
            if np.any(np.diff(updates) <= 0):
                raise ValueError(
                    "Saved update wall timings must have unique increasing update indices"
                )
            field = "full_attempt_wall_s" if full else "planning_and_proof_wall_s"
            wall = _array([row[field] for row in timing], (len(timing),), field)
            duration = np.asarray(
                [row.get("physical_outer_duration_s", np.nan) for row in timing],
                dtype=float,
            )
            axes[1].plot(
                updates,
                wall,
                linewidth=1,
                color="#0072B2",
                label="Computing time" if full else "Computing time of plan and proof",
            )
            axes[1].plot(
                updates,
                duration,
                linestyle="--",
                color="#D55E00",
                label="Flight time",
            )
            axes[1].set(xlabel="Update", ylabel="One update (s)")
            axes[1].set_ylim(bottom=0)
            axes[1].legend(fontsize=8)
        else:
            axes[1].text(
                0.5,
                0.5,
                "No computing time was recorded",
                ha="center",
                transform=axes[1].transAxes,
            )
            axes[1].set_axis_off()
        self.alignment["execution"] = {
            "completed_holds": len(records),
            "exact_start": str(segments[0][0]),
            "exact_end": str(segments[-1][1]),
            "update_attempts": len(timing),
            "wall_timing_scope": "full_attempt"
            if full
            else "planner_only"
            if timing
            else "unavailable",
            "full_update_deadline_status_counts": {
                status: sum(
                    row.get("full_update_deadline_status") == status for row in timing
                )
                for status in ("WITHIN", "MISS", "UNKNOWN")
            }
            if full
            else None,
            "semantics": "Actual shared fleet hold sources; timing is offline evidence, not a flight deadline guarantee",
        }
        for axis in axes:
            axis.grid(True, alpha=0.6)
        self._save(
            figure,
            "nonlinear_execution_timeline.png",
            "Source of the commands of every hold, and the computing time of every update beside its flight time.",
        )

    def _command_timing(self):
        """Plot the time of all commands and of all plans that were made ahead.

        Reads update_wall_timing and planning_schedule. Saves
        nonlinear_command_timing.png.

        Outputs:
            Raises ValueError if no update has a recorded command margin, which is the
            case without a declared processing delay.
        """
        timing = [
            row
            for row in self.metadata.get("update_wall_timing", [])
            if row.get("least_command_margin_s") is not None
        ]
        if not timing:
            raise ValueError("No update has a recorded command margin")
        jobs = [
            job
            for job in self.metadata.get("planning_schedule", {}).get("ahead_jobs", [])
            if "wall_s" in job
        ]
        updates = [row["update"] for row in timing]
        computers = [
            (prefix, label, color)
            for prefix, label, color in (
                ("", "Whole fleet in one process", "#0072B2"),
                ("own_computer_", "One computer on each spacecraft", "#D55E00"),
            )
            if all(prefix + "least_command_margin_s" in row for row in timing)
        ]
        figure, axes = artifact_subplots(3, 1, figsize=(11, 9), sharex=True)
        self._decorate(figure, "Computing time of the commands and of the plans")
        for prefix, label, color in computers:
            for axis, field in (
                (axes[0], "feedback_wall_s"),
                (axes[1], "least_command_margin_s"),
            ):
                axis.plot(
                    updates,
                    [row[prefix + field] for row in timing],
                    color=color,
                    linewidth=1.2,
                    label=label,
                )
        axes[0].plot(
            updates,
            [row["physical_outer_duration_s"] for row in timing],
            linestyle="--",
            color="#687580",
            label="Flight time of the update",
        )
        axes[0].set_ylabel("Commands of one update (s)")
        axes[1].axhline(
            0, linestyle="--", color="#687580", label="Late below this line"
        )
        axes[1].set_ylabel("Least time to spare (s)")
        if jobs:
            for flown, face, label in (
                (True, "#0072B2", "Computing time of a plan that was flown"),
                (False, "white", "Computing time of a plan that was not flown"),
            ):
                some = [job for job in jobs if job["entered"] is flown]
                if some:
                    axes[2].plot(
                        [job["update"] for job in some],
                        [job["wall_s"] for job in some],
                        linestyle="none",
                        marker="o",
                        markersize=5,
                        color="#0072B2",
                        markerfacecolor=face,
                        label=label,
                    )
            axes[2].plot(
                [job["update"] for job in jobs],
                [job["available_s"] for job in jobs],
                linestyle="--",
                color="#687580",
                label="Time until the plan starts",
            )
        else:
            axes[2].text(
                0.5,
                0.5,
                "No plan was made ahead",
                ha="center",
                transform=axes[2].transAxes,
            )
        axes[2].set_ylabel("One plan (s)")
        axes[0].set_ylim(bottom=0)
        axes[2].set_ylim(bottom=0)
        axes[2].set_xlabel("Update")
        for axis in axes:
            axis.grid(True, alpha=0.6)
            if axis.get_legend_handles_labels()[0]:
                axis.legend(fontsize=8, ncol=3)
        self.alignment["command_timing"] = {
            "updates": len(timing),
            "late_commands": {
                label: sum(row[prefix + "late_commands"] for row in timing)
                for prefix, label, _ in computers
            },
            "plans_made_ahead": len(jobs),
            "plans_flown": sum(job["entered"] for job in jobs),
            "semantics": "Wall time on the computer that simulated the mission, not on a flight computer. "
            "A plan made ahead counts only the longest part of each rehearsal, as if every chaser had its own computer",
        }
        self._save(
            figure,
            "nonlinear_command_timing.png",
            "Computing time of every command and of every plan made ahead, with the time that was available.",
        )

    def _contact(self):
        """Plot the saved finite-contact trace of the supplied lifecycle.

        Saves nonlinear_finite_contact.png.

        Outputs:
            Raises ValueError if no lifecycle was supplied, it does not bind the
            plotted approach, it has no supported finite-contact trace, or the
            trace is misaligned, reversed in time or has activation outside [0, 1].
        """
        from orbexa.evidence.records.archive import semantic_sha256

        if self.lifecycle is None:
            raise ValueError(
                "No actual completion lifecycle was supplied; contact qualification records are not substituted"
            )
        approach = _get(self.lifecycle, "approach")
        source = self.result if isinstance(self.result, Mapping) else vars(self.result)
        if approach is None or (
            approach is not source
            and semantic_sha256(approach) != semantic_sha256(source)
        ):
            raise ValueError(
                "Completion lifecycle must bind the exact plotted saved approach"
            )
        capture = _get(self.lifecycle, "capture", _get(self.lifecycle, "attachment"))
        contact = _get(capture, "audit", {}).get("finite_contact")
        if (
            not contact
            or contact.get("audit", {}).get("model")
            != "finite_coupled_rigid_body_compliant_adhesive.v1"
        ):
            raise ValueError(
                "This actual lifecycle has no supported finite-contact trace"
            )
        history, audit = contact["history"], contact["audit"]
        count = len(history)
        if count < 2:
            raise ValueError(
                "A finite-contact trace requires at least two recorded physical states"
            )
        times = _array(
            [row["time_s"] for row in history], (count,), "Contact physical times"
        )
        if np.any(np.diff(times) <= 0) or times[0] < self.time[-1] - 1e-8:
            raise ValueError(
                "Contact trace clock is reversed or precedes its actual approach endpoint"
            )
        ledger = _array(
            [row["ledger"] for row in history],
            (count, 19),
            "Contact v1 cumulative ledger",
        )
        kinetic = _array(
            [row["kinetic_energy_j"] for row in history],
            (count,),
            "Contact kinetic energy",
        )
        potential = _array(
            [row["contact_potential_j"] for row in history],
            (count,),
            "Contact elastic potential",
        )
        for row in history:
            if set(row["pads"]) != set(self.ids):
                raise ValueError(
                    "Finite-contact trace must name the exact plotted fleet"
                )
        pads = {
            key: {
                "gap": _array(
                    [row["pads"][key]["gap_m"] for row in history],
                    (count,),
                    key + " gap",
                ),
                "force": _array(
                    [row["pads"][key]["force_eci_n"] for row in history],
                    (count, 3),
                    key + " contact force",
                ),
                "extension": _array(
                    [row["pads"][key]["extension_body_m"] for row in history],
                    (count, 3),
                    key + " extension",
                ),
                "activation": _array(
                    [row["pads"][key]["activation"] for row in history],
                    (count,),
                    key + " bond activation",
                ),
            }
            for key in self.ids
        }
        if any(
            np.any((row["activation"] < -1e-12) | (row["activation"] > 1 + 1e-12))
            for row in pads.values()
        ):
            raise ValueError(
                "Finite-contact activation is outside its declared unit interval"
            )
        elapsed = times - times[0]
        change = kinetic + potential - kinetic[0] - potential[0]
        work = np.sum(ledger[:, 12:16], axis=1) - np.sum(ledger[:, 16:19], axis=1)
        figure, axes = artifact_subplots(4, 2, figsize=(13, 14), sharex=True)
        figure.suptitle(
            "Pads, forces and balances during the contact — "
            + ("latched" if _get(capture, "success") else "not latched"),
            fontsize=14,
        )
        for number, key in enumerate(self.ids):
            row, color = pads[key], chaser_color(number)
            for axis, values in (
                (axes[0, 0], 1000 * row["gap"]),
                (axes[0, 1], np.linalg.norm(row["force"], axis=1)),
                (axes[1, 0], 1000 * np.linalg.norm(row["extension"], axis=1)),
                (axes[1, 1], row["activation"]),
            ):
                axis.plot(
                    elapsed,
                    values,
                    color=color,
                    label=key if axis is axes[0, 0] else None,
                )
        for axis, label in (
            (axes[0, 0], "Gap of the pad (mm)"),
            (axes[0, 1], "Force on the pad (N)"),
            (axes[1, 0], "Extension of the tip (mm)"),
            (axes[1, 1], "Activation of the bond"),
        ):
            axis.set_ylabel(label)
        axes[0, 0].axhline(0, color="#687580", linewidth=0.8, linestyle="--")
        axes[1, 1].set_ylim(-0.02, 1.05)
        axes[2, 0].plot(
            elapsed, change, label="Kinetic and elastic energy", color="#0072B2"
        )
        axes[2, 0].plot(
            elapsed,
            work,
            label="Work and fuel flow less the losses",
            color="#D55E00",
            linestyle="--",
        )
        axes[2, 0].set_ylabel("Energy change (J)")
        axes[2, 1].plot(elapsed, change - work, color="#0072B2")
        axes[2, 1].axhline(0, color="#687580", linewidth=0.8)
        axes[2, 1].set_ylabel("Error of the energy balance (J)")
        for axis, start, label in (
            (axes[3, 0], 0, "Linear impulse (kg m/s)"),
            (axes[3, 1], 6, "Angular impulse (kg m²/s)"),
        ):
            axis.plot(
                elapsed,
                np.linalg.norm(ledger[:, start : start + 3], axis=1),
                label="Forces from outside",
                color="#0072B2",
            )
            axis.plot(
                elapsed,
                np.linalg.norm(ledger[:, start + 3 : start + 6], axis=1),
                label="Fuel that leaves",
                color="#D55E00",
                linestyle="--",
            )
            axis.set_ylabel(label)
        for axis, field in (
            (axes[3, 0], "linear_momentum_balance_residual_kg_m_s"),
            (axes[3, 1], "angular_momentum_balance_residual_kg_m2_s"),
        ):
            axis.set_title(
                f"Error of the balance at the end: {float(audit[field]):.2g}",
                fontsize=9,
                loc="right",
            )
        for axis in (axes[2, 0], *axes[3]):
            axis.legend(fontsize=8)
        self._axes(axes, "Time after the start of the contact phase (s)")
        figure.text(
            0.02,
            0.009,
            "From the saved records of a simulated mission. The axes of the balances follow the center of the target and do not rotate.",
            fontsize=8,
        )
        self.alignment["finite_contact"] = {
            "nodes": count,
            "physical_start_time_s": float(times[0]),
            "physical_end_time_s": float(times[-1]),
            "lifecycle_approach_sha256": semantic_sha256(approach),
            "contact_model": audit["model"],
            "contact_success": bool(contact.get("success")),
            "balance_frame": audit.get("balance_frame"),
            "ledger_semantics": "v1 columns: external P, fuel P, external H, fuel H, external/fuel/positioner/engagement work, compression/friction/bond dissipation",
            "scope": "Actual lifecycle trace only; no standalone contact qualification is imported",
        }
        self._save(
            figure,
            "nonlinear_finite_contact.png",
            "Actual lifecycle finite-contact force, gap, extension, activation and cumulative energy/impulse/flux ledger traces.",
        )
