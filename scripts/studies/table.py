"""table.py: One table with the main numbers of several recorded runs.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from statistics import median


class RunTable:
    """Rows of the same quantities for every run, taken from the saved metrics."""

    def __init__(self, runs):
        """Compute one column per run.

        Inputs: ``runs`` are ``RunRecord`` objects; a run without metrics has only its
        case, arm and status.
        """
        self.columns = [self._column(run) for run in runs]

    def rows(self) -> list[list[str]]:
        """Return the label and one text per run; ``-`` marks a missing number.

        A quantity that no run has is left out.
        """
        labels = dict.fromkeys(label for column in self.columns for label in column)
        rows = [
            [label, *(column.get(label, "-") for column in self.columns)]
            for label in labels
        ]
        return [row for row in rows if set(row[1:]) != {"-"}]

    def markdown(self) -> str:
        """Return the table in Markdown, with the first row as its head."""
        head, *body = [f"| {' | '.join(row)} |" for row in self.rows()]
        return "\n".join([head, "|---" * (len(self.columns) + 1) + "|", *body])

    @classmethod
    def _column(cls, run):
        """Return the texts of one run by label."""
        entry, metrics = run.as_dict(), run.metrics()
        column = {
            "Quantity": entry["case"],
            "Study": entry["study_id"] or "-",
            "Arm": f"{entry['adaptation']}, {entry['bandwidth']}",
            "Status": entry["status"],
        }
        if metrics is None:
            return column
        return column | {
            label: "-" if value is None else f"{value:{form}}{unit}"
            for label, (value, form, unit) in cls.numbers(metrics).items()
        }

    @classmethod
    def numbers(cls, metrics) -> dict:
        """Return the value or None, the format and the unit of a run by label.

        Inputs: ``metrics`` is the parsed ``study-metrics.json`` of the run.
        """
        flight = metrics.get("attached_flight") or {}
        return (
            cls._approach(metrics)
            | cls._lock(flight.get("lock") or {})
            | cls._detumbling(flight.get("detumbling") or {})
            | cls._disposal(flight.get("disposal") or {})
            | {
                "Flight time from release to the end": (
                    metrics.get("physical_elapsed_s"),
                    ",.0f",
                    " s",
                )
            }
        )

    @staticmethod
    def _approach(metrics):
        """Return the values, formats and units of the approach by label."""
        updates = metrics.get("update_wall_timing") or []
        windows = [
            update["fallback_window_at_start_s"]
            for update in updates
            if update.get("fallback_window_at_start_s") is not None
        ]
        feedback = [
            update["feedback_wall_s"]
            for update in updates
            if "feedback_wall_s" in update
        ]
        safety = metrics.get("safety") or {}
        radii = [
            tube["max_position_radius_norm_m"]
            for tube in metrics.get("tubes", {}).values()
        ]
        errors = [
            row["final_position_error_m"]
            for row in metrics.get("tracking", {}).values()
        ]
        fuel = (metrics.get("fuel_bound") or {}).get("translation_fuel_debit_kg") or {}
        eccentricity = metrics.get("set_width", {}).get("eccentricity") or {}
        gaps = metrics.get("visibility_gaps")
        speeds = metrics.get("contact_speed_bound_m_s")
        blind = metrics.get("blind_flight") or {}
        bandwidth = [
            value
            for chaser in (metrics.get("bandwidth") or {}).values()
            for node in chaser["history_per_rad"]
            for value in node
        ]
        return {
            "Updates of the approach": (metrics.get("updates"), "d", ""),
            "Flight time of the approach": (
                metrics.get("approach_physical_elapsed_s"),
                ".1f",
                " s",
            ),
            "Updates that flew the stored plan": (
                sum(bool(update.get("used_fallback")) for update in updates),
                "d",
                "",
            ),
            "Shortest stored plan": (min(windows, default=None), ".1f", " s"),
            "Smallest sampled clearance to the target": (
                safety.get("dense_min_physical_clearance"),
                ".3f",
                " m",
            ),
            "Smallest sampled spacing": (safety.get("dense_min_spacing"), ".3f", " m"),
            "Largest position tube radius": (
                max((r for r in radii if r is not None), default=None),
                ".3f",
                " m",
            ),
            "Median tube bandwidth": (
                median(bandwidth) if bandwidth else None,
                ",.0f",
                " /rad",
            ),
            "Largest final position error": (max(errors, default=None), ".4f", " m"),
            "Largest contact speed bound at the arrival": (
                1000 * max(speeds.values()) if speeds else None,
                ".2f",
                " mm/s",
            ),
            "Final width of the eccentricity range": (
                eccentricity.get("final"),
                ".2e",
                "",
            ),
            "Longest time without the target in view": (
                None
                if gaps is None
                else max((gap["longest_s"] for gap in gaps.values()), default=0.0),
                ".1f",
                " s",
            ),
            "Shortest proved flight without sensors": (
                blind.get("shortest_proved_s"),
                ".1f",
                " s",
            ),
            "Largest translation fuel bound": (
                max(fuel.values(), default=None),
                ".3f",
                " kg",
            ),
            "Median time of an update": (
                median(update["full_attempt_wall_s"] for update in updates)
                if updates
                else None,
                ".1f",
                " s",
            ),
            "Median time of estimation, proofs and commands in an update": (
                median(feedback) if feedback else None,
                ".1f",
                " s",
            ),
        } | {
            label + computer: value
            for prefix, computer in (
                ("", ""),
                ("own_computer_", ", with a computer on each spacecraft"),
            )
            for label, value in RunTable._commands(updates, prefix).items()
        }

    @staticmethod
    def _commands(updates, prefix):
        """Return the late commands and the least margin of one schedule by label."""
        margins = [
            update[prefix + "least_command_margin_s"]
            for update in updates
            if update.get(prefix + "least_command_margin_s") is not None
        ]
        return {
            "Commands that were ready too late": (
                sum(update.get(prefix + "late_commands") or 0 for update in updates)
                if margins
                else None,
                "d",
                "",
            ),
            "Least time between a command and its hold": (
                min(margins, default=None),
                ".3f",
                " s",
            ),
        }

    @staticmethod
    def _lock(stage):
        """Return the values, formats and units of the lock by label."""
        return {
            "Lock time": (stage.get("elapsed_s"), ".2f", " s"),
            "Proved pad load in the lock, of its capacity": (
                stage.get("maximum_capacity_ratio"),
                ".2f",
                "",
            ),
        }

    @staticmethod
    def _detumbling(stage):
        """Return the values, formats and units of detumbling by label."""
        return {
            "Detumbling time": (stage.get("elapsed_s"), ".0f", " s"),
            "Largest pad load in detumbling, of its capacity": (
                stage.get("maximum_capacity_ratio"),
                ".2f",
                "",
            ),
        }

    @staticmethod
    def _disposal(stage):
        """Return the values, formats and units of disposal by label."""
        perigee = stage.get("final_perigee_altitude_m")
        return {
            "Burn force": (stage.get("commanded_burn_force_n"), ".1f", " N"),
            "Burn time": (stage.get("burn_time_s"), ",.0f", " s"),
            "Burn velocity change": (
                stage.get("integrated_thrust_delta_v_m_s"),
                ".1f",
                " m/s",
            ),
            "Fuel on board before disposal": (
                stage.get("available_fuel_kg"),
                ".1f",
                " kg",
            ),
            "Fuel used in disposal": (stage.get("fuel_used_kg"), ".1f", " kg"),
            "Perigee altitude at the end": (
                None if perigee is None else perigee / 1000,
                ".2f",
                " km",
            ),
            "Largest pad load in disposal, of its capacity": (
                stage.get("maximum_capacity_ratio"),
                ".2f",
                "",
            ),
        }
