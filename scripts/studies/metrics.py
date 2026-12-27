"""metrics.py: Study metrics from recorded physical prefixes, sampled histories and refusals.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
from fractions import Fraction

import numpy as np
from orbexa.common.equity import burden_equity


class CompletionProgressEndpoint:
    """End of the admitted physical progress after the approach."""

    def __call__(self, lifecycle, approach_end_time_s):
        """Retain admitted physical progress when a later hybrid stage refuses.

        Inputs:
            lifecycle: lifecycle result with its capture, detumbling and deorbit.
            approach_end_time_s: physical end of the approach (s), or None.
        Outputs:
            End time (s) and name of the last stage that moved. Raises ValueError if a
            stage clock precedes the stage before it or the lock steps are not
            contiguous.
        """
        end_time, end_stage = self._contact(lifecycle, approach_end_time_s)
        if lifecycle.capture.state is not None:
            time_s = float(lifecycle.capture.state.time_s)
            if end_time is not None and time_s < end_time - 1e-9:
                raise ValueError(
                    "Attachment state precedes its retained contact/lock prefix"
                )
            end_time, end_stage = time_s, "attachment"
        for name in ("detumbling", "deorbit"):
            stage = getattr(lifecycle, name)
            if stage is not None:
                time_s = float(stage.final_state.time_s)
                if end_time is not None and time_s < end_time - 1e-9:
                    raise ValueError(
                        "Completion stage clock precedes its admitted physical prefix"
                    )
                end_time, end_stage = time_s, name
        return end_time, end_stage

    def _contact(self, lifecycle, approach_end_time_s):
        """Return the end time (s) and stage name of the approach, contact and lock."""
        contact = lifecycle.capture.audit.get("finite_contact")
        if contact is None:
            return approach_end_time_s, "approach"
        end_time = float(contact["final_target"]["time_s"])
        lock = lifecycle.capture.audit.get("finite_lock", {})
        records = lock.get("step_records", ())
        if not records:
            return end_time, "finite_contact"
        previous = Fraction(0)
        for record in records:
            start, end = map(
                Fraction, (record["exact_start_time_s"], record["exact_end_time_s"])
            )
            if start != previous or end <= start:
                raise ValueError(
                    "Finite-lock progress must be an exact contiguous admitted prefix"
                )
            previous = end
        if lock.get("accepted_steps") != len(records):
            raise ValueError(
                "Finite-lock progress count differs from its admitted prefix"
            )
        return end_time + float(previous), "finite_lock"


class NativeAttemptMetrics:
    """Counts of the recorded optimizer attempts of one arm."""

    def __call__(self, directory):
        """Count every native attempt, including refused and unknown outcomes."""
        native = {"total": 0, "successful": 0, "refused": 0, "unknown": 0}
        calls = set()
        path = directory / "native-attempts.jsonl"
        if path.is_file():
            with path.open(encoding="utf-8") as stream:
                for line in stream:
                    if not line.strip():
                        continue
                    row = json.loads(line)
                    native["total"] += 1
                    native[
                        "successful"
                        if row.get("success") is True
                        else "refused"
                        if row.get("success") is False
                        else "unknown"
                    ] += 1
                    if row.get("controller_call") is not None:
                        calls.add(row["controller_call"])
        native["controller_calls"] = len(calls)
        return native


class ApproachHistoryMetrics:
    """Per-chaser measurements of the sampled histories of one approach."""

    def __init__(self, approach):
        """Hold the approach result and its accounting of acknowledged holds."""
        self.approach = approach
        self.accounting = approach.metadata.get("partial_execution_accounting")

    def set_widths(self):
        """Return the width of the feasible drag set of each chaser over the updates."""
        approach, widths = self.approach, {}
        for key in approach.initial_belief.get("feasible_sets", {}):
            history = [
                float(value[key][1] - value[key][0])
                for value in approach.feasible_set_history
                if key in value
            ]
            first, last = (
                approach.initial_belief["feasible_sets"][key],
                approach.final_belief["feasible_sets"][key],
            )
            widths[key] = {
                "initial": float(first[1] - first[0]),
                "final": float(last[1] - last[0]),
                "history": history,
            }
        return widths

    def tubes(self):
        """Return the largest and the final tube radii of each chaser."""
        tubes = {}
        for key, values in self.approach.tube_diagnostics.items():
            p, w = (self._array(values, name) for name in ("phi", "omega"))
            tubes[key] = {
                "max_position_radius_norm_m": float(np.max(np.linalg.norm(w, axis=1)))
                if w.size
                else None,
                "max_sliding_radius_norm": float(np.max(np.linalg.norm(p, axis=1)))
                if p.size
                else None,
                "final_position_radius_m": None if not w.size else w[-1].tolist(),
                "final_sliding_radius": None if not p.size else p[-1].tolist(),
            }
        return tubes

    def bandwidth(self):
        """Return the range and history (1/rad) of the tube bandwidth of each chaser."""
        bandwidth = {}
        for key, values in self.approach.tube_diagnostics.items():
            a = self._array(values, "bandwidth")
            bandwidth[key] = {
                "minimum_per_rad": None if not a.size else np.min(a, axis=0).tolist(),
                "maximum_per_rad": None if not a.size else np.max(a, axis=0).tolist(),
                "history_per_rad": a.tolist(),
            }
        return bandwidth

    def effort(self):
        """Return the applied squared-input integral and RMS histories per chaser."""
        held_effort = (
            None
            if self.accounting is None
            else self.accounting["applied_input_squared_integral_per_reference_anomaly"]
        )
        effort = {}
        for key, values in self.approach.tube_diagnostics.items():
            outer_effort = float(sum(values.get("applied_control_effort", [])))
            effort[key] = {
                "applied_input_squared_integral_per_reference_anomaly": (
                    outer_effort if held_effort is None else held_effort[key]
                ),
                "complete_outer_applied_input_squared_integral_per_reference_anomaly": outer_effort,
                "applied_control_rms": values.get("applied_control_rms", []),
                "ancillary_control_rms": values.get("ancillary_control_rms", []),
                "semantics": (
                    "Complete-outer history only; acknowledged-hold accounting unavailable"
                    if self.accounting is None
                    else "Every acknowledged completed held input weighted by its exact reference-anomaly width; unconfirmed motion excluded"
                )
                + "; not physical force or measured fuel",
                "rms_scope": "Complete outer updates only",
            }
        return effort

    def tracking(self):
        """Return the largest route errors and the final position error per chaser."""
        routed = np.array(
            [name != "docking" for name in self.approach.sample_phase_history[1:]]
        )
        tracking = {}
        for key, values in self.approach.tube_diagnostics.items():
            if values.get("tracking_error"):
                position, velocity = np.linalg.norm(
                    np.reshape(values["tracking_error"], (-1, 2, 3)), axis=2
                ).T
                tracking[key] = {
                    "max_route_position_error_m": float(position[routed].max()),
                    "max_route_velocity_error_m_per_rad": float(velocity[routed].max()),
                    "final_position_error_m": float(position[-1]),
                }
        return tracking

    def contact_speeds(self):
        """Return the largest proved contact speed (m/s) of each chaser, or None.

        It covers the endpoints of updates that met every condition of the arrival. None
        when no endpoint did.
        """
        admitted = [
            record["contact_speed_admission"]["certificates"]
            for record in self.approach.metadata.get("terminal_bound_records", ())
            if record["admitted"]
        ]
        if not admitted:
            return None
        return {
            key: max(float(row[key]["speed_upper_m_s"]) for row in admitted)
            for key in admitted[0]
        }

    def visibility_gaps(self):
        """Return the times without a view of the target, or None if not declared.

        Outputs: for each chaser, and for the shared target pose under
        ``target_pose``, the number, total and longest duration (s) of its gaps. A gap
        that is still open ends with the last recorded time of the approach.
        """
        metadata = self.approach.metadata
        record = metadata.get("sensor_visibility")
        if record is None:
            return None
        gaps = {
            key: [end - start for start, end in intervals]
            for key, intervals in record["outages"]["closed_s"].items()
        }
        for key, start in record["outages"]["open_since_s"].items():
            end = metadata["elapsed_time_seconds"][-1]
            gaps.setdefault(key, []).append(max(end - start, 0.0))
        return {
            key: {"count": len(row), "total_s": sum(row), "longest_s": max(row)}
            for key, row in gaps.items()
        }

    def blind_flight(self):
        """Return how long the stored plans last without sensors, or None.

        Outputs: the number of rehearsals, the shortest proved time (s) and the
        smallest proved part of a stored plan. None when none was rehearsed.
        """
        rows = self.approach.metadata.get("blind_rehearsals")
        if not rows:
            return None
        return {
            "rehearsals": len(rows),
            "shortest_proved_s": min(row["proved_s"] for row in rows),
            "smallest_proved_share": min(
                row["proved_s"] / row["plan_s"] for row in rows
            ),
        }

    def command_sources(self):
        """Count the recorded fleet holds by the source of their command."""
        from orbexa.evidence.records.archive import HOLD_INDEX_SCHEMA

        sources = {}
        for row in self.approach.metadata.get("fleet_hold_records", []):
            source = (
                row["command_source"]
                if row.get("schema") == HOLD_INDEX_SCHEMA
                else row["decision"]["source"]
            )
            sources[source] = sources.get(source, 0) + 1
        return sources

    @staticmethod
    def _array(values, name):
        """Return one diagnostic history as a float array, empty if it is missing."""
        return np.asarray(values.get(name, []), dtype=float)


class StudyFailures:
    """Every refusal of one arm, each named once."""

    _SAFETY_GATES = (
        "active_target_margins_safe",
        "pairwise_spacing_safe",
        "sampled_tube_containment",
    )

    def __call__(self, approach, completion, error):
        """List the lifecycle failure, failed events, failed gates and the error.

        Inputs:
            approach: approach result.
            completion: completion result, or None.
            error: record of the exception that ended the arm, or None.
        Outputs:
            Failure records in the order of the stages. The approach message counts
            only if no failure event was recorded.
        """
        metadata = approach.metadata
        failure = (
            []
            if completion is None or completion.lifecycle is None
            else [completion.lifecycle.failure]
            if completion.lifecycle.failure
            else []
        )
        events = metadata.get("failure_events", [])
        failure += events
        message = approach.message.removesuffix(
            "nonlinear_approach_not_complete_within_declared_update_budget"
        ).removesuffix("; ")
        if message and not events:
            failure.append({"stage": "approach", "message": message})
        failure += self._failed_gates(metadata)
        if (
            completion is not None
            and not completion.success
            and self.approach_complete(approach)
            and not failure
        ):
            failure.append({"stage": "completion", "message": completion.message})
        if error is not None and error not in failure:
            failure.append(error)
        return failure

    @staticmethod
    def approach_complete(approach):
        """Return True if the approach succeeded and reached its terminal dwell."""
        return bool(approach.success and approach.metadata.get("mission_complete"))

    def _failed_gates(self, metadata):
        """Return a record for each safety gate that the approach reports as False."""
        failed = [
            {"stage": "approach_safety", "gate": name, "passed": False}
            for name in self._SAFETY_GATES
            if metadata.get(name) is False
        ]
        if (
            metadata.get("continuous_execution_certificate", {}).get(
                "all_intervals_certified"
            )
            is False
        ):
            failed.append(
                {
                    "stage": "approach_safety",
                    "gate": "all_intervals_certified",
                    "passed": False,
                }
            )
        return failed


class AttachedFlightMetrics:
    """Main numbers of the stages after the approach, so a reader needs no other file."""

    def __call__(self, completion):
        """Return one record per stage, or None for a stage that did not run.

        Inputs: ``completion`` is the completion result or None.
        Outputs: dictionary with ``lock``, ``detumbling`` and ``disposal``. A number
        that the stage did not reach is None.
        """
        lifecycle = None if completion is None else completion.lifecycle
        capture = getattr(lifecycle, "capture", None)
        detumbling = getattr(lifecycle, "detumbling", None)
        disposal = getattr(lifecycle, "deorbit", None)
        return {
            "lock": None
            if capture is None or "finite_lock" not in capture.audit
            else self._lock(capture.audit),
            "detumbling": None
            if detumbling is None
            else self._stage(detumbling)
            | {
                name: detumbling.audit.get(name)
                for name in ("initial_rate_rad_s", "final_rate_rad_s")
            },
            "disposal": None
            if disposal is None
            else self._stage(disposal) | self._disposal(disposal.audit),
        }

    @staticmethod
    def _lock(audit):
        """Return the time (s) of the lock, the refused times and the largest pad load.

        The load is a proved upper bound, as a fraction of the declared pad capacity.
        """
        lock, pads = audit["finite_lock"], audit["surface_contacts"]
        return {
            "elapsed_s": lock["accepted_elapsed_s"],
            "refused_attempts": lock["refused_attempts"],
            "maximum_capacity_ratio": max(
                (
                    float(
                        max(
                            Fraction(load["peak_moment_nm"])
                            / Fraction(pads[key]["moment_limit_nm"]),
                            Fraction(load["peak_force_n"])
                            / Fraction(
                                min(
                                    pads[key]["tensile_limit_n"],
                                    pads[key]["shear_limit_n"],
                                )
                            ),
                        )
                    )
                    for key, load in lock["pad_transfer_upper"].items()
                ),
                default=None,
            ),
        }

    @staticmethod
    def _stage(stage):
        """Return the outcome, time (s), fuel (kg) and largest pad load of a stage.

        The load is the largest recorded fraction of a declared pad capacity.
        """
        loads = stage.audit.get("attachment_loads") or {}
        return {
            "success": stage.success,
            "message": stage.message,
            "elapsed_s": stage.audit.get("elapsed_s"),
            "fuel_used_kg": stage.audit.get("fuel_used_kg"),
            "maximum_capacity_ratio": loads.get("maximum_capacity_ratio"),
        }

    @staticmethod
    def _disposal(audit):
        """Return the burn and the perigee altitudes at burn cutoff and at the end."""
        ground = audit["final_orbit"]["radius_m"] - audit["final_altitude_m"]
        cutoff = audit.get("burn_cutoff_orbit")
        return {
            name: audit.get(name)
            for name in (
                "available_fuel_kg",
                "commanded_burn_force_n",
                "burn_time_s",
                "integrated_thrust_delta_v_m_s",
                "target_perigee_altitude_m",
                "target_perigee_achieved",
                "final_altitude_m",
            )
        } | {
            "cutoff_perigee_altitude_m": None
            if cutoff is None
            else cutoff["perigee_radius_m"] - ground,
            "final_perigee_altitude_m": audit["final_orbit"]["perigee_radius_m"]
            - ground,
            "whole_set_entry_proved": audit.get("entry_interface_certificate")
            is not None,
        }


class StudyMetricsCollector:
    """Metrics record of one study arm."""

    def __call__(self, approach, completion, runner, directory, error=None):
        """Report recorded physics and refusals without success-only filtering.

        Inputs:
            approach, completion: results of the two stages, or None.
            runner: mission runner, or None when the setup failed.
            directory: output directory of the arm.
            error: record of the exception that ended the arm, or None.
        Outputs:
            JSON-ready metrics record. ``failures`` names each refusal once: the
            recorded failure events, or the approach message when there is none, every
            failed gate and the error. Without an approach record the measurements are
            empty, and the status is SETUP_FAILED if no runner was built and FAILED
            otherwise.
        """
        result = {
            "schema": "orbexa.nonlinear-study-metrics.v1",
            "success": False,
            "native_attempts": native_attempt_metrics(directory),
            "error": error,
            "scope": "Recorded simulated physical prefix and actual failures; no successful-case filtering or flight deadline claim",
        }
        if approach is None:
            return result | self._without_approach(runner, error)
        failure = study_failures(approach, completion, error)
        physical_complete = bool(completion is not None and completion.success)
        result.update(
            success=physical_complete and error is None and not failure,
            status="FAILED"
            if failure
            else "COMPLETED"
            if physical_complete
            else "INCOMPLETE",
            physical_mission_complete=physical_complete,
            approach_complete=study_failures.approach_complete(approach),
            message=approach.message if completion is None else completion.message,
            **self._physical_progress(approach, completion, runner),
            **self._approach_measurements(approach),
            **self._fuel(completion, directory),
            **self._timing(approach.metadata),
            attached_flight=attached_flight_metrics(completion),
            failures=failure,
            completion=None if completion is None else completion.to_dict(),
        )
        return result

    @staticmethod
    def _without_approach(runner, error):
        """Return the empty measurements of an arm that has no approach record."""
        return {
            "status": "SETUP_FAILED" if runner is None else "FAILED",
            "physical_elapsed_s": None,
            "safety": None,
            "tubes": {},
            "bandwidth": {},
            "set_width": {},
            "effort": {},
            "effort_equity": None,
            "tracking": {},
            "contact_speed_bound_m_s": None,
            "visibility_gaps": None,
            "blind_flight": None,
            "fuel_bound": None,
            "fuel_equity": None,
            "command_source_counts": {},
            "deadline_misses": None,
            "attached_flight": None,
            "failures": [error],
        }

    @staticmethod
    def _physical_progress(approach, completion, runner):
        """Return the elapsed physical times (s) and the stage that moved last."""
        metadata = approach.metadata
        elapsed = metadata.get("elapsed_time_seconds", [])
        actual_time = None
        if runner is not None:
            actual_time = float(
                runner.truth_target.physical_time_at(runner.truth_target.current_q)
            )
        start_time = float(elapsed[0]) if elapsed else 0.0
        end_time, end_stage = actual_time, "approach"
        if completion is not None and completion.lifecycle is not None:
            end_time, end_stage = completion_progress_endpoint(
                completion.lifecycle, actual_time
            )
        return {
            "physical_elapsed_s": None if end_time is None else end_time - start_time,
            "approach_physical_elapsed_s": None
            if actual_time is None
            else actual_time - start_time,
            "physical_end_time_s": end_time,
            "physical_end_stage": end_stage,
            "committed_outer_elapsed_s": None
            if not elapsed
            else float(elapsed[-1] - elapsed[0]),
            "physical_end_exact_q": metadata.get("actual_physical_end_exact_q"),
            "updates": len(approach.anom_history) - 1,
        }

    @staticmethod
    def _approach_measurements(approach):
        """Return the safety, tube, effort and tracking measurements of the approach."""
        metadata = approach.metadata
        history = ApproachHistoryMetrics(approach)
        effort = history.effort()
        return {
            "safety": {
                name: metadata.get(name)
                for name in (
                    "active_target_margins_safe",
                    "pairwise_spacing_safe",
                    "sampled_tube_containment",
                    "dense_min_containment_margin",
                    "dense_min_physical_clearance",
                    "dense_min_spacing",
                )
            },
            "continuous_execution": metadata.get("continuous_execution_certificate"),
            "tubes": history.tubes(),
            "bandwidth": history.bandwidth(),
            "partial_execution_accounting": history.accounting,
            "sampled_diagnostics_scope": {
                "exact_end_q": None
                if history.accounting is None
                else history.accounting["complete_outer_end_exact_q"],
                "updates": len(approach.anom_history) - 1,
                "scope": "Safety minima, tube/bandwidth histories and RMS arrays cover complete outer samples only",
            },
            "set_width": history.set_widths(),
            "physical_adaptation": metadata.get("physical_adaptation"),
            "effort": effort,
            "effort_equity": burden_equity(
                [
                    value["applied_input_squared_integral_per_reference_anomaly"]
                    for value in effort.values()
                ]
            )
            | {
                "unit": "(m/rad^2)^2 rad",
                "scope": "Sharing of the per-chaser applied squared-input integral",
            },
            "tracking": history.tracking(),
            "contact_speed_bound_m_s": history.contact_speeds(),
            "visibility_gaps": history.visibility_gaps(),
            "blind_flight": history.blind_flight(),
            "command_source_counts": history.command_sources(),
        }

    @staticmethod
    def _fuel(completion, directory):
        """Return the translation fuel bound, its refusal and its sharing in the fleet."""
        unavailable = directory / "fuel-bound-refused.json"
        bound = (
            None
            if completion is None or completion.translation_budget is None
            else completion.translation_budget.to_dict()
        )
        debits = (bound or {}).get("translation_fuel_debit_kg")
        return {
            "fuel_bound": bound,
            "fuel_bound_unavailable": None
            if not unavailable.is_file()
            else json.loads(unavailable.read_text(encoding="utf-8")),
            "fuel_equity": None
            if not debits
            else burden_equity(list(debits.values()))
            | {
                "unit": "kg",
                "scope": "Sharing of the per-chaser translation fuel debit",
            },
        }

    @staticmethod
    def _timing(metadata):
        """Return the recorded wall times and deadline misses of the updates."""
        return {
            "deadline_misses": metadata.get("observed_deadline_misses"),
            "deadline_unknown_updates": metadata.get(
                "observed_deadline_unknown_updates"
            ),
            "planner_only_deadline_misses": metadata.get(
                "planner_ready_deadline_misses"
            ),
            "deadline_scope": metadata.get("timing_scope"),
            "attempted_updates": metadata.get("attempted_updates"),
            "update_wall_timing": metadata.get("update_wall_timing", []),
        }


completion_progress_endpoint = CompletionProgressEndpoint()
native_attempt_metrics = NativeAttemptMetrics()
study_failures = StudyFailures()
attached_flight_metrics = AttachedFlightMetrics()
collect_study_metrics = StudyMetricsCollector()
