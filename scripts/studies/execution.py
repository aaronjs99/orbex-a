"""execution.py: Execution lifecycle for one already frozen nonlinear study arm.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
import math
import shutil
import time
import traceback
from contextlib import suppress
from datetime import datetime, timezone
from functools import partial
from pathlib import Path

from orbexa.common.host import host_error
from orbexa.common.serialization import file_digest
from orbexa.evidence.computations import ComputationJournal
from orbexa.evidence.snapshots import MissionSnapshotStore
from orbexa.evidence.source import (
    RunDirectoryClaim,
    StudySourceFreezer,
    runtime_environment,
)
from orbexa.studies.metrics import collect_study_metrics
from orbexa.studies.records import StudyTelemetry, write_record
from orbexa.studies.request import (
    STUDY_SCHEMA,
    case_declaration,
    load_declaration,
)


class StudyArmExecution:
    """Own setup, approach, completion, and failure retention for one arm.

    The mission state is saved while the arm runs, so an arm whose process was killed
    can be resumed by another one. Saving takes about ``snapshot_time_share`` of the
    wall time: the state and the time to save it grow with the mission. After the
    capture, a journal keeps the result of every step until the mission is recorded.
    """

    archive_filename = "nonlinear-certificates.jsonl.zst"
    journal_filename = "completion-steps.bin"
    snapshot_time_share = 0.05

    def __init__(
        self,
        *,
        config,
        spacecraft,
        study,
        case,
        adaptation,
        bandwidth,
        output_dir,
        steps,
    ):
        """Store the arm's inputs and initialise run state.

        Inputs:
            config, spacecraft, study: input file paths.
            case, adaptation, bandwidth: selected arm.
            output_dir: study output directory.
            steps: execution cap on updates, or None.
        Outputs:
            Starts the wall-clock timer; archive, runner, approach, completion, source
            and error start as None.
        """
        self.config_path = config
        self.spacecraft_path = spacecraft
        self.study_path = study
        self.case = case
        self.adaptation = adaptation
        self.bandwidth = bandwidth
        self.directory = Path(output_dir)
        self.steps = steps
        self.started = time.perf_counter()
        self._run_started = False
        self._snapshot_due_s = -math.inf
        self.archive = self.runner = None
        self.approach = self.completion = self.source = None
        self.error = None
        self.resumptions = []
        self.snapshots = MissionSnapshotStore(self.directory)
        self.journal = ComputationJournal(self.directory / self.journal_filename)

    def run(self):
        """Prepare, run the approach, complete the mission, and return the summary.

        An exception in any phase is kept as in ``_execute``. Raises RuntimeError if
        called more than once.
        """
        self._start()
        return self._execute()

    def resume(self):
        """Continue this directory's interrupted arm and return the summary.

        The run continues after the update of its last snapshot. Everything the
        interrupted process recorded after that snapshot is dropped and computed
        again. An exception before the mission continues is raised and leaves the
        directory resumable; a later one is kept as in ``run``.
        """
        self._start()
        if not self.claim.exclusive:
            raise RuntimeError(
                f"The filesystem of {self.directory} cannot lock files, so another "
                "process may still write the run. Copy the directory to a local disk "
                "and resume it there"
            )
        # The other process may have finished before this one claimed the directory.
        StudySourceFreezer.require_unfinished(self.directory)
        record = self.snapshots.latest()
        if record is None:
            raise ValueError(f"No complete mission snapshot in {self.directory}")
        self._prepare()
        self._restore(record)
        return self._execute()

    def _start(self):
        """Claim the run directory for this process.

        Raises RuntimeError on a second call or if another process holds the claim.
        """
        if self._run_started:
            raise RuntimeError("Run each study arm in a separate process")
        self._run_started = True
        self.claim = RunDirectoryClaim(self.directory)

    def _execute(self):
        """Run every stage that is still open and return the summary.

        An exception is kept by ``_retain_failure`` and reported in the summary,
        unless ``_stop_if_resumable`` ends the process.
        """
        try:
            if self.runner is None:
                self._prepare()
            self._run_approach()
            self._complete()
        except Exception as exception:  # noqa: BLE001 - the arm records every failure
            self._stop_if_resumable(exception)
            self._retain_failure(exception)
        return self._finalize()

    def _stop_if_resumable(self, exception):
        """Raise RuntimeError if the computer failed and the arm can be resumed.

        A full disk or missing memory says nothing about the mission. Without a
        published result the arm can continue from its last snapshot. Must be called
        while handling the exception.
        """
        cause = host_error(exception)
        if cause is None or self.snapshots.latest() is None:
            return
        with suppress(OSError):
            self._write_traceback()
        raise RuntimeError(
            f"{type(cause).__name__}: {cause}. The arm stopped without a result and "
            f"can be resumed from {self.directory}"
        ) from exception

    def _write_traceback(self):
        """Write the exception being handled to ``execution-error.txt``."""
        (self.directory / "execution-error.txt").write_text(
            traceback.format_exc(), encoding="utf-8"
        )

    def _prepare(self):
        """Load the declaration, config and design and validate them before any motion.

        Sets the options, selected case, config, design, spin prior, update cap,
        telemetry and native controller. Raises ValueError for remote solver use, a
        non-composite target, an invalid spin prior, a cap above the declared update
        limit, or an unselected case.
        """
        # Load the complete execution dependency set before any physical motion.
        # Later stage-local imports make each stage's dependencies explicit and
        # resolve from this same, already loaded frozen package.
        import numpy as np
        from orbexa.common.intervals import IntervalBox
        from orbexa.estimation.navigation.records import StudySensorProfile
        from orbexa.evidence.native import NativeSolverLedger
        from orbexa.mission.lifecycle.configuration.design import (
            SpacecraftMissionDesign,
        )
        from orbexa.mission.profile import (
            IndependentTruthCase,
            NonlinearStudyOptions,
        )
        from orbexa.models.configuration.model import SimulationConfig

        self.declaration = load_declaration(self.study_path, self.case)
        options_record, _ = case_declaration(self.declaration, self.case)
        options_record.pop("scope", None)
        if "sensor" in options_record:
            sensor = dict(options_record["sensor"])
            sensor.pop("scope", None)
            options_record["sensor"] = StudySensorProfile(**sensor)
        self.options = NonlinearStudyOptions(**options_record)
        cases = [
            IndependentTruthCase(
                **case_declaration(self.declaration, row["case_id"])[1]
            )
            for row in self.declaration["cases"]
        ]
        self.selected_case = next(
            value for value in cases if value.case_id == self.case
        )
        self.config = SimulationConfig.load(self.config_path)
        self.design = SpacecraftMissionDesign.from_json(Path(self.spacecraft_path))
        if self.config.solver.remote:
            raise ValueError("Study execution requires local GEKKO/IPOPT")
        self.config.__post_init__()
        if self.config.target.shape != "composite_spacecraft":
            raise ValueError(
                "Nonlinear composite study requires target.shape=composite_spacecraft"
            )
        self.design.validate_fleet(
            self.config, fallback_fuel_reserve_kg=self.options.fallback_fuel_reserve_kg
        )
        self.config.target.docking_standoff = self.design.com_standoff_m
        self.config.target.inertia = np.asarray(
            self.design.geometry.metadata["mass_properties"]["inertia_kg_m2"]
        )
        prior_record = self.declaration.get("initial_target_spin_prior")
        if prior_record is None:
            center, radius = self.options.nominal_spin_vector, (0.002, 0.002, 0.008)
        else:
            if set(prior_record) != {"center_rad_s", "radius_rad_s"}:
                raise ValueError(
                    "Initial target spin prior needs center_rad_s and radius_rad_s"
                )
            center, radius = prior_record["center_rad_s"], prior_record["radius_rad_s"]
        self.prior = IntervalBox.from_center_radius(center, radius)
        self.cap = self.options.maximum_updates if self.steps is None else self.steps
        if self.cap > self.options.maximum_updates:
            raise ValueError(
                "Execution cap exceeds the prospectively declared profile update limit"
            )
        self.telemetry = StudyTelemetry(self.directory, self.started)
        self.controller = NativeSolverLedger(self.directory, self.telemetry)

    def _restore(self, record):
        """Return every file and object of the arm to its last snapshot.

        Inputs:
            record: snapshot record written by ``_save_snapshot``.
        Outputs:
            Rewrites the proof archive up to the recorded entry, truncates the
            progress and native transcripts, deletes the later stage and error
            records, sets ``archive`` and ``runner`` and adds one entry to
            ``resumptions.json``. A damaged archive or snapshot is refused before
            anything is deleted. It can be repeated after an interruption.
        """
        from orbexa.evidence.records.archive import NonlinearProofArchive

        self.archive = NonlinearProofArchive.continue_from(
            self.directory / self.archive_filename, record["archive"]
        )
        self.runner = self.snapshots.load(record, owners=self._owners())
        self.telemetry.rewind(record["telemetry"])
        self.started = self.telemetry.started
        self.controller.rewind(record["native"])
        for name in ("approach", "completion"):
            shutil.rmtree(self.directory / name, ignore_errors=True)
        for name in (
            "execution-error.txt",
            "fuel-bound-refused.json",
            "study-metrics.json",
        ):
            (self.directory / name).unlink(missing_ok=True)
        self.archive.discard_interrupted()
        path = self.directory / "resumptions.json"
        if path.is_file():
            self.resumptions = json.loads(path.read_text(encoding="utf-8"))
        self.resumptions.append(
            {
                "resumed_at_utc": datetime.now(timezone.utc).isoformat(),
                "next_update": record["next_update"],
                "state_sha256": record["state_sha256"],
                "runtime_environment": runtime_environment(),
            }
        )
        write_record(path, self.resumptions)

    def _owners(self):
        """Name the objects of this process that a snapshot refers to by name only."""
        return {
            "archive": self.archive,
            "telemetry": self.telemetry,
            "native": self.controller,
            "execution": self,
        }

    def _save_snapshot(self, runner):
        """Save the mission state when a snapshot is due after a committed update.

        A snapshot is due after the first update of this process, after the last one,
        and whenever the save keeps within ``snapshot_time_share`` of the wall time. A
        failed save is reported in ``progress.jsonl`` and does not stop the mission.
        """
        loop = runner.loop
        last = loop.completed or not loop.valid or loop.next_update == self.cap
        started = time.perf_counter()
        if started < self._snapshot_due_s and not last:
            return
        try:
            self.snapshots.save(
                runner,
                {
                    "next_update": loop.next_update,
                    "exact_q": str(runner.truth_target.current_q),
                    "archive": self.archive.position(),
                    "telemetry": self.telemetry.position(),
                    "native": self.controller.position(),
                },
                owners=self._owners(),
            )
        except Exception as error:  # noqa: BLE001 - the mission continues without this snapshot
            self.telemetry.put(
                {
                    "kind": "snapshot_failed",
                    "next_update": loop.next_update,
                    "error": f"{type(error).__name__}: {error}",
                }
            )
        ended = time.perf_counter()
        self._snapshot_due_s = ended + (ended - started) * (
            1 / self.snapshot_time_share - 1
        )

    def _run_approach(self):
        """Run or continue the approach with its proof archive and save its result.

        A new arm writes ``study-manifest.json`` first. Streams certificates to
        ``nonlinear-certificates.jsonl.zst``, closes the archive, adds the archive and
        source-binding records to the result metadata, and saves it under
        ``approach``.
        """
        from orbexa.evidence.records.archive import NonlinearProofArchive
        from orbexa.mission.runner import NonlinearMissionRunner

        if self.archive is None:
            self.archive = NonlinearProofArchive(self.directory / self.archive_filename)
        with self.archive:
            if self.runner is None:
                self.runner = NonlinearMissionRunner(
                    self.config,
                    self.design,
                    case=self.selected_case,
                    options=self.options,
                    adaptation_mode=self.adaptation,
                    bandwidth_mode=self.bandwidth,
                    certificate_sink=self.archive.append,
                    checkpoint_sink=partial(self.telemetry.checkpoint, self.archive),
                    snapshot_sink=self._save_snapshot,
                    controller_factory=self.controller,
                    initial_target_spin_prior=self.prior,
                    streamed_hold_index=True,
                    retain_journal=False,
                )
                self._write_manifest()
            self.approach = self.runner.run(mission="multi", steps=self.cap)
            self.source = self.archive.close()
        self.approach.metadata["proof_archive"] = self.source.as_dict()
        self.approach.metadata["study_source_binding"] = {
            "source_manifest_sha256": file_digest(
                self.directory / "source-manifest.json"
            ),
            "study_manifest_sha256": file_digest(
                self.directory / "study-manifest.json"
            ),
            "study_id": self.declaration["study_id"],
            "selected_case": self.case,
            "adaptation": self.adaptation,
            "bandwidth": self.bandwidth,
        }
        self._save_approach()

    def _save_approach(self):
        """Save the approach result, with any resumptions, under ``approach``."""
        from orbexa.evidence.records.results import MissionResultStore

        if self.resumptions:
            self.approach.metadata["resumptions"] = self.resumptions
        MissionResultStore.save(self.approach, self.directory / "approach")

    def _write_manifest(self):
        """Write ``study-manifest.json`` with the selected arm and resolved settings."""
        write_record(
            self.directory / "study-manifest.json",
            {
                "schema": STUDY_SCHEMA,
                "study_id": self.declaration["study_id"],
                "cases": self.declaration["cases"],
                "selected_case": self.case,
                "selected_arm": {
                    "adaptation": self.adaptation,
                    "bandwidth": self.bandwidth,
                },
                "factorial_axes": {
                    "adaptation": ("adaptive", "frozen"),
                    "bandwidth": ("dynamic", "fixed"),
                },
                "resolved_options": self.runner.options.as_dict(),
                "design": self.design.as_dict(),
                "fleet_count": self.config.num_chasers,
                "initial_belief": self.runner.adaptation.belief.as_metadata(),
                "initial_target_spin_prior": self.prior.as_dict(),
                "model_bounds": self.runner.model.as_dict(),
                "point_truth": self.runner.truth_model.as_dict(),
                "reference_clock": self.runner.clock.as_dict(),
                "source_manifest_sha256": file_digest(
                    self.directory / "source-manifest.json"
                ),
                "execution_cap_updates": self.cap,
                "scope": "Prospective declaration before any actual motion; one selected arm, no winner selection",
            },
        )

    def _complete(self):
        """Complete the mission accounting and record its stages under ``completion``.

        Runs ``complete_nonlinear_mission``. If no translation budget results and
        more than one anomaly sample exists, attempts a whole-prefix budget; on
        ValueError, RuntimeError, ArithmeticError or ImportError it writes
        ``fuel-bound-refused.json`` with status UNAVAILABLE. Records the approach in the
        store when it was unsuccessful or incomplete, then finishes the store.
        """
        from dataclasses import replace

        from orbexa.mission.approach.physical.attitude import ChaserAttitudeTracker
        from orbexa.mission.lifecycle.accounting import (
            NonlinearTranslationAccountant,
        )
        from orbexa.mission.lifecycle.coordinator import (
            CompleteMissionOptions,
            CompleteMissionStore,
        )
        from orbexa.mission.lifecycle.nonlinear.coordinator import (
            complete_nonlinear_mission,
        )

        self.store = CompleteMissionStore(self.directory / "completion")
        self.completion = complete_nonlinear_mission(
            self.approach,
            nonlinear_runner=self.runner,
            hold_records=self.source,
            stage_sink=partial(self.telemetry.stage_completed, self.store),
            compute=self.journal,
        )
        if (
            self.completion.translation_budget is None
            and len(self.approach.anom_history) > 1
        ):
            try:
                accountant = NonlinearTranslationAccountant(
                    self.approach,
                    model=self.runner.truth_model,
                    clock=self.runner.clock,
                    hold_records=self.source,
                    expected_actuator_id=self.runner.executor.actuator.fingerprint,
                    expected_sensor_id=self.runner.options.sensor.fingerprint,
                )
                bound = max(
                    abs(float(value))
                    for row in self.runner.config.mpc.input_bounds
                    for value in row.values()
                )
                budget = accountant.translation_budget(
                    self.approach,
                    options=CompleteMissionOptions(
                        bound,
                        translation_force_n=self.design.translation_force_n,
                        specific_impulse_s=self.design.specific_impulse_s,
                        target_mass_kg=self.design.target_mass_kg,
                    ),
                    attitude_tracker=ChaserAttitudeTracker(
                        default_chaser=self.design.chaser
                    ),
                )
                self.completion = replace(self.completion, translation_budget=budget)
                self.store.record("translation_budget", budget)
            except (ValueError, RuntimeError, ArithmeticError, ImportError) as refused:
                write_record(
                    self.directory / "fuel-bound-refused.json",
                    {
                        "status": "UNAVAILABLE",
                        "reason": str(refused),
                        "scope": "No zero consumption or successful whole-prefix accounting inferred",
                    },
                )
        if not self.approach.success or not self.approach.metadata.get(
            "mission_complete"
        ):
            self.store.record("approach", self.approach)
        self.store.finish(self.completion)
        self.journal.discard()

    def _retain_failure(self, exception):
        """Keep a failure: write the traceback and save the approach prefix if possible.

        Writes ``execution-error.txt`` and sets ``self.error``. If the runner exists
        but no approach result does, builds an invalid, incomplete result with failure
        and timing metadata and saves it under ``approach``; a failure while doing so is
        stored as ``prefix_recording_error``. A ValueError or ArithmeticError is a
        refused check, which can concern the bounds behind the hold certificates, so
        the prefix is then not reported as certified. Must be called while handling
        the exception.
        """
        self.error = {"type": type(exception).__name__, "message": str(exception)}
        self._write_traceback()
        if self.runner is not None and self.approach is None:
            try:
                self.runner._finish_attempt_timing("UNEXPECTED_EXECUTION_FAILURE")
                if isinstance(exception, (ValueError, ArithmeticError)):
                    self.runner.recorder.all_certified = False
                self.approach = self.runner.recorder.result(
                    valid=False,
                    completed=False,
                    messages=["Uncompleted execution: " + str(exception)],
                    adaptation=self.runner.adaptation,
                )
                self.approach.metadata["failure_events"] = list(
                    self.runner.failure_events
                ) + [self.error]
                self.approach.metadata["actual_physical_end_exact_q"] = str(
                    self.runner.truth_target.current_q
                )
                timing = self.runner.update_wall_timing
                self.approach.metadata.update(
                    update_wall_timing=timing,
                    observed_deadline_misses=sum(
                        value["deadline_miss_full_update"] for value in timing
                    ),
                    observed_deadline_unknown_updates=sum(
                        value["full_update_deadline_status"] == "UNKNOWN"
                        for value in timing
                    ),
                    planner_ready_deadline_misses=sum(
                        value["ready_within_physical_outer_period"] is False
                        for value in timing
                    ),
                    attempted_updates=len(timing),
                    timing_scope="Offline attempted updates including refused/exceptional tails; no flight deadline claim",
                )
                self._save_approach()
            except Exception as recording_error:  # noqa: BLE001 - the first failure stays the result
                self.error["prefix_recording_error"] = str(recording_error)

    def _finalize(self):
        """Write study metrics and the run result, and return the run summary.

        Writes ``study-metrics.json`` (a METRICS_REFUSED record when collection fails)
        and ``run-result.json`` in the output directory. The message of the summary is
        the error record of the run, or the message of the metrics without an error.
        Raises RuntimeError instead when ``_stop_if_resumable`` ends the process.
        """
        try:
            metrics = collect_study_metrics(
                self.approach, self.completion, self.runner, self.directory, self.error
            )
        except Exception as metrics_error:  # noqa: BLE001 - the arm records every failure
            self._stop_if_resumable(metrics_error)
            metrics = {
                "schema": "orbexa.nonlinear-study-metrics.v1",
                "success": False,
                "status": "METRICS_REFUSED",
                "message": str(metrics_error),
                "error": self.error,
                "metrics_error": {
                    "type": type(metrics_error).__name__,
                    "message": str(metrics_error),
                },
                "scope": "Source artifacts retained; unavailable metrics are not zero or success",
            }
        metrics["wall_time_s"] = time.perf_counter() - self.started
        write_record(self.directory / "study-metrics.json", metrics)
        summary = {
            "success": bool(metrics.get("success")),
            "status": metrics.get("status"),
            "message": metrics.get("message") if self.error is None else self.error,
            "case": self.case,
            "adaptation": self.adaptation,
            "bandwidth": self.bandwidth,
            "output_dir": str(self.directory),
            "metrics": "study-metrics.json",
            "source_manifest": "source-manifest.json",
            "study_manifest": "study-manifest.json"
            if (self.directory / "study-manifest.json").is_file()
            else None,
        }
        write_record(self.directory / "run-result.json", summary)
        return summary
