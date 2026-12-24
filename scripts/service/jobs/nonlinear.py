"""nonlinear.py: Sensed nonlinear mission composition and committed live projections.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
from dataclasses import asdict, replace

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest
from orbexa.evidence.artifacts import _write_json
from orbexa.evidence.native import NativeSolverLedger
from orbexa.evidence.records.archive import NonlinearProofArchive
from orbexa.evidence.records.results import MissionResultStore
from orbexa.mission.lifecycle.configuration.design import SpacecraftMissionDesign
from orbexa.mission.lifecycle.coordinator import CompleteMissionStore
from orbexa.mission.lifecycle.nonlinear.coordinator import complete_nonlinear_mission
from orbexa.mission.profile import IndependentTruthCase, NonlinearStudyOptions
from orbexa.mission.runner import NonlinearMissionRunner
from orbexa.models.configuration.model import SimulationConfig


class NonlinearMissionJob:
    """One live mission: declaration, approach, completion and published records."""

    def __init__(self, settings, parameters, directory, messages, run_event):
        """Hold the frozen request of one job.

        Inputs:
            settings, parameters: LiveServiceSettings and LiveParameters.
            directory: job directory for every record.
            messages: queue for the events of the live session.
            run_event: pause gate; the mission waits while it is cleared.
        """
        self.settings, self.parameters = settings, parameters
        self.directory, self.messages = directory, messages
        self.run_event = run_event
        self.archive = None

    def run(self):
        """Fly a new sensed mission, keep its proofs and publish the outcome."""
        config, design = self._vehicle()
        options, case, prior = self._declaration()
        self._write_inputs(options, case, prior)
        controller_factory = NativeSolverLedger(self.directory, self.messages)
        with NonlinearProofArchive(
            self.directory / "nonlinear-certificates.jsonl.zst"
        ) as self.archive:
            runner = NonlinearMissionRunner(
                config,
                design,
                case=case,
                options=options,
                progress_sink=self._publish_progress,
                certificate_sink=self.archive.append,
                checkpoint_sink=self._checkpoint,
                controller_factory=controller_factory,
                initial_target_spin_prior=prior,
                streamed_hold_index=True,
                retain_journal=False,
            )
            approach = runner.run(mission="multi", steps=self.settings.maximum_updates)
            source = self.archive.close()
        self._save_approach(approach, source)
        self._publish_result(self._complete(approach, runner, source))

    def _vehicle(self):
        """Load the scenario and the spacecraft design for eight chasers.

        Raises ValueError for a remote solver.
        """
        config = SimulationConfig.load(str(self.settings.config_path))
        if config.solver.remote:
            raise ValueError(
                "The live service requires local GEKKO/IPOPT; remote solvers are not enabled"
            )
        config.num_chasers = 8
        config.__post_init__()
        design = SpacecraftMissionDesign.from_json(self.settings.spacecraft_path)
        config.target.docking_standoff = design.com_standoff_m
        config.target.inertia = np.asarray(
            design.geometry.metadata["mass_properties"]["inertia_kg_m2"]
        )
        return config, design

    def _declaration(self):
        """Return the study options, the truth case and the target spin prior."""
        parameters = self.parameters
        options = replace(
            NonlinearStudyOptions(),
            release_distance_m=parameters.release_distance_m,
            release_pitch_m=parameters.cluster_spacing_m,
            nominal_spin_deg_s=parameters.target_spin_deg_s,
        )
        # These physical realization values are fixed prospectively, independent
        # of the observed controller prior and the success/failure of this run.
        case = IndependentTruthCase(
            "live-prospective-study-v1",
            0.0012,
            0.026,
            0.036,
            parameters.target_spin_deg_s,
            3817,
        )
        prior = IntervalBox.from_center_radius(
            (0.0, 0.0, math.radians(parameters.target_spin_deg_s)),
            (0.002, 0.002, 0.008),
        )
        return options, case, prior

    def _write_inputs(self, options, case, prior):
        """Write the hashes of the inputs and the source and the full declaration."""
        inputs = {
            name: str(getattr(self.settings, name))
            for name in ("config_path", "spacecraft_path")
        }
        _write_json(
            self.directory / "source-inputs.json",
            {
                "paths": inputs,
                "sha256": {name: file_digest(path) for name, path in inputs.items()},
                "runtime_python_sha256": {
                    str(path.relative_to(PACKAGE_ROOT)): file_digest(path)
                    for path in PACKAGE_ROOT.rglob("*.py")
                },
                "parameters": self.parameters.as_dict(),
                "maximum_updates": self.settings.maximum_updates,
                "origin": "fresh_nonlinear_parameters",
                "execution_model": "sensed_nonlinear",
                "nonlinear_study_options": options.as_dict(),
                "independent_truth_case": asdict(case),
                "initial_spin_prior": prior.as_dict(),
                "scope": "Shared declared nonlinear physics/sensor/safety profile; requested study knobs and nonzero observed spin prior; no flight qualification",
            },
        )

    def _publish_progress(self, event):
        """Queue one runner progress event for the live session.

        Writes committed-projection.json when the event holds the whole projection,
        flushes the proof archive and queues a "ready" message for a start event or
        "committed" otherwise. When the pause gate is cleared it queues "paused",
        blocks until the gate is set, then queues "running".
        """
        if "projection" in event:
            _write_json(
                self.directory / "committed-projection.json", event["projection"]
            )
        self.archive.flush()
        self.messages.put(
            event
            | {
                "kind": "ready" if event["kind"] == "start" else "committed",
                "message": "Actual sensed nonlinear mission states",
            }
        )
        if not self.run_event.is_set():
            self.messages.put({"kind": "paused"})
            self.run_event.wait()
            self.messages.put({"kind": "running"})

    def _checkpoint(self, update, runner, outcome):
        """Flush the proof archive and record its progress after an update.

        Clears the executor journal and runtime events and writes
        archive-progress.json. Raises ValueError when the hold count of the archive
        differs from the recorder's.
        """
        archive = self.archive
        archive.flush()
        if archive.holds != len(runner.recorder.hold_records):
            raise ValueError(
                "Durable completed-hold archive does not match the committed mission index"
            )
        # Both owners confirmed these lists are evidence-only. Their
        # full records already have durable archive receipts at this point.
        runner.executor.journal.clear()
        if runner.executor.runtime is not None:
            runner.executor.runtime.events.clear()
        _write_json(
            self.directory / "archive-progress.json",
            {
                "update": update,
                "entries": archive.entries,
                "completed_holds": archive.holds,
                "event_kinds": archive.kinds,
                "retained_executor_holds": len(runner.executor.journal),
                "retained_runtime_events": 0
                if runner.executor.runtime is None
                else len(runner.executor.runtime.events),
                "execution_exact_q": str(runner.truth_target.current_q),
                "proof_scope": "Producer witnesses streamed before motion",
            },
        )

    def _save_approach(self, approach, source):
        """Bind the closed proof archive and the job inputs to the approach and save it.

        The archive receipt is added after recording, so no archive identity depends on
        the result that later names it.
        """
        approach.metadata["proof_archive"] = source.as_dict()
        approach.metadata["live_execution_route"] = "sensed_nonlinear"
        manifest = self.directory / "snapshot-manifest.json"
        approach.metadata["live_source_binding"] = {
            "source_inputs_sha256": file_digest(self.directory / "source-inputs.json"),
            "snapshot_manifest_sha256": file_digest(manifest)
            if manifest.is_file()
            else None,
            "frozen_package": str(PACKAGE_ROOT),
            "scope": "Closed archive receipt and immutable job source/input manifests; recorded after production to avoid self-reference",
        }
        MissionResultStore.save(approach, self.directory / "approach")

    def _complete(self, approach, runner, source):
        """Continue the approach through its later stages, store and return the result."""
        store = CompleteMissionStore(self.directory / "completion")

        def stage_sink(stage, result):
            """Store a completion stage result and queue a "stage" message."""
            store.record(stage, result)
            self.messages.put(
                {"kind": "stage", "message": "Physical completion: " + stage}
            )

        completion = complete_nonlinear_mission(
            approach,
            nonlinear_runner=runner,
            hold_records=source,
            stage_sink=stage_sink,
        )
        # The early incomplete result deliberately performs no post-approach stage;
        # retain its original source in the same result directory nevertheless.
        if not approach.success or not approach.metadata.get("mission_complete", False):
            store.record("approach", approach)
        store.finish(completion)
        return completion

    def _publish_result(self, completion):
        """Write the worker result and queue it with the lifecycle after a capture."""
        payload = {
            "kind": "finished",
            "success": bool(completion.success),
            "message": completion.message,
        }
        if (
            completion.lifecycle is not None
            and completion.lifecycle.capture.state is not None
        ):
            from orbexa.figures.renderers.lifecycle import LifecycleDataset

            payload["lifecycle"] = LifecycleDataset(completion.lifecycle).to_dict()
            _write_json(
                self.directory / "lifecycle-projection.json", payload["lifecycle"]
            )
        _write_json(
            self.directory / "worker-result.json",
            {key: value for key, value in payload.items() if key != "lifecycle"},
        )
        self.messages.put(payload)
