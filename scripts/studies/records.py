"""records.py: Atomic study records and acknowledged execution progress.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
import os
import threading
import time
from dataclasses import asdict, is_dataclass
from fractions import Fraction
from pathlib import Path

from orbexa.evidence.artifacts import durable_size


def write_record(path, value):
    """Publish finite JSON only after its complete temporary record is written."""

    def convert(item):
        """Convert dataclasses, paths, fractions and NumPy values for JSON output.

        Raises TypeError for any other unsupported type.
        """
        if is_dataclass(item):
            return asdict(item)
        if isinstance(item, (Path, Fraction)):
            return str(item)
        if callable(getattr(item, "tolist", None)):
            return item.tolist()
        if callable(getattr(item, "item", None)):
            return item.item()
        raise TypeError("Unsupported result value: " + type(item).__name__)

    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(
            value, stream, default=convert, allow_nan=False, separators=(",", ":")
        )
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    replace_deadline = time.monotonic() + 2.0
    while True:
        try:
            temporary.replace(path)
            break
        except OSError as error:
            if getattr(error, "winerror", None) not in (5, 32, 33):
                raise
            remaining = replace_deadline - time.monotonic()
            if remaining <= 0.0:
                raise
            time.sleep(min(0.02, remaining))
            if time.monotonic() >= replace_deadline:
                raise


class StudyTelemetry:
    """Append small events and publish progress after archive acknowledgment."""

    def __init__(self, directory, started):
        """Store the output directory, start time and a lock for progress writes.

        Inputs:
            directory: study output directory.
            started: ``time.perf_counter()`` value at the start of the run.
        """
        self.directory = Path(directory)
        self.started = started
        self.lock = threading.Lock()

    def put(self, value):
        """Append one event as a JSON line to ``progress.jsonl`` under the lock."""
        # Native attempts have their own durable source transcript. Keep only
        # small progress events here, never trajectory or proof copies.
        with (
            self.lock,
            (self.directory / "progress.jsonl").open("a", encoding="utf-8") as stream,
        ):
            stream.write(json.dumps(value, allow_nan=False) + "\n")

    def position(self):
        """Return the elapsed wall time (s) and durable ``progress.jsonl`` length (bytes)."""
        return {
            "elapsed_wall_s": time.perf_counter() - self.started,
            "progress_bytes": durable_size(self.directory / "progress.jsonl"),
        }

    def rewind(self, position):
        """Return to a recorded position and drop the later progress events.

        Inputs:
            position: value of ``position()`` stored by an earlier process of this run.
        Outputs:
            Moves the start time back so elapsed time counts every process, and
            truncates ``progress.jsonl``. Raises ValueError if it is shorter than
            recorded.
        """
        path, length = self.directory / "progress.jsonl", position["progress_bytes"]
        if not path.is_file() or path.stat().st_size < length:
            raise ValueError("Progress record is shorter than its snapshot recorded")
        os.truncate(path, length)
        self.started = time.perf_counter() - position["elapsed_wall_s"]

    def checkpoint(self, archive, update, runner, outcome):
        """Flush the archive, clear retained runner state, and publish progress.

        Inputs:
            archive: open proof archive.
            update: update number stored in the record.
            runner: mission runner supplying holds, state and recorder.
            outcome: result whose ``control_sources`` are counted.
        Outputs:
            Clears ``runner.executor.journal`` and ``runner.executor.runtime.events``,
            appends a checkpoint event to ``progress.jsonl`` and writes
            ``progress.json``. Raises ValueError when the archive's hold count differs
            from the runner's committed hold records.
        """
        import numpy as np

        archive.flush()
        if archive.holds != len(runner.recorder.hold_records):
            raise ValueError(
                "Durable archive count differs from the committed exact hold index"
            )
        runner.executor.journal.clear()
        runner.executor.runtime.events.clear()
        phase = runner.recorder.arrays.sample_phases[-1]
        distance = max(
            float(
                np.linalg.norm(
                    runner.state.centers[chaser.chaser_id][:3]
                    - runner.preview.docking_state(
                        chaser.docking_point_body, runner.state.anomaly
                    )[:3]
                )
            )
            for chaser in runner.chasers
        )
        progress = {
            "update": update,
            "exact_q": str(runner.truth_target.current_q),
            "physical_time_s": runner.truth_target.physical_time_at(
                runner.truth_target.current_q
            ),
            "phase": phase,
            "maximum_nominal_goal_distance_m": distance,
            "performance_holds": sum(
                source == "PERFORMANCE" for source in outcome.control_sources
            ),
            "fallback_holds": sum(
                source != "PERFORMANCE" for source in outcome.control_sources
            ),
            "elapsed_wall_s": time.perf_counter() - self.started,
            "completed_holds": archive.holds,
            "archive_entries": archive.entries,
            "retained_full_journal_holds": len(runner.executor.journal),
            "retained_runtime_events": len(runner.executor.runtime.events),
        }
        self.put(
            {
                "kind": "checkpoint",
                "schema": "orbexa.nonlinear-progress-checkpoint.v1",
                "committed_progress": progress,
            }
        )
        write_record(self.directory / "progress.json", progress)

    def stage_completed(self, store, stage, result):
        """Record a completed stage in the store and write ``stage-progress.json``."""
        store.record(stage, result)
        write_record(
            self.directory / "stage-progress.json",
            {"stage": stage, "elapsed_wall_s": time.perf_counter() - self.started},
        )
