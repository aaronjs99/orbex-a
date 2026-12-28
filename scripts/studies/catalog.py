"""catalog.py: Index of recorded runs, with their outcome, host and deadline misses.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
import re
import shutil
from pathlib import Path
from statistics import median

from orbexa.common.serialization import file_digest
from orbexa.evidence.source import RunDirectoryClaim

IPOPT_VERSION = re.compile(r"Ipopt version ([0-9][0-9.]*[0-9])")


class RunRecord:
    """Read-only summary of one run directory."""

    def __init__(self, directory):
        """Store the run directory, which must hold a ``source-manifest.json``."""
        self.directory = Path(directory).resolve()
        self.source = self._read("source-manifest.json")
        if self.source is None:
            raise ValueError(f"Not a run directory: {self.directory}")

    def _read(self, name):
        """Return the parsed JSON record ``name``, or None when it does not exist."""
        path = self.directory / name
        return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else None

    def metrics(self):
        """Return the ``study-metrics.json`` record, or None before the run ended."""
        return self._read("study-metrics.json")

    def _status(self, result) -> str:
        """Return the final status, or RUNNING, INTERRUPTED or UNKNOWN without a result.

        Inputs: ``result`` is the ``run-result.json`` record or None. A run without a
        result is RUNNING while another process holds its lock, and UNKNOWN when the
        filesystem has no locks.
        """
        if result is not None:
            return result["status"]
        if not (self.directory / RunDirectoryClaim.filename).is_file():
            return "INTERRUPTED"
        try:
            claim = RunDirectoryClaim(self.directory)
        except RuntimeError:
            return "RUNNING"
        claim.release()
        return "INTERRUPTED" if claim.exclusive else "UNKNOWN"

    def _ipopt_version(self):
        """Return the version in the first native solver transcript, or None."""
        for path in (self.directory / "native").glob("*/native-ipopt.txt"):
            match = IPOPT_VERSION.search(path.read_text(errors="replace"))
            if match:
                return match.group(1)
        return None

    @staticmethod
    def _timing(metrics):
        """Return deadline and wall-time figures of the attempted updates, or None.

        Inputs: ``metrics`` is the ``study-metrics.json`` record or None.
        Outputs: counts, the miss rate and wall times (s). An update without a known
        deadline status is counted apart and is not part of the rate. The fallback
        slack is the time that the stored fallback plan covered at the start of an
        update minus the wall time of that update; it is None for a record without
        that time.
        """
        updates = (metrics or {}).get("update_wall_timing") or []
        if not updates:
            return None
        walls = sorted(update["full_attempt_wall_s"] for update in updates)
        misses, unknown = (
            metrics["deadline_misses"],
            metrics["deadline_unknown_updates"],
        )
        judged = len(updates) - unknown
        slacks = [
            update["fallback_window_at_start_s"] - update["full_attempt_wall_s"]
            for update in updates
            if update.get("fallback_window_at_start_s") is not None
        ]
        return {
            "attempted_updates": len(updates),
            "deadline_misses": misses,
            "deadline_unknown_updates": unknown,
            "deadline_miss_rate": misses / judged if judged else None,
            "median_update_wall_s": median(walls),
            "maximum_update_wall_s": walls[-1],
            "updates_longer_than_fallback": (
                sum(slack < 0 for slack in slacks) if slacks else None
            ),
            "smallest_fallback_slack_s": min(slacks, default=None),
            "command_source_counts": metrics["command_source_counts"],
        }

    def as_dict(self) -> dict:
        """Return the JSON-compatible catalog entry of the run."""
        result, study = self._read("run-result.json"), self._read("study-manifest.json")
        metrics, progress = self.metrics(), self._read("progress.json")
        environment = self.source["runtime_environment"]
        return {
            "schema": "orbexa.run-catalog-entry.v1",
            "directory": str(self.directory),
            "study_id": None if study is None else study["study_id"],
            "case": self.source["selected_case"],
            "adaptation": self.source["adaptation"],
            "bandwidth": self.source["bandwidth"],
            "execution_cap_updates": self.source["steps"],
            "status": self._status(result),
            "message": None if result is None else result["message"],
            "completed_updates": None if progress is None else progress["update"] + 1,
            "physical_end_time_s": (
                (progress or {}).get("physical_time_s")
                if metrics is None
                else metrics.get("physical_end_time_s")
            ),
            "timing": self._timing(metrics),
            "host": self.source.get("host"),
            "platform": environment["platform"],
            "python": environment["python"],
            "packages": environment["packages"],
            "ipopt": self._ipopt_version(),
            "source_manifest_sha256": file_digest(
                self.directory / "source-manifest.json"
            ),
        }


class RunCatalog:
    """Find, index and remove the run directories below one root."""

    def __init__(self, root):
        """Store the root folder; it does not have to exist."""
        self.root = Path(root).expanduser().resolve()

    def runs(self) -> list[RunRecord]:
        """Return the runs below the root, ordered by path."""
        return [
            RunRecord(path.parent)
            for path in sorted(self.root.rglob("source-manifest.json"))
        ]

    def index(self, path) -> list[dict]:
        """Write one JSON line per run to ``path`` and return the entries."""
        entries = [run.as_dict() for run in self.runs()]
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            "".join(json.dumps(entry, allow_nan=False) + "\n" for entry in entries),
            encoding="utf-8",
        )
        return entries

    def remove(self, directory) -> Path:
        """Delete one run directory below the root and return its path.

        Raises ValueError for a directory outside the root or without a run record, and
        RuntimeError while another process writes the run.
        """
        run = RunRecord(directory)
        if self.root not in run.directory.parents:
            raise ValueError(f"{run.directory} is not below {self.root}")
        if run.as_dict()["status"] == "RUNNING":
            raise RuntimeError(f"Another process is still writing {run.directory}")
        shutil.rmtree(run.directory)
        return run.directory
