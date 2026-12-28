"""batch.py: Run every selected arm of one study, several at a time, across restarts.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import subprocess
import sys
import time
from dataclasses import dataclass
from itertools import count
from pathlib import Path

from orbexa.studies.catalog import RunRecord


@dataclass(frozen=True)
class StudyBatchArm:
    """One arm of a batch and the run directory that belongs to it.

    Attributes:
        case: case identifier in the study.
        adaptation: "adaptive" or "frozen".
        bandwidth: "dynamic" or "fixed".
        directory: run directory of the arm.
    """

    case: str
    adaptation: str
    bandwidth: str
    directory: Path

    @property
    def log(self) -> Path:
        """Return the file that receives the printed output of the arm."""
        return self.directory.with_suffix(".log")

    def entry(self):
        """Return the catalog entry of the run, or None when the arm never started."""
        if not (self.directory / "source-manifest.json").is_file():
            return None
        return RunRecord(self.directory).as_dict()

    def options(self, inputs) -> list[str]:
        """Return the command-line options that start the arm or resume its run.

        A run can be resumed once it has saved a snapshot. A directory without one is
        renamed, and the arm starts again.
        Inputs: ``inputs`` maps config, spacecraft and study to their paths.
        """
        if any(self.directory.glob("snapshots/update-*.json")):
            return ["--resume", str(self.directory)]
        if self.directory.exists():
            self._set_aside()
        values = inputs | {
            "case": self.case,
            "adaptation": self.adaptation,
            "bandwidth": self.bandwidth,
            "output-dir": self.directory,
        }
        return [
            part for name, value in values.items() for part in ("--" + name, str(value))
        ]

    def _set_aside(self):
        """Rename the run directory to the first free name ``<arm>.incomplete-<n>``."""
        names = (f"{self.directory.name}.incomplete-{n}" for n in count(1))
        free = (self.directory.with_name(name) for name in names)
        self.directory.rename(next(path for path in free if not path.exists()))


class StudyBatch:
    """Start the open arms of a study in their declared order, a few at a time.

    Every arm runs in its own process and its own directory. An arm with a result is
    left alone, also when the mission failed. An interrupted arm is resumed, or started
    again if it had not saved a snapshot yet. The batch can therefore be stopped and
    started again at any time.
    """

    poll_s = 10.0

    def __init__(self, inputs, arms, jobs, report=print):
        """Store the work of the batch.

        Inputs:
            inputs: config, spacecraft and study paths by these names.
            arms: ``StudyBatchArm`` values in the order in which they start.
            jobs: largest number of arms that run at the same time.
            report: callable that receives one line per started or ended arm.
        Outputs:
            Raises ValueError unless jobs is a positive integer.
        """
        if type(jobs) is not int or jobs < 1:
            raise ValueError("jobs must be a positive integer")
        self.inputs = dict(inputs)
        self.arms = tuple(arms)
        self.jobs = jobs
        self.report = report

    def run(self) -> dict:
        """Run until every arm has a result or cannot continue.

        Outputs: status by run directory. An arm that ends without a result is resumed
        only if it got further than before its last start; otherwise its status stays
        INTERRUPTED. If this process is stopped, its arms are stopped too and stay
        resumable.
        """
        waiting, running, statuses = list(self.arms), {}, {}
        try:
            while waiting or running:
                while waiting and len(running) < self.jobs:
                    arm = waiting.pop(0)
                    entry = arm.entry()
                    status = None if entry is None else entry["status"]
                    if status in (None, "INTERRUPTED"):
                        progress = self._progress(arm)
                        running[arm] = self._start(arm), progress
                    else:
                        statuses[str(arm.directory)] = status
                        self._tell(arm, status)
                time.sleep(self.poll_s if running else 0)
                for arm, (process, progress) in tuple(running.items()):
                    if process.poll() is None:
                        continue
                    del running[arm]
                    entry = arm.entry()
                    status = "NOT_STARTED" if entry is None else entry["status"]
                    if status == "INTERRUPTED" and self._progress(arm) > progress:
                        waiting.insert(0, arm)
                        self._tell(arm, "stopped without a result")
                        continue
                    statuses[str(arm.directory)] = status
                    self._tell(arm, status)
        finally:
            for process, _ in running.values():
                process.terminate()
            for process, _ in running.values():
                process.wait()
        return statuses

    def _start(self, arm):
        """Start or resume one arm and return its process."""
        arm.directory.parent.mkdir(parents=True, exist_ok=True)
        options = arm.options(self.inputs)
        with arm.log.open("ab") as log:
            process = subprocess.Popen(
                [sys.executable, "-m", "orbexa.cli.run_nonlinear", *options],
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        self._tell(arm, "resumed" if options[0] == "--resume" else "started")
        return process

    @staticmethod
    def _progress(arm):
        """Return how far an arm is: its committed updates and its recorded steps.

        The steps after the approach are measured by the size of their record (bytes).
        """
        entry = arm.entry()
        updates = 0 if entry is None else entry["completed_updates"] or 0
        steps = arm.directory / "completion-steps.bin"
        return updates, steps.stat().st_size if steps.is_file() else 0

    def _tell(self, arm, event):
        """Report one event of an arm with the UTC time."""
        now = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime())
        self.report(f"{now} {arm.case} {arm.adaptation}/{arm.bandwidth}: {event}")
