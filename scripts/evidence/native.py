"""native.py: Shared native solver transcript retention for isolated study and live jobs.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import json
import os
import shutil
import tempfile
import threading
from pathlib import Path

from orbexa.common.serialization import file_digest
from orbexa.evidence.artifacts import durable_size


class TrackedController:
    """MPCController wrapper reporting each solve_step call to its ledger."""

    def __init__(self, ledger, **kwargs):
        """Construct the wrapped MPCController from the keyword arguments.

        Inputs:
            ledger: NativeSolverLedger that numbers and announces the calls.
            **kwargs: forwarded to MPCController.
        """
        from orbexa.solvers.controller import MPCController

        self.ledger = ledger
        self.inner = MPCController(**kwargs)
        self.solver_backend = self.inner.solver_backend

    def solve_step(self, **kwargs):
        """Number the call, announce it before and after the solve, and delegate.

        Inputs:
            **kwargs: forwarded to ``MPCController.solve_step``; ``start_anom`` is
                also reported in the messages.
        Outputs:
            The inner controller's result.
        """
        number = self.ledger.begin_call(float(kwargs["start_anom"]))
        result = self.inner.solve_step(**kwargs)
        self.ledger.finish_call(number, float(kwargs["start_anom"]), result)
        return result


class NativeSolverLedger:
    """Retain every native solve of the tube program of one isolated job process.

    Calling the ledger builds a TrackedController, so it serves as the mission's
    controller factory. Each solve keeps its working directory under ``native/`` and
    appends one record to ``native-attempts.jsonl``.
    """

    filename = "native-attempts.jsonl"

    def __init__(self, directory, messages):
        """Redirect the working directories and wrap the solve of the tube program.

        Inputs:
            directory: job output directory; ``native/`` is created inside it.
            messages: object with ``put(event)`` receiving controller-call events.
        Outputs:
            Process-wide: sets ``tempfile.tempdir``, keeps the working directories
            of every ``TubeModel`` and replaces ``DynamicTubeProgram._solve_once``.
            One ledger is therefore meant for one job process.
        """
        from orbexa.solvers.tube.model import TubeModel
        from orbexa.solvers.tube.program import DynamicTubeProgram

        self.directory, self.messages = Path(directory), messages
        self.native = self.directory / "native"
        self.native.mkdir(exist_ok=True)
        tempfile.tempdir = str(self.native)
        # Preserve every local working directory, including failed/cold retry
        # attempts. This changes file lifetime only, not the NLP or solver.
        TubeModel.keep_folders = True
        self.attempts, self.calls = 0, 0
        self._lock, self._current = threading.Lock(), threading.local()
        solve_once = DynamicTubeProgram._solve_once

        def retained_attempt(problem):
            """Solve one native problem through the ledger."""
            return self.retain(solve_once, problem)

        DynamicTubeProgram._solve_once = retained_attempt

    def __call__(self, **kwargs):
        """Return a TrackedController built from the MPCController arguments."""
        return TrackedController(self, **kwargs)

    def begin_call(self, anomaly):
        """Number one controller call, announce it, and return its number.

        Inputs:
            anomaly: start anomaly (rad) of the solve.
        """
        with self._lock:
            self.calls += 1
            number = self.calls
        self._current.number = number
        self.messages.put(
            {
                "kind": "native",
                "message": f"Actual nonlinear controller call {number}: solving fleet member",
                "native": {
                    "controller_call": number,
                    "anomaly": anomaly,
                    "status": "solving",
                },
            }
        )
        return number

    def finish_call(self, number, anomaly, result):
        """Announce the outcome of one numbered controller call."""
        self.messages.put(
            {
                "kind": "native",
                "message": f"Nonlinear controller call {number}: " + result.message,
                "native": {
                    "controller_call": number,
                    "anomaly": anomaly,
                    "status": "accepted" if result.success else "refused",
                },
            }
        )

    def retain(self, solve_once, problem):
        """Run one native tube solve and log its working directory and files.

        Numbers the attempt, calls solve_once, and in all cases (including exceptions)
        appends a record with the attempt number, controller call, directory, outcome,
        and per-file SHA-256 digests to ``native-attempts.jsonl``.

        Inputs:
            solve_once: the unwrapped solve method.
            problem: DynamicTubeProgram to solve.
        Outputs:
            Returns the original solve result; exceptions from it propagate.
        """
        from orbexa.common.serialization import plain

        with self._lock:
            self.attempts += 1
            number = self.attempts
        result = None
        try:
            result = solve_once(problem)
            return result
        finally:
            folder = problem.model.folder
            record = {
                "attempt": number,
                "controller_call": getattr(self._current, "number", None),
                "working_directory": str(folder.relative_to(self.directory)),
                "success": None if result is None else bool(result.success),
                "message": None if result is None else result.message,
                "solver_info": None if result is None else plain(result.solver_info),
                "files": {
                    str(p.relative_to(folder)): file_digest(p)
                    for p in folder.rglob("*")
                    if p.is_file()
                },
                "scope": "Unchanged native problem/acceptance; only transcript output and directory lifetime instrumented",
            }
            with (
                self._lock,
                (self.directory / self.filename).open("a", encoding="utf-8") as stream,
            ):
                # Non-finite readbacks are kept as the strings NaN and Infinity.
                record = json.loads(json.dumps(record), parse_constant=str)
                stream.write(json.dumps(record, allow_nan=False) + "\n")

    def position(self):
        """Return the counters and the durable transcript length (bytes)."""
        return {
            "attempts": self.attempts,
            "controller_calls": self.calls,
            "transcript_bytes": durable_size(self.directory / self.filename),
        }

    def rewind(self, position):
        """Return the ledger to a recorded position and drop the later attempts.

        Inputs:
            position: value of ``position()`` stored by an earlier process of this run.
        Outputs:
            Restores the counters, truncates ``native-attempts.jsonl`` and deletes the
            working directories under ``native/`` that no retained record names.
            Raises ValueError if the transcript is shorter than recorded.
        """
        path, length = self.directory / self.filename, position["transcript_bytes"]
        if path.is_file():
            if path.stat().st_size < length:
                raise ValueError("Native solver transcript is shorter than recorded")
            os.truncate(path, length)
        elif length:
            raise ValueError("Native solver transcript is missing")
        retained = set()
        if path.is_file():
            with path.open(encoding="utf-8") as stream:
                retained = {
                    (self.directory / json.loads(line)["working_directory"]).name
                    for line in stream
                }
        for folder in self.native.iterdir():
            if folder.is_dir() and folder.name not in retained:
                shutil.rmtree(folder)
        self.attempts = position["attempts"]
        self.calls = position["controller_calls"]
