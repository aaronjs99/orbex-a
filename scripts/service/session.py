"""session.py: One replaceable worker with retained jobs and monotone state revisions.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import logging
import math
import multiprocessing as mp
import queue
import threading
import time
import uuid
from pathlib import Path

from orbexa.evidence.artifacts import _write_json
from orbexa.service.contracts import LiveParameters, LiveServiceSettings
from orbexa.service.process import _run_job, _WorkerTree
from orbexa.service.records import LiveRecords
from orbexa.service.snapshot import JobSnapshot

LOG = logging.getLogger(__name__)


class LiveSimulationService:
    """One replaceable worker, retained job directories and monotone revisions."""

    def __init__(self, settings: LiveServiceSettings):
        """Create an idle service that writes jobs under settings.output_dir.

        Inputs:
            settings: LiveServiceSettings; output_dir is created if missing.

        Raises:
            TypeError: settings is not a LiveServiceSettings.
        """
        if not isinstance(settings, LiveServiceSettings):
            raise TypeError("Inject LiveServiceSettings")
        self.settings = settings
        settings.output_dir.mkdir(parents=True, exist_ok=True)
        self._condition = threading.Condition(threading.RLock())
        self._operation = threading.Lock()
        self._process = self._tree = self._messages = None
        self._run_event = self._launch_event = None
        self._records = LiveRecords()
        self._state = {
            "revision": 0,
            "session_id": uuid.uuid4().hex,
            "job_id": None,
            "status": "idle",
            "parameters": None,
            "progress": {},
            "message": "Ready for a new bounded simulation",
            "paused": False,
            "scope": "Actual maintained nonlinear ADTMPC simulation under declared study-model assumptions; no flight qualification",
            "execution_model": "sensed_nonlinear",
        }

    @property
    def worker_alive(self):
        """Return True when a worker process exists and is alive."""
        return self._process is not None and self._process.is_alive()

    def state(self, *, after=None, timeout=0.0):
        """Return the state and the records that a client lacks, optionally waiting.

        Inputs:
            after: revision integer in [0, 2**63) that the client holds; waits until
                the revision exceeds it. None asks for both whole records at once.
            timeout: wait limit in s, in [0, 20].

        Outputs:
            A new dict with the small state values and the ``projection``,
            ``projection_rows`` and ``lifecycle`` fields of ``LiveRecords.since``.

        Raises:
            ValueError: after or timeout is invalid.
        """
        if after is not None and (
            isinstance(after, bool)
            or not isinstance(after, int)
            or not 0 <= after < 2**63
        ):
            raise ValueError("after must be a nonnegative revision integer")
        if (
            not isinstance(timeout, (int, float))
            or not math.isfinite(timeout)
            or not 0 <= timeout <= 20
        ):
            raise ValueError("Long-poll timeout must be between zero and 20 seconds")
        with self._condition:
            self._condition.wait_for(
                lambda: after is None or self._state["revision"] > after,
                timeout=timeout,
            )
            return self._state | self._records.since(after)

    def _publish(self, **changes):
        """Merge changes into the state, bump the revision and wake waiters.

        When the state has an output_dir, writes job-status.json there with every
        state value except the records. When the job failed or was cancelled, also
        writes the samples received so far to committed-projection.json, because a
        killed worker cannot. A file that cannot be written, for example on a full
        disk, is logged and named in storage_error; the state itself stays true.
        """
        with self._condition:
            revision = self._state["revision"] + 1
            self._records.update(changes, revision)
            self._state.update(changes, revision=revision)
            if self._state.get("output_dir"):
                directory = Path(self._state["output_dir"])
                self._state["storage_error"] = None
                try:
                    _write_json(directory / "job-status.json", self._state)
                    if (
                        changes.get("status") in ("failed", "cancelled")
                        and self._records.projection is not None
                    ):
                        _write_json(
                            directory / "committed-projection.json",
                            self._records.projection,
                        )
                except OSError as error:
                    LOG.error("Job %s: files not saved: %s", directory.name, error)
                    self._state["storage_error"] = str(error)
            self._condition.notify_all()

    def _stop(self, message):
        """Close the current worker tree and clear the worker references.

        Cancels a live worker and then publishes "cancelled" with the given message,
        unless the closed result of the job has arrived by that time.
        """
        if self._tree is not None:
            alive = self.worker_alive
            self._tree.close(cancel=alive)
            with self._condition:
                # Only a closed result sets success. A "failed" without one can come
                # from this very close and gives way to "cancelled".
                if alive and self._state["success"] is None:
                    self._publish(status="cancelled", message=message, paused=False)
        self._tree = self._process = self._run_event = self._launch_event = None
        # The per-job collector owns and closes its queue after process exit.
        self._messages = None

    def start(self, parameters):
        """Replace any running job with a new one and spawn its worker.

        Inputs:
            parameters: LiveParameters or a dict accepted by LiveParameters.from_dict.

        Outputs:
            Creates a job directory under output_dir with parameters.json and the
            frozen snapshot, spawns a worker process and a collector thread, and
            returns the state. Writes job-status.json with status "failed" if the
            snapshot fails.

        Raises:
            ValueError: parameters are invalid.
            OSError, RuntimeError: the snapshot fails; process start or isolation
                failures are published as "failed" and re-raised.
        """
        parameters = (
            parameters
            if isinstance(parameters, LiveParameters)
            else LiveParameters.from_dict(parameters)
        )
        with self._operation:
            job_settings = self.settings
            self._stop(
                "Replaced by an explicitly requested new parameter set; outputs preserved"
            )
            job_id = (
                time.strftime("%Y%m%dT%H%M%S", time.gmtime())
                + "-"
                + uuid.uuid4().hex[:12]
            )
            directory = self.settings.output_dir / job_id
            directory.mkdir(exist_ok=False)
            _write_json(directory / "parameters.json", parameters.as_dict())
            try:
                frozen_settings = JobSnapshot(job_settings, directory).freeze()
            except (OSError, RuntimeError) as error:
                _write_json(
                    directory / "job-status.json",
                    {
                        "job_id": job_id,
                        "status": "failed",
                        "message": str(error),
                        "worker_started": False,
                    },
                )
                raise
            context = mp.get_context("spawn")
            messages, run_event, launch_event = (
                context.Queue(8),
                context.Event(),
                context.Event(),
            )
            run_event.set()
            process = context.Process(
                target=_run_job,
                args=(
                    frozen_settings,
                    parameters,
                    directory,
                    messages,
                    run_event,
                    launch_event,
                ),
                name="orbexa-live-" + job_id,
            )
            self._publish(
                job_id=job_id,
                output_dir=str(directory),
                status="starting",
                parameters=parameters.as_dict(),
                projection=None,
                lifecycle=None,
                progress={},
                paused=False,
                success=None,
                native=None,
                execution_model="sensed_nonlinear",
                message="Constructing the declared physical model, sensor prior and finite safety policy",
            )
            try:
                process.start()
                tree = _WorkerTree(process)
            except BaseException:
                if process.pid is not None and process.is_alive():
                    process.terminate()
                    process.join(3)
                self._publish(
                    status="failed",
                    message="Worker process isolation failed before solver launch",
                )
                raise
            self._process, self._tree, self._messages = process, tree, messages
            # Outside Windows the starting worker opens these events by name, and
            # the name is removed when this process drops its own copy.
            self._run_event, self._launch_event = run_event, launch_event
            self._publish(origin="fresh_nonlinear_parameters")
            threading.Thread(
                target=self._collect, args=(job_id, tree, messages), daemon=True
            ).start()
            launch_event.set()
            return self.state()

    def _is_current(self, job_id):
        """Return True while job_id is the current job and nobody has stopped it."""
        with self._condition:
            return self._state["job_id"] == job_id and self._state["status"] not in (
                "cancelled",
                "idle",
            )

    def _collect(self, job_id, tree, messages):
        """Consume worker messages for one job and publish them as state changes.

        Runs in a daemon thread until the queue is empty and the worker has exited,
        or the job is no longer current or is cancelled or idle. If the worker ends
        without a "finished" or "error" message, publishes "failed". If this thread
        itself fails, it ends the worker first, so no solver computes unseen. Closes
        the queue on exit.
        """
        process, terminal = tree.process, False
        try:
            while True:
                try:
                    event = messages.get(timeout=0.25)
                except queue.Empty:
                    if not process.is_alive():
                        break
                    continue
                # Checking and publishing under one lock keeps this event out of a job
                # that starts, or a stop that happens, in between.
                with self._condition:
                    if not self._is_current(job_id):
                        return
                    kind = event.get("kind")
                    changes = {
                        name: event[name]
                        for name in ("projection", "projection_rows", "lifecycle")
                        if name in event
                    }
                    if kind in ("ready", "committed", "running"):
                        changes.update(
                            status="pausing" if self._state["paused"] else "running",
                            message=event.get(
                                "message", "Actual committed simulation states"
                            ),
                        )
                    elif kind == "paused":
                        changes.update(
                            status="paused",
                            message="Paused at a committed outer boundary",
                        )
                    elif kind == "stage":
                        changes.update(
                            status="completing",
                            message=event.get(
                                "message", "Running bounded physical completion"
                            ),
                            paused=False,
                        )
                    elif kind == "native":
                        changes.update(
                            native=event.get("native", {}),
                            message=event.get("message", "Native nonlinear solve"),
                        )
                    elif kind in ("finished", "error"):
                        terminal = True
                        changes.update(
                            status="completed"
                            if event.get("success")
                            else "stopped"
                            if kind == "finished"
                            else "failed",
                            success=bool(event.get("success")),
                            message=event.get("message", "Worker stopped"),
                            paused=False,
                        )
                    if "update" in event or "anomaly" in event:
                        changes["progress"] = {
                            name: event[name]
                            for name in ("update", "anomaly", "phase")
                            if name in event
                        } | {"received_unix_s": time.time()}
                    if changes:
                        self._publish(**changes)
        finally:
            if not terminal and self._is_current(job_id):
                tree.close(cancel=process.is_alive())
            with self._condition:
                if not terminal and self._is_current(job_id):
                    self._publish(
                        status="failed",
                        paused=False,
                        message=f"Worker exited without a closed completion result (exit {process.exitcode}); committed output retained",
                    )
            messages.close()

    def pause(self, paused=None):
        """Pause or resume the running worker at its next outer boundary.

        A repeated request changes nothing, so a paused job keeps that status.

        Inputs:
            paused: True, False, or None to toggle.

        Raises:
            RuntimeError: no worker is running, or its approach has ended, after which
                nothing reads the pause request.
            ValueError: paused is not a bool or None.
        """
        with self._operation, self._condition:
            if (
                not self.worker_alive
                or self._run_event is None
                or self._state["status"]
                in ("completing", "completed", "stopped", "failed")
            ):
                raise RuntimeError("There is no running job to pause")
            if paused is None:
                paused = not self._state["paused"]
            if not isinstance(paused, bool):
                raise ValueError("paused must be a boolean")  # noqa: TRY004 - refused input is a ValueError
            if paused != self._state["paused"]:
                self._run_event.clear() if paused else self._run_event.set()
                self._publish(
                    paused=paused,
                    status="pausing" if paused else "running",
                    message="Pause requested at next safe outer boundary"
                    if paused
                    else "Resumed actual simulation",
                )
            return self.state()

    def stop(self):
        """Stop the current worker and keep its state, records and files.

        A stop without a running worker changes nothing, so a repeated one is safe.

        Outputs:
            The state, "cancelled" if this call ended a running job.
        """
        with self._operation:
            self._stop(
                "Stopped on request; worker/solver descendants terminated and outputs retained"
            )
            return self.state()

    def close(self):
        """Stop the current worker; outputs are preserved."""
        with self._operation:
            self._stop("Loopback service closed; outputs preserved")
