"""snapshots.py: Durable mission-state snapshots a later process can continue from.

A snapshot is a compressed pickle of the mission state plus a small JSON record.
The record names the state file's SHA-256 and the lengths of the run's append-only
files at that moment. It is written last, so a process that dies while saving
leaves the previous snapshot in force. Pickle runs code when it loads: continue
only from run directories your own machine wrote.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import io
import json
import os
import time
from pathlib import Path

from orbexa.common.pickling import RecordPickler, RecordUnpickler
from orbexa.common.serialization import file_digest
from orbexa.evidence.artifacts import sync_directory

SNAPSHOT_SCHEMA = "orbexa.mission-snapshot.v1"


class MissionSnapshotStore:
    """Keep the newest snapshots of one run under its ``snapshots/`` folder."""

    def __init__(self, directory, *, retained=2):
        """Bind the run directory and the number of snapshots to keep.

        Inputs:
            directory: run output directory; the folder is created on the first save.
            retained: how many complete snapshots stay on disk, at least 1.
        """
        self.directory = Path(directory) / "snapshots"
        self.retained = retained

    def save(self, state, record, *, owners):
        """Write one snapshot and delete all but the newest retained ones.

        Parts of a snapshot that a killed process left behind are deleted too.

        Inputs:
            state: picklable mission state.
            record: JSON-compatible facts stored beside it; needs ``next_update``.
            owners: mapping from a name to each process-bound object the state refers
                to. They are stored by name.
        Outputs:
            Returns the written JSON record. Both files are on disk before an older
            snapshot is deleted. Pickle and file errors propagate; the earlier
            snapshots are then unchanged and no partial file is left.
        """
        import zstandard

        started = time.perf_counter()
        self.directory.mkdir(exist_ok=True)
        sync_directory(self.directory.parent)
        stem = f"update-{record['next_update']:06d}"
        path = self.directory / (stem + ".pkl.zst")

        def write_state(raw):
            """Write the compressed pickle of the state."""
            with zstandard.ZstdCompressor(level=1, write_checksum=True).stream_writer(
                raw, closefd=False
            ) as stream:
                RecordPickler(stream, owners).dump(state)

        self._publish(path, write_state)
        record = {
            "schema": SNAPSHOT_SCHEMA,
            **record,
            "state_file": path.name,
            "state_sha256": file_digest(path),
            "state_bytes": path.stat().st_size,
            "save_wall_s": time.perf_counter() - started,
        }
        text = json.dumps(record, allow_nan=False).encode("utf-8")
        self._publish(self.directory / (stem + ".json"), lambda raw: raw.write(text))
        records = sorted(self.directory.glob("update-*.json"))[-self.retained :]
        kept = {
            name for path in records for name in (path.name, path.stem + ".pkl.zst")
        }
        for old in self.directory.glob("update-*"):
            if old.name not in kept:
                old.unlink()
        return record

    def _publish(self, path, write):
        """Write a file through a temporary one and make its name durable.

        Inputs:
            path: destination in the snapshot folder.
            write: callable that receives the open binary file.
        """
        temporary = path.with_name(path.name + ".tmp")
        try:
            with temporary.open("wb") as raw:
                write(raw)
                raw.flush()
                os.fsync(raw.fileno())
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
        sync_directory(self.directory)

    def latest(self):
        """Return the newest record whose state file matches its digest, or None."""
        for path in sorted(self.directory.glob("update-*.json"), reverse=True):
            try:
                record = json.loads(path.read_text(encoding="utf-8"))
            except ValueError:
                continue
            state = self.directory / record["state_file"]
            if (
                record["schema"] == SNAPSHOT_SCHEMA
                and state.is_file()
                and file_digest(state) == record["state_sha256"]
            ):
                return record
        return None

    def load(self, record, *, owners):
        """Return the mission state of one record.

        Inputs:
            record: value returned by ``latest``.
            owners: this process's objects for every name used when saving.
        """
        import zstandard

        with (self.directory / record["state_file"]).open("rb") as raw:
            stream = io.BufferedReader(zstandard.ZstdDecompressor().stream_reader(raw))
            return RecordUnpickler(stream, owners).load()
