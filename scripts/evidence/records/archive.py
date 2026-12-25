"""archive.py: Durable streaming nonlinear witnesses and a reusable source-bound hold view.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import gzip
import hashlib
import io
import json
import os
import re
from dataclasses import asdict, is_dataclass
from fractions import Fraction
from pathlib import Path

import numpy as np
from orbexa.common.serialization import canonical_json, file_digest, text_digest

SCHEMA = "orbexa.nonlinear-proof-archive.v1"
HOLD_INDEX_SCHEMA = "orbexa.nonlinear-held-index.v1"
MAXIMUM_ENTRY_BYTES = 256 * 1024 * 1024
ZSTD_WINDOW_BYTES = 128 * 1024 * 1024
_ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"
_ENTRY_HEADER = re.compile(
    rb'\{"schema":"'
    + re.escape(SCHEMA.encode("ascii"))
    + rb'","sequence":(?P<sequence>\d+)'
    + rb',"payload_sha256":"(?P<identity>[0-9a-f]{64})","payload":'
)


def _zstandard():
    """Import and return the zstandard module.

    Raises ImportError naming the certification extra when it is not installed.
    """
    try:
        import zstandard
    except ImportError as error:
        raise ImportError(
            "Zstd nonlinear archives require the certification extra (zstandard==0.25.0)"
        ) from error
    return zstandard


class _ClosedZstdReader(io.RawIOBase):
    """One completed checksummed frame, with a bounded 128 MiB decoder window.

    stream_reader alone accepts a missing final checksum byte.  The explicit
    decompressobj EOF and unused/trailing-byte checks below are intentional.
    Small compressed input chunks also bound each returned decompressed block;
    the caller separately enforces the existing finite JSON-entry budget.
    """

    def __init__(self, path):
        """Open the archive and validate its Zstd frame header.

        Inputs:
            path: closed archive file.
        Outputs:
            Raises ValueError if the file does not start with a standard Zstd frame, the
            header is invalid, or the frame lacks a checksum, declares a window above
            ``ZSTD_WINDOW_BYTES`` or uses a dictionary. The file is closed on failure.
        """
        super().__init__()
        self._raw = Path(path).open("rb")  # noqa: SIM115 - the object owns the file and closes it
        self._pending, self._offset, self._finished = b"", 0, False
        try:
            zstd = _zstandard()
            self._header = self._raw.read(18)
            if not self._header.startswith(_ZSTD_MAGIC):
                raise ValueError(
                    "Closed nonlinear Zstd archive needs one standard frame"
                )
            try:
                parameters = zstd.get_frame_parameters(self._header)
            except zstd.ZstdError as error:
                raise ValueError(
                    "Closed nonlinear Zstd archive header is truncated or invalid"
                ) from error
            if (
                not parameters.has_checksum
                or parameters.window_size > ZSTD_WINDOW_BYTES
                or parameters.dict_id != 0
            ):
                raise ValueError(
                    "Closed nonlinear Zstd archive checksum, window or dictionary declaration is invalid"
                )
            # python-zstandard 0.25.0 passes this value directly to libzstd in
            # bytes; passing a KiB count incorrectly rejects the declared frame.
            self._context = zstd.ZstdDecompressor(max_window_size=ZSTD_WINDOW_BYTES)
            self._decoder = self._context.decompressobj()
            self._zstd_error = zstd.ZstdError
        except BaseException:
            self._raw.close()
            raise

    def readable(self):
        """Report that the stream supports reading."""
        return True

    def _advance(self):
        """Decompress the next compressed block into the pending buffer.

        Raises ValueError when the frame is incomplete, corrupt or fails its checksum,
        leaves unconsumed input, or is followed by trailing bytes or another frame.
        """
        block, self._header = self._header, b""
        if not block:
            block = self._raw.read(128)
        if not block:
            raise ValueError(
                "Closed nonlinear Zstd archive is missing its completed frame/checksum"
            )
        try:
            self._pending = self._decoder.decompress(block)
        except self._zstd_error as error:
            raise ValueError(
                "Closed nonlinear Zstd archive frame or checksum is corrupt"
            ) from error
        self._offset = 0
        if self._decoder.unconsumed_tail:
            raise ValueError(
                "Closed nonlinear Zstd archive has unconsumed compressed input"
            )
        if self._decoder.eof:
            if self._decoder.unused_data or self._raw.read(1):
                raise ValueError(
                    "Closed nonlinear Zstd archive has trailing bytes or another frame"
                )
            self._finished = True

    def readinto(self, target):
        """Fill target with decompressed bytes and return the count, 0 at the frame end.

        Raises ValueError if the reader is closed or decompression fails.
        """
        if self.closed:
            raise ValueError("Read from closed nonlinear Zstd archive")
        if not len(target):
            return 0
        while self._offset == len(self._pending):
            if self._finished:
                return 0
            self._advance()
        count = min(len(target), len(self._pending) - self._offset)
        target[:count] = memoryview(self._pending)[self._offset : self._offset + count]
        self._offset += count
        return count

    def close(self):
        """Close the file, drop the decoder and buffered data, and close the stream."""
        if not self.closed:
            self._raw.close()
            self._pending = b""
            self._decoder = self._context = None
        super().close()


class _RecordedEntries:
    """Decode the complete lines in the first bytes of an unfinished Zstd archive.

    ``stream_reader`` drops the text that the decoder still holds when the file ends
    inside a frame. The decompression object returns all of it.
    """

    _block_bytes = 64 * 1024

    def __call__(self, path, length, maximum_entry_bytes):
        """Yield each line that ends within the first ``length`` bytes of the file.

        Inputs:
            path: archive file; bytes after ``length`` are not read.
            length: recorded length of the file (bytes).
            maximum_entry_bytes: largest accepted line, including its line end.
        Outputs:
            Yields bytes that end with a line feed. Raises ValueError for damaged
            compressed data or a longer line.
        """
        zstd = _zstandard()
        decoder = zstd.ZstdDecompressor(
            max_window_size=ZSTD_WINDOW_BYTES
        ).decompressobj()
        rest = b""
        with Path(path).open("rb") as raw:
            while block := raw.read(min(self._block_bytes, length)):
                length -= len(block)
                try:
                    text = decoder.decompress(block)
                except zstd.ZstdError as error:
                    raise ValueError(
                        "Interrupted nonlinear archive is damaged in its recorded entries"
                    ) from error
                *lines, rest = (rest + text).split(b"\n")
                if any(len(line) >= maximum_entry_bytes for line in (*lines, rest)):
                    raise ValueError(
                        "Interrupted nonlinear archive has an entry above its byte budget"
                    )
                yield from (line + b"\n" for line in lines)


_recorded_entries = _RecordedEntries()


def _open_archive_binary(path):
    """Open a closed archive for binary reading, chosen by its leading magic bytes.

    Returns a buffered verified Zstd reader or a gzip reader. Raises ValueError for
    any other content.
    """
    # Magic, rather than the name, preserves reads of renamed legacy gzip files.
    with Path(path).open("rb") as source:
        magic = source.read(4)
    if magic == _ZSTD_MAGIC:
        return io.BufferedReader(_ClosedZstdReader(path), buffer_size=64 * 1024)
    if magic.startswith(b"\x1f\x8b"):
        return gzip.open(path, "rb")
    raise ValueError("Closed nonlinear archive is neither a Zstd frame nor legacy gzip")


def _builtin(value):
    """Convert an array, NumPy scalar, path, fraction or dataclass for JSON.

    Raises TypeError for any other object.
    """
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, (Path, Fraction)):
        return str(value)
    if is_dataclass(value):
        return asdict(value)
    raise TypeError(f"Object of type {type(value).__name__} is not JSON serializable")


def semantic_text(value):
    """Return the canonical JSON text of one archive entry.

    Its SHA-256 is ``semantic_sha256(value, fast=True)``. Raises ValueError when the
    text exceeds the archive entry budget.
    """
    text = canonical_json(value, default=_builtin)
    if len(text) > MAXIMUM_ENTRY_BYTES:
        raise ValueError("Nonlinear finite hash input exceeds the archive entry budget")
    return text


def semantic_sha256(value, *, fast=False):
    """Canonical digest, streaming by default; optional finite-entry C encoder.

    ``fast`` materializes one bounded JSON entry, never a mission journal, and writes
    a certificate as its record text. Both modes agree on values without certificates.
    """
    if fast:
        return text_digest(semantic_text(value))
    result = hashlib.sha256()
    encoder = json.JSONEncoder(
        sort_keys=True, separators=(",", ":"), allow_nan=False, default=_builtin
    )
    for chunk in encoder.iterencode(value):
        result.update(chunk.encode("utf-8"))
    return result.hexdigest()


def hold_index(record):
    """Small exact linkage to the separately retained full admitted record."""
    from orbexa.control.fallback.refuge import fingerprint

    decision = record["decision"]
    return {
        "schema": HOLD_INDEX_SCHEMA,
        "exact_start": record["exact_start"],
        "exact_end": record["exact_end"],
        "hold_width": decision["hold_width"],
        "decision_identity": decision["identity"],
        "full_record_sha256": semantic_sha256(record, fast=True),
        "command_source": decision["source"],
        "actuator_realization_id": record["actuator_realization_id"],
        "sensor_profile_id": record["sensor_profile_id"],
        "geometry_id": fingerprint(decision["geometry"]),
        "runtime_commit_status": record["runtime_commit"]["status"],
        "navigation_status": record["navigation_status"],
    }


class NonlinearProofArchive:
    """Flush every exact producer event before acknowledging its sink call.

    The writer retains counters and rolling identities, never the witnesses.
    Closing publishes the compressed raw identity and the reusable lazy view.
    """

    def __init__(self, path, *, maximum_entry_bytes=MAXIMUM_ENTRY_BYTES):
        """Create a new archive file for writing; an existing file is not overwritten.

        Inputs:
            path: archive path; a ``.zst`` suffix selects a checksummed Zstd frame,
                any other suffix gzip.
            maximum_entry_bytes: largest permitted encoded entry, from 1 up to
                ``MAXIMUM_ENTRY_BYTES``.
        Outputs:
            Creates path exclusively. Raises ValueError for an invalid byte budget,
            FileExistsError if path exists, ImportError if Zstd is needed but missing.
        """
        self.path = Path(path).resolve()
        if (
            isinstance(maximum_entry_bytes, bool)
            or not isinstance(maximum_entry_bytes, int)
            or not 1 <= maximum_entry_bytes <= MAXIMUM_ENTRY_BYTES
        ):
            raise ValueError(
                "Proof archive requires a positive finite entry byte budget"
            )
        self.maximum_entry_bytes = maximum_entry_bytes
        self._raw = None
        self._compression = None
        if self.path.suffix.lower() == ".zst":
            zstd = _zstandard()
            parameters = zstd.ZstdCompressionParameters.from_level(
                3,
                window_log=27,
                enable_ldm=True,
                threads=0,
                write_checksum=True,
                write_content_size=False,
            )
            self._raw = self.path.open("xb")
            try:
                compressor = zstd.ZstdCompressor(compression_params=parameters)
                binary = compressor.stream_writer(self._raw, closefd=False)
                # Match gzip.open(..., 'xt', encoding='utf-8'): on Windows this
                # preserves the existing CRLF bytes as well as the exact JSON.
                self.stream = io.TextIOWrapper(binary, encoding="utf-8")
            except BaseException:
                self._raw.close()
                raise
            self._compression = {
                "codec": "zstd",
                "python_zstandard": zstd.__version__,
                "libzstd": list(zstd.ZSTD_VERSION),
                "backend": zstd.backend,
                "level": 3,
                "window_log": 27,
                "window_bytes": ZSTD_WINDOW_BYTES,
                "long_distance_matching": True,
                "checksum": True,
                "content_size": False,
                "threads": 0,
                "event_flush": "FLUSH_BLOCK",
            }
        else:
            self.stream = gzip.open(self.path, "xt", encoding="utf-8", compresslevel=3)  # noqa: SIM115 - the object owns the file and closes it
        self.entries = self.holds = 0
        self.kinds, self.closed = {}, False
        self._rolling = hashlib.sha256()
        self._source = None

    @classmethod
    def continue_from(cls, path, position):
        """Reopen an interrupted archive after its first recorded entries.

        A Zstd frame cannot be extended by another process, so the recorded prefix is
        written again into a new single frame. The interrupted file is kept beside it
        as ``<name>.interrupted`` and stays the source if this step is itself
        interrupted. Call ``discard_interrupted`` once the run can continue.

        Inputs:
            path: archive path of the interrupted run.
            position: value of ``position()`` recorded by the interrupted process.
        Outputs:
            Returns an open archive holding exactly the recorded entries. Later
            entries of the interrupted file are not copied. Raises ValueError when the
            prefix is unreadable, incomplete or differs from the recorded identities;
            the interrupted file then has its own name again.
        """
        path = Path(path).resolve()
        interrupted = path.with_name(path.name + ".interrupted")
        if interrupted.exists():
            path.unlink(missing_ok=True)
        else:
            path.replace(interrupted)
        archive = cls(path)
        try:
            archive._copy_prefix(interrupted, position)
        except BaseException:
            archive.stream.close()
            archive._raw.close()
            interrupted.replace(path)
            raise
        path.with_name(path.name + ".manifest.json").unlink(missing_ok=True)
        return archive

    def discard_interrupted(self):
        """Delete the interrupted file that ``continue_from`` kept beside this one."""
        self.path.with_name(self.path.name + ".interrupted").unlink()

    def _copy_prefix(self, source, position):
        """Copy the recorded entries of an unfinished Zstd archive into this one.

        Inputs:
            source: interrupted archive file. Bytes after the recorded length are not
                read, so they may be damaged.
            position: recorded length, counters and rolling payload identity.
        Outputs:
            Writes the entries, restores the counters and fsyncs once. Raises
            ValueError if an entry is damaged, missing or out of order, or if the
            rolling identity of the copied entries differs from the recorded one.
        """
        lines = _recorded_entries(source, position["bytes"], self.maximum_entry_bytes)
        for sequence in range(position["entries"]):
            line = next(lines, b"")
            header = _ENTRY_HEADER.match(line)
            if header is None or int(header["sequence"]) != sequence:
                raise ValueError(
                    "Interrupted nonlinear archive does not hold its recorded entries"
                )
            self.stream.write(line.rstrip(b"\r\n").decode("ascii"))
            self.stream.write("\n")
            self.stream.flush()
            self._rolling.update(header["identity"])
        self.entries = position["entries"]
        self.holds = position["completed_holds"]
        self.kinds = dict(position["event_kinds"])
        if {**self.position(), "bytes": position["bytes"]} != position:
            raise ValueError(
                "Interrupted nonlinear archive differs from its recorded identities"
            )

    def position(self):
        """Flush the archive and return its length (bytes), counters and identity."""
        self.flush()
        return {
            "bytes": self.path.stat().st_size,
            "entries": self.entries,
            "completed_holds": self.holds,
            "event_kinds": dict(self.kinds),
            "payload_identities_sha256": self._rolling.hexdigest(),
        }

    def __enter__(self):
        """Return the archive for use as a context manager."""
        return self

    def __exit__(self, *_args):
        """Close the archive on leaving the context."""
        self.close()

    def append(self, payload):
        """Write one payload as a numbered, hashed JSONL entry and flush it to disk.

        The payload is written in its canonical form, so its identity is the SHA-256 of
        the written text.

        Inputs:
            payload: producer dictionary; its kind comes from ``archive_event_kind``,
                else ``kind``, else "APPLIED_HOLD_COMPLETE" if it has a ``record``,
                else "WITNESS". It may contain objects with a ``record_json`` text.
        Outputs:
            Returns the payload's semantic SHA-256 and updates the entry, kind, hold and
            rolling-identity counters. Raises ValueError if the archive is closed, the
            payload is not a dictionary, a completed-hold payload lacks a dictionary
            ``record``, or the encoded entry exceeds the byte budget (checked before
            anything is written).
        """
        if self.closed or not isinstance(payload, dict):
            raise ValueError(
                "Proof archive needs an open writer and a complete producer dictionary"
            )
        text = semantic_text(payload)
        identity = text_digest(text)
        kind = payload.get(
            "archive_event_kind",
            payload.get(
                "kind", "APPLIED_HOLD_COMPLETE" if "record" in payload else "WITNESS"
            ),
        )
        if kind == "APPLIED_HOLD_COMPLETE" and not isinstance(
            payload.get("record"), dict
        ):
            raise ValueError(
                "Completed hold archive event lacks its full admitted record"
            )
        header = (
            f'{{"schema":"{SCHEMA}","sequence":{self.entries},'
            f'"payload_sha256":"{identity}","payload":'
        )
        # The canonical text is ASCII, so characters count bytes. TextIOWrapper's
        # default newline translates the final '\n' by os.linesep.
        if len(header) + len(text) + len("}" + os.linesep) > self.maximum_entry_bytes:
            raise ValueError(
                "Nonlinear archive entry exceeds the finite reader byte budget before acknowledgement"
            )
        for part in (header, text, "}\n"):
            self.stream.write(part)
        self.flush()
        self.entries += 1
        self.kinds[kind] = self.kinds.get(kind, 0) + 1
        if kind == "APPLIED_HOLD_COMPLETE":
            self.holds += 1
        self._rolling.update(identity.encode("ascii"))
        return identity

    def flush(self):
        """Flush buffered entries and fsync the archive file; no-op once closed."""
        if not self.closed:
            # Text flush calls the Zstd writer's FLUSH_BLOCK (not FLUSH_FRAME),
            # retaining prior history while making this event decodable.
            self.stream.flush()
            if self._raw is not None:
                self._raw.flush()
                os.fsync(self._raw.fileno())
            else:
                os.fsync(self.stream.buffer.fileobj.fileno())

    def close(self):
        """Finish the archive, write its manifest, and return a NonlinearHoldArchive.

        Outputs:
            Closes and fsyncs the file, writes ``<archive name>.manifest.json`` with the
            raw SHA-256, entry and hold counts, event kinds and rolling identity, and
            returns a hold view bound to those values. Repeated calls return the same
            view.
        """
        if self.closed:
            return self._source
        self.stream.close()
        if self._raw is not None:
            # Closing text/binary writes the final checksummed frame.  Finish
            # durability before releasing the large compressor context.
            self._raw.flush()
            os.fsync(self._raw.fileno())
            self._raw.close()
            self._raw = self.stream = None
        else:
            with self.path.open("ab") as durable:
                durable.flush()
                os.fsync(durable.fileno())
        self.closed = True
        record = {
            "schema": SCHEMA,
            "raw_sha256": file_digest(self.path),
            "entries": self.entries,
            "completed_holds": self.holds,
            "event_kinds": self.kinds,
            "payload_identities_sha256": self._rolling.hexdigest(),
            "scope": "Exact streamed producer witnesses and actual hold/failure events; not a new proof or fabricated execution",
        }
        if self._compression is not None:
            record["compression"] = self._compression
        manifest = self.path.with_name(self.path.name + ".manifest.json")
        temporary = manifest.with_name(manifest.name + ".tmp")
        temporary.write_text(
            json.dumps(record, allow_nan=False, indent=2) + "\n", encoding="utf-8"
        )
        temporary.replace(manifest)
        self._source = NonlinearHoldArchive(
            self.path,
            expected_sha256=record["raw_sha256"],
            expected_holds=self.holds,
            expected_entries=self.entries,
            expected_payload_ids_sha256=self._rolling.hexdigest(),
            maximum_entry_bytes=self.maximum_entry_bytes,
        )
        return self._source


class NonlinearHoldArchive:
    """Reopen and verify a closed archive on every complete lazy iteration."""

    def __init__(
        self,
        path,
        *,
        expected_sha256,
        expected_holds,
        expected_entries=None,
        expected_payload_ids_sha256=None,
        maximum_entry_bytes=MAXIMUM_ENTRY_BYTES,
    ):
        """Bind a closed archive file to its expected digest and counts.

        Inputs:
            path: closed archive file.
            expected_sha256: 64-character SHA-256 of the raw file.
            expected_holds: number of completed holds.
            expected_entries, expected_payload_ids_sha256: optional entry count and
                rolling payload-identity digest checked during iteration.
            maximum_entry_bytes: largest permitted line length.
        Outputs:
            Sets ``identity`` from these values. Raises ValueError when the digest has
            the wrong length, a count or budget is invalid, or the file's SHA-256
            differs.
        """
        self.path, self.raw_sha256 = Path(path).resolve(), str(expected_sha256)
        self.count, self.entries = int(expected_holds), expected_entries
        self.payload_ids_sha256 = expected_payload_ids_sha256
        self.maximum_entry_bytes = int(maximum_entry_bytes)
        if (
            len(self.raw_sha256) != 64
            or self.count < 0
            or self.maximum_entry_bytes < 1
            or file_digest(self.path) != self.raw_sha256
        ):
            raise ValueError(
                "Closed nonlinear archive source identity or count is invalid"
            )
        self.identity = semantic_sha256(
            {
                "schema": SCHEMA,
                "raw_sha256": self.raw_sha256,
                "completed_holds": self.count,
                "entries": self.entries,
                "payload_ids_sha256": self.payload_ids_sha256,
            }
        )

    def __len__(self):
        """Return the expected number of completed holds."""
        return self.count

    def as_dict(self):
        """Return the archive path, digest, counts, identity and method name."""
        return {
            "path": str(self.path),
            "raw_sha256": self.raw_sha256,
            "completed_holds": self.count,
            "entries": self.entries,
            "identity": self.identity,
            "method": "source-bound-reiterable-streaming-full-hold-view-v1",
        }

    @staticmethod
    def _identifies(identity, line, payload):
        """Return whether an identity is the digest of the payload of an entry line.

        The written payload text is hashed first. Archives from before the payload was
        written in canonical form need the parsed payload encoded again.
        """
        header = _ENTRY_HEADER.match(line)
        if header is not None:
            written = memoryview(line.rstrip(b"\r\n"))[header.end() : -1]
            if hashlib.sha256(written).hexdigest() == identity:
                return True
        return semantic_sha256(payload, fast=True) == identity

    def __iter__(self):
        """Re-read and verify the archive, yielding each completed hold record in order.

        Raises ValueError if the file hash differs before or after reading, a line is
        truncated or oversized, an entry's schema, sequence or payload hash is wrong, a
        staged witness is missing, mismatched or out of order, an assumption violation
        is present, or the hold, entry or rolling-identity totals differ from those
        expected. Records are yielded as they pass, so errors can occur after
        some have been yielded.
        """
        if file_digest(self.path) != self.raw_sha256:
            raise ValueError("Nonlinear archive changed before accounting")
        entries = holds = 0
        pending = None
        rolling = hashlib.sha256()
        with _open_archive_binary(self.path) as stream:
            while True:
                line = stream.readline(self.maximum_entry_bytes + 1)
                if not line:
                    break
                if len(line) > self.maximum_entry_bytes or not line.endswith(b"\n"):
                    raise ValueError(
                        "Nonlinear archive entry is truncated or exceeds the finite reader budget"
                    )
                entry = json.loads(line)
                payload = entry["payload"]
                if (
                    entry.get("schema") != SCHEMA
                    or entry.get("sequence") != entries
                    or not self._identifies(entry["payload_sha256"], line, payload)
                ):
                    raise ValueError(
                        "Nonlinear archive entry identity or exact ordering changed"
                    )
                rolling.update(entry["payload_sha256"].encode("ascii"))
                entries += 1
                kind = payload.get(
                    "archive_event_kind",
                    payload.get(
                        "kind",
                        "APPLIED_HOLD_COMPLETE" if "record" in payload else "WITNESS",
                    ),
                )
                if kind == "ADMITTED_BEFORE_MOTION":
                    from orbexa.common.serialization import (
                        fingerprint as staged_fingerprint,
                    )

                    staged = payload["record"]
                    identity = payload["staged_identity"]
                    if (
                        pending is not None
                        or identity != staged["staged_identity"]
                        or staged_fingerprint(
                            {
                                key: value
                                for key, value in staged.items()
                                if key != "staged_identity"
                            }
                        )
                        != identity
                    ):
                        raise ValueError(
                            "Nonlinear staged witness identity or ordering changed"
                        )
                    pending = (
                        identity,
                        staged["decision"]["identity"],
                        staged["exact_start"],
                        staged["exact_end"],
                    )
                if kind == "ASSUMPTION_VIOLATION":
                    raise ValueError(
                        "Nonlinear archive retains an assumption violation; successful continuation is unauthorized"
                    )
                if kind == "APPLIED_HOLD_COMPLETE":
                    record = payload["record"]
                    identity = payload.get("staged_identity")
                    if identity is not None:
                        expected = (
                            identity,
                            record["decision"]["identity"],
                            record["exact_start"],
                            record["exact_end"],
                        )
                        if (
                            pending != expected
                            or record.get("staged_identity") != identity
                        ):
                            raise ValueError(
                                "Completed nonlinear hold lacks its matching preceding staged witness"
                            )
                    elif pending is not None:
                        raise ValueError(
                            "Completed nonlinear hold lost its staged witness identity"
                        )
                    pending = None
                    holds += 1
                    yield record
        if (
            pending is not None
            or holds != self.count
            or (self.entries is not None and entries != self.entries)
            or (
                self.payload_ids_sha256 is not None
                and rolling.hexdigest() != self.payload_ids_sha256
            )
            or file_digest(self.path) != self.raw_sha256
        ):
            raise ValueError(
                "Nonlinear archive complete count, ordering or raw source identity changed"
            )
