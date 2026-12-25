"""computations.py: Journal of finished computations that a resumed run can reuse.

The stages after the arrival advance step by step for hours. The journal appends the
result of every expensive step to one file. A later process of the same run starts
these stages again and takes the recorded results in the same order. Pickle runs code
when it loads: read only journals that your own machine wrote.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import hashlib
import io
import os
from numbers import Real
from pathlib import Path

import numpy as np
from orbexa.common.pickling import RecordPickler, RecordUnpickler
from orbexa.common.serialization import digest


class ComputationJournal:
    """Return recorded results while the calls match them, then compute and record.

    A record is an 8-byte little-endian length, the SHA-256 of the payload and the
    payload: the compressed pickle of the call identity and the result. An incomplete or
    damaged record and everything after it are dropped, and so is every record from the
    first call that differs from the recorded one.
    """

    def __init__(self, path):
        """Bind the journal file, which may hold the records of an earlier process."""
        self.path = Path(path)
        self.reused = 0
        self._replaying = self.path.is_file()
        self._offset = 0

    def __call__(self, function, *arguments, **options):
        """Return the result of a pure function, recorded or computed.

        Inputs:
            function: function or bound method without side effects.
            arguments, options: its arguments. Numbers, arrays and states identify the
                call; any other argument is identified by its type only, because the
                frozen inputs of the run fix it.
        Outputs:
            The result. A computed one is appended to the file. An exception of the
            function propagates and is not recorded. OSError propagates when the file
            cannot be written.
        """
        identity = digest(
            [
                function.__qualname__,
                [self._identity(value) for value in arguments],
                {name: self._identity(value) for name, value in options.items()},
            ]
        )
        if self._replaying:
            record, end = self._read()
            if record is not None and record[0] == identity:
                self._offset = end
                self.reused += 1
                return record[1]
            self._replaying = False
            os.truncate(self.path, self._offset)
        result = function(*arguments, **options)
        self._append((identity, result))
        return result

    def discard(self):
        """Delete the file when the run's own records hold every result."""
        self.path.unlink(missing_ok=True)

    @staticmethod
    def _identity(value):
        """Return the JSON-compatible part of a call identity for one argument."""
        if value is None or isinstance(value, (Real, np.ndarray)):
            return value
        if hasattr(value, "time_s") and hasattr(value, "to_dict"):
            return value.to_dict()
        return type(value).__qualname__

    def _read(self):
        """Return the next recorded pair and its end in the file, or None and None."""
        import zstandard

        with self.path.open("rb") as stream:
            stream.seek(self._offset)
            header = stream.read(40)
            size = int.from_bytes(header[:8], "little")
            end = self._offset + 40 + size
            # A damaged length must not ask for more memory than the file has bytes.
            if len(header) < 40 or end > self.path.stat().st_size:
                return None, None
            payload = stream.read(size)
        if hashlib.sha256(payload).digest() != header[8:]:
            return None, None
        record = RecordUnpickler(
            io.BytesIO(zstandard.ZstdDecompressor().decompress(payload))
        ).load()
        return record, end

    def _append(self, record):
        """Append one record to the file."""
        import zstandard

        stream = io.BytesIO()
        RecordPickler(stream).dump(record)
        payload = zstandard.ZstdCompressor(level=3).compress(stream.getvalue())
        with self.path.open("ab") as file:
            file.write(len(payload).to_bytes(8, "little"))
            file.write(hashlib.sha256(payload).digest())
            file.write(payload)
