"""serialization.py: Canonical JSON text and SHA-256 digests of records and files.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, is_dataclass
from functools import cached_property
from itertools import chain, zip_longest
from pathlib import Path

import numpy as np


def plain(value):
    """Convert a value to JSON-compatible builtins.

    Dataclasses go through ``asdict``, arrays through ``tolist``, NumPy scalars
    through ``item``, dictionary keys become strings, tuples and lists become
    lists and paths become strings. Any other value is returned unchanged.
    """
    if is_dataclass(value):
        return plain(asdict(value))
    if isinstance(value, np.ndarray):
        return plain(value.tolist())
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {str(key): plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(item) for item in value]
    if isinstance(value, Path):
        return str(value)
    return value


class _CanonicalJson:
    """Encode a value as ASCII JSON with sorted keys, compact separators and no NaN.

    An object with a ``record_json`` text is written as that text. A certificate is
    therefore encoded once, however many records and archive entries contain it.
    """

    _placeholder = "\x00"

    def __call__(self, value, *, default=None):
        """Return the canonical JSON text of a value.

        Inputs:
            value: JSON builtins and objects with a ``record_json`` text.
            default: conversion of every other object, as in ``json.dumps``.
        Outputs:
            Raises TypeError for an object that neither rule covers and ValueError
            for a non-finite float or a string equal to the placeholder.
        """
        finished = []

        def insert(item):
            """Set a finished text aside and return the placeholder in its place."""
            text = getattr(item, "record_json", None)
            if text is not None:
                finished.append(text)
                return self._placeholder
            if default is None:
                raise TypeError(
                    f"Object of type {type(item).__name__} is not JSON serializable"
                )
            return default(item)

        text = json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
            default=insert,
        )
        if not finished:
            return text
        between = text.split(json.dumps(self._placeholder))
        if len(between) != len(finished) + 1:
            raise ValueError("A record contains the placeholder of finished records")
        return "".join(
            chain.from_iterable(zip_longest(between, finished, fillvalue=""))
        )


canonical_json = _CanonicalJson()


@dataclass(frozen=True)
class EncodedRecord:
    """A record kept as its canonical JSON text for use in several larger records."""

    record_json: str


def text_digest(text):
    """Return the SHA-256 hex digest of a text in UTF-8."""
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


class CanonicalRecord:
    """Canonical text and SHA-256 identity of a frozen object with an ``as_dict()``.

    Both are computed once. A copy or a pickle keeps the identity but not the text,
    which the fields can rebuild.
    """

    @cached_property
    def record_json(self) -> str:
        """Return the cached canonical JSON text of the complete record."""
        return canonical_json(self.as_dict())

    @cached_property
    def fingerprint(self) -> str:
        """Return the cached SHA-256 digest of the complete record."""
        return text_digest(self.record_json)

    def __getstate__(self):
        """Return every attribute except the text."""
        return {
            name: value
            for name, value in self.__dict__.items()
            if name != "record_json"
        }


def fingerprint(record):
    """Return the SHA-256 hex digest of the canonical JSON text of a record.

    A certificate with a ``record_json`` text enters as that text. Raises ValueError
    when the record contains NaN or infinity.
    """
    return text_digest(canonical_json(record))


def digest(value):
    """Return the SHA-256 hex digest of the canonical JSON form of ``plain(value)``.

    Raises ValueError for a non-finite float.
    """
    return fingerprint(plain(value))


def file_digest(path):
    """Return the SHA-256 hex digest of the file at path, read in 1 MiB blocks."""
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()
