"""contracts.py: Shared exact-value contracts and implementation identity for completion.

These helpers do not import the lifecycle, journal, or physical adapters.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copy
import re
from fractions import Fraction
from math import isqrt

import numpy as np
from orbexa.common.intervals import IntervalBox
from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import digest, file_digest, fingerprint
from orbexa.control.fallback.refuge import fingerprint as exact_fingerprint

_COMPLETION_SOURCES = (
    "common/layout.py",
    "mission/approach/physical",
    "mission/attached",
    "mission/contact",
    "mission/lifecycle",
)


def nonlinear_completion_source_identity():
    """Return the SHA-256 identity of the source that carries out the completion.

    It covers every Python file of the modules and packages in
    ``_COMPLETION_SOURCES``. Modules shared with the approach, such as the models,
    proofs and controllers, are not part of it.

    Outputs:
        Dict with the schema, the SHA-256 of the whole manifest and ``files``, the
        SHA-256 of each file by its path in the package. Raises FileNotFoundError
        when a listed source is missing.
    """
    sources = [PACKAGE_ROOT / name for name in _COMPLETION_SOURCES]
    files = {
        path.relative_to(PACKAGE_ROOT).as_posix(): file_digest(path)
        for source in sources
        for path in (source.rglob("*.py") if source.is_dir() else (source,))
    }
    manifest = {
        "schema": "orbexa.nonlinear_completion_source_bundle.v1",
        "files": files,
    }
    return {
        "schema": manifest["schema"],
        "sha256": fingerprint(manifest),
        "files": files,
    }


def _require(condition, message):
    """Raise ValueError with the completion prefix when ``condition`` is false."""
    if not condition:
        raise ValueError("Nonlinear completion: " + message)


def _identity(value, label):
    """Return ``value`` when it is a 64-hex-digit SHA-256 string.

    Raises ValueError naming ``label`` otherwise.
    """
    _require(
        isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value) is not None,
        label + " must be a retained SHA-256 identity",
    )
    return value


def _pairs(value, ids, label):
    """Return a dict from a mapping or pair sequence naming exactly ``ids``.

    Raises ValueError naming ``label`` when the keys differ from ``ids``.
    """
    items = tuple(value.items()) if isinstance(value, dict) else tuple(value)
    _require(
        len(items) == len(ids) and {key for key, _ in items} == set(ids),
        label + " must name the exact fleet",
    )
    return dict(items)


def _box(value, dimension):
    """Return the IntervalBox of a saved record with the given dimension.

    Uses exact_lower and exact_upper when present, else lower and upper. When
    exact bounds are present, the display form must digest-match the record.
    Raises ValueError for a non-dict, wrong dimension or disagreeing bounds.
    """
    _require(isinstance(value, dict), "an exact saved interval box is required")
    result = IntervalBox(
        value.get("exact_lower", value.get("lower")),
        value.get("exact_upper", value.get("upper")),
    )
    _require(result.dimension == dimension, "saved interval has the wrong dimension")
    if "exact_lower" in value:
        _require(
            digest(result.as_dict()) == digest(value),
            "saved exact and display interval bounds disagree",
        )
    return result


def _sqrt_upper(value, bits=128):
    """Return a Fraction not below sqrt(value), rounded up to a multiple of
    2**-bits.
    """
    scale = 1 << bits
    numerator = isqrt(value.numerator * scale * scale // value.denominator)
    if numerator * numerator * value.denominator < value.numerator * scale * scale:
        numerator += 1
    return Fraction(numerator, scale)


def _outward_float(value: Fraction) -> float:
    """Return the float at or above the exact Fraction ``value``.

    Raises ValueError when the value is outside the range of finite floats.
    """
    try:
        number = float(value)
    except OverflowError:
        number = np.inf
    if np.isfinite(number) and Fraction(number) < value:
        number = float(np.nextafter(number, np.inf))
    if not np.isfinite(number):
        raise ValueError(
            "Physical accounting bound cannot be represented by a finite float"
        )
    return number


def _dyadic_upper(value, bits=128):
    """Return ``value`` rounded up to a multiple of 2**-bits as a Fraction."""
    scale = 1 << bits
    return Fraction(-(-value.numerator * scale // value.denominator), scale)


def _compact_hold(record):
    """Return the compact projection of a full hold record.

    Drops the decision geometry, replacing it with its fingerprint as
    geometry_id, and replaces the runtime commit with its status and remaining
    fuel.
    """
    result = {
        key: copy.deepcopy(value)
        for key, value in record.items()
        if key not in ("decision", "runtime_commit")
    }
    decision, commit = record["decision"], record["runtime_commit"]
    result["decision"] = {
        key: copy.deepcopy(value)
        for key, value in decision.items()
        if key != "geometry"
    }
    result["geometry_id"] = (
        None
        if decision.get("geometry") is None
        else exact_fingerprint(decision["geometry"])
    )
    result["runtime_commit_status"], result["remaining_fuel"] = (
        commit["status"],
        copy.deepcopy(commit["remaining_fuel"]),
    )
    return result
