"""equity.py: Measures of how evenly a burden is shared among agents.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import numpy as np


def burden_equity(values) -> dict:
    """Return sharing measures of non-negative per-agent burdens.

    Inputs: ``values`` is a nonempty sequence of finite non-negative numbers
    in one unit, such as route lengths (m) or fuel debits (kg).
    Outputs: ``total``, ``largest`` and ``spread`` (largest minus smallest) in
    that unit, and ``jain_index``, which is ``(sum x)^2 / (n sum x^2)``: 1 when
    every agent carries the same burden and ``1 / n`` when one agent carries
    all of it. The index is 1 when every burden is zero. Raises ValueError for
    an empty, non-finite or negative input.
    """
    burdens = np.asarray(values, dtype=float)
    if (
        burdens.ndim != 1
        or not len(burdens)
        or not np.all(np.isfinite(burdens))
        or np.any(burdens < 0)
    ):
        raise ValueError("Burdens must be a nonempty finite non-negative list")
    squares = float((burdens**2).sum())
    return {
        "total": float(burdens.sum()),
        "largest": float(burdens.max()),
        "spread": float(burdens.max() - burdens.min()),
        "jain_index": 1.0
        if squares == 0.0
        else float(burdens.sum() ** 2 / (len(burdens) * squares)),
    }
