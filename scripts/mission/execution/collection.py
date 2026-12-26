"""collection.py: Garbage collections of a flight that computes its feedback in time.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import gc


class UpdateCollections:
    """Examine only the new objects of each update instead of the whole memory.

    Python examines all live objects from time to time, which takes up to half a second
    with the state of a mission and falls into the computation of any command. While
    this object is open, no such collection starts. Each update examines the objects
    that it created, and those that stay are not examined again. A cycle of objects that
    becomes free after its own update keeps its memory until ``close``.
    """

    def __init__(self):
        """Stop the automatic collections of the oldest objects."""
        self._thresholds = gc.get_threshold()
        gc.set_threshold(*self._thresholds[:2], 1_000_000)
        self.end_update()

    @staticmethod
    def end_update():
        """Free the unreachable new objects and exclude the others from now on."""
        gc.collect()
        gc.freeze()

    def close(self):
        """Return to the automatic collections of all objects."""
        gc.unfreeze()
        gc.set_threshold(*self._thresholds)
