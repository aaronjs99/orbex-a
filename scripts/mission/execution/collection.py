"""collection.py: Garbage collections of a flight that computes its feedback in time.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import gc


class UpdateCollections:
    """Free the cycles of unused objects between updates and never within one.

    Python examines its live objects from time to time to find such cycles. With the
    state of a mission this takes up to half a second and falls into the computation of
    any command. While this object is open, no collection starts by itself. The cycles
    come from the integrators of the simulated motion, about 9 MB per update, so a flight
    does not have them. ``end_update`` frees them, and objects that stay are not examined
    again: a cycle that becomes free after its own update keeps its memory until
    ``close``.
    """

    def __init__(self):
        """Stop the automatic collections."""
        self._enabled = gc.isenabled()
        gc.disable()
        self.end_update()

    @staticmethod
    def end_update():
        """Free the unreachable new objects and exclude the others from now on."""
        gc.collect()
        gc.freeze()

    def close(self):
        """Return to the automatic collections of all objects."""
        gc.unfreeze()
        if self._enabled:
            gc.enable()
