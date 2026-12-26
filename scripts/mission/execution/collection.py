"""collection.py: Garbage collections of a flight that computes its feedback in time.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import gc


class CollectionPause:
    """Let no garbage collection fall into the computation of a command.

    Python examines its live objects from time to time to find cycles of objects that
    nothing uses. With the state of a mission this takes up to half a second. Other
    objects are freed at once without it. An update leaves only a few hundred objects in
    such cycles, so they can stay in memory until the pause ends.
    """

    def __init__(self):
        """Start the pause."""
        self._enabled = gc.isenabled()
        gc.disable()

    def close(self):
        """End the pause; collections run again if they did before."""
        if self._enabled:
            gc.enable()
