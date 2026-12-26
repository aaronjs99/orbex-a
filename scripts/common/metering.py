"""metering.py: How a fleet computation names the spacecraft that a part of it serves.

A computation enters ``meter.own(member)`` for the work that only one spacecraft needs,
and that uses only data of this spacecraft and shared data. The object may measure this
work. All other work is shared.

Copyright: Aaron John Sabu
"""

from contextlib import nullcontext


class Unmetered:
    """Measure nothing."""

    _context = nullcontext()

    def own(self, member):
        """Return a context for the work of one spacecraft; None is shared work."""
        return self._context


unmetered = Unmetered()
