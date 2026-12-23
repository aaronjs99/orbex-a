"""host.py: Tell a failure of the computer from an outcome of the mission.

Copyright: Aaron John Sabu
"""

from __future__ import annotations


class HostError:
    """Find the failure of the computer, such as a full disk, behind an exception."""

    def __call__(self, error):
        """Return the OSError or MemoryError in the chain of causes, or None.

        TimeoutError does not count. It is an OSError subclass, but this package uses
        it for a proof service that ran out of time.
        """
        while error is not None:
            if isinstance(error, (OSError, MemoryError)) and not isinstance(
                error, TimeoutError
            ):
                return error
            error = error.__cause__
        return None


host_error = HostError()
