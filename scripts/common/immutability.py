"""immutability.py: Base class for objects whose attributes are assigned once.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from functools import cached_property


class WriteOnce:
    """Refuse a second assignment to any attribute.

    A plan, proof provider or geometry declaration built on this base keeps the
    values it was admitted with, so its identity is computed once and does not have to
    be checked again before each use. A cached property still stores the value it
    computes, but no value can be assigned to it.
    """

    def __setattr__(self, name, value):
        """Set an attribute that has no value yet; raise AttributeError otherwise."""
        declared = getattr(type(self), name, None)
        if name in self.__dict__ or isinstance(declared, cached_property):
            raise AttributeError(
                f"{type(self).__name__}.{name} is fixed after construction"
            )
        super().__setattr__(name, value)

    def __delattr__(self, name):
        """Raise AttributeError; an assigned attribute is never removed."""
        raise AttributeError(
            f"{type(self).__name__}.{name} is fixed after construction"
        )
