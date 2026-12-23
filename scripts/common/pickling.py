"""pickling.py: Pickling of trusted project records with named process-bound objects.

Pickle runs code when it loads, so these records come only from this project's own
processes. They are not a network or exchange format.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import copyreg
import pickle
from types import MappingProxyType


def _mapping_proxy(value):
    """Return a read-only mapping proxy of value."""
    return MappingProxyType(value)


def _reduce_mapping_proxy(value):
    """Return the reconstruction of a read-only mapping from a plain copy."""
    return _mapping_proxy, (dict(value),)


class RecordPickler(pickle.Pickler):
    """Protocol 5 pickler that keeps read-only mappings read-only.

    Objects named in ``owners`` belong to one process, such as an open archive or a
    lock holder. They are stored by name only. A closure or any other object that
    pickle cannot import again still raises.
    """

    def __init__(self, stream, owners=None):
        """Bind the output stream and the process-bound objects.

        Inputs:
            stream: writable binary stream.
            owners: optional mapping from a stable name to a live object.
        """
        super().__init__(stream, protocol=5)
        self.dispatch_table = copyreg.dispatch_table.copy()
        self.dispatch_table[MappingProxyType] = _reduce_mapping_proxy
        self._names = {id(value): name for name, value in (owners or {}).items()}

    def persistent_id(self, value):
        """Return the name of a process-bound object, or None to pickle its value."""
        return self._names.get(id(value))


class RecordUnpickler(pickle.Unpickler):
    """Unpickler that puts this process's objects in place of the stored names."""

    def __init__(self, stream, owners=None):
        """Bind the input stream and the objects that replace stored names.

        Inputs:
            stream: readable binary stream written by RecordPickler.
            owners: mapping with every name the pickler was given.
        """
        super().__init__(stream)
        self._owners = dict(owners or {})

    def persistent_load(self, name):
        """Return the object registered under name; raise UnpicklingError if absent."""
        try:
            return self._owners[name]
        except KeyError:
            raise pickle.UnpicklingError(
                "No process-bound object was supplied for " + repr(name)
            ) from None
