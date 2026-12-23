"""records.py: Live mission records and the part of them that a client still lacks.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from bisect import bisect_right

from orbexa.evidence.projections.studio import StudioRows


class LiveRecords:
    """Projection and lifecycle of the current job, with the revision of each change.

    The session owner makes every call under its lock. Recorded samples are replaced,
    never edited, and a reply gets its own lists, so it stays valid after the lock is
    released.
    """

    def __init__(self):
        """Start without a projection and without a lifecycle at revision 0."""
        self.projection = self.lifecycle = None
        self._projection_revision = self._lifecycle_revision = 0
        self._sample_revisions, self._target = [], {}

    def update(self, changes, revision):
        """Store the record fields of a state change that gets a revision.

        Inputs:
            changes: may hold ``projection`` or ``projection_rows``, and
                ``lifecycle``; these fields are removed from it.
            revision: revision of the state change.
        """
        if "projection" in changes:
            self.projection = changes.pop("projection")
            count = 0 if self.projection is None else len(self.projection["q"])
            self._projection_revision, self._target = revision, {}
            self._sample_revisions = [revision] * count
        if "projection_rows" in changes:
            rows = changes.pop("projection_rows")
            StudioRows.put(self.projection, rows)
            start, count = rows["start"], len(self.projection["q"])
            self._sample_revisions[start:] = [revision] * (count - start)
            self._target = self._target | rows["target"]
        if "lifecycle" in changes:
            self.lifecycle = changes.pop("lifecycle")
            self._lifecycle_revision = revision

    def since(self, after):
        """Return the record fields that changed after a client's revision.

        Inputs:
            after: revision that the client holds, or None for a client without one.
        Outputs:
            ``projection`` when the whole record is new to the client, else
            ``projection_rows`` when samples were added, and ``lifecycle`` when it
            changed. A client without a revision gets both whole records.
        """
        fields = {}
        if after is None or self._lifecycle_revision > after:
            fields["lifecycle"] = self.lifecycle
        whole = after is None or self._projection_revision > after
        if whole and self.projection is None:
            return fields | {"projection": None}
        start = 0 if whole else bisect_right(self._sample_revisions, after)
        if not whole and start == len(self._sample_revisions):
            return fields
        rows = StudioRows.cut(self.projection, start, self._target)
        if not whole:
            return fields | {"projection_rows": rows}
        tracks = [
            track | samples
            for track, samples in zip(self.projection["tracks"], rows["tracks"])
        ]
        return fields | {
            "projection": self.projection | rows["samples"] | {"tracks": tracks}
        }
