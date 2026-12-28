"""journal.py: Durable publication of the events of each hold.

Publication must return before the coordinator acknowledges a completed hold.
Recorder callbacks happen afterward, preserving evidence if a callback fails.

Copyright: Aaron John Sabu
"""

from __future__ import annotations


class ExecutionJournal:
    """Pass archive events of a run to a sink."""

    def __init__(self, sink=None):
        """Store the optional event sink.

        Inputs:
            sink: callable taking one event dictionary, which can hold certificate
                objects that ``canonical_json`` writes, or None to drop the events.
        """
        self.sink = sink

    def publish(
        self,
        kind,
        record,
        *,
        target=None,
        flows=None,
        nominal=None,
        navigation_flows=None,
        successor_witnesses=None,
    ):
        """Build one archive event and pass it to the sink.

        The sink finishes its durable write before it returns, and its exceptions
        propagate.

        Inputs:
            kind: value stored as ``archive_event_kind``.
            record: hold record; its ``staged_identity`` is copied into the event.
            target, flows, nominal, navigation_flows, successor_witnesses: stored in
                the event; the last four default to empty dictionaries.
        """
        if self.sink is None:
            return
        self.sink(
            {
                "archive_event_kind": kind,
                "staged_identity": record.get("staged_identity"),
                "record": record,
                "target": target,
                "flows": {} if flows is None else flows,
                "nominal": {} if nominal is None else nominal,
                "navigation_flows": {}
                if navigation_flows is None
                else navigation_flows,
                "successor_witnesses": {}
                if successor_witnesses is None
                else successor_witnesses,
            }
        )
