"""arrival.py: Deadlines of the attempts of a fleet to arrive at its docking points.

Copyright: Aaron John Sabu
"""

from __future__ import annotations


class ArrivalAttempts:
    """Fixed deadline of each attempt and the endpoints that met or missed it.

    An attempt begins when ``anchor`` fixes its deadline, and nothing moves that deadline.
    It fails when an endpoint at or after the deadline is not admissible. Another attempt
    can then begin, until ``allowed`` attempts were made. ``deadline`` and ``entry`` are
    exact anomalies (rad): the end of the present attempt and its first admissible
    endpoint. Both are None between two attempts. ``failed`` is True when the last allowed
    attempt has failed.
    """

    METHOD = "fixed-deadline-whole-set-entry-v2"

    def __init__(self, allowed):
        """Start before the first attempt."""
        self.allowed = allowed
        self.events = []
        self.deadline = self.entry = None
        self.failed = False

    @property
    def entered(self):
        """Return whether the present attempt has an entry by its deadline."""
        return (
            not self.failed and self.entry is not None and self.entry <= self.deadline
        )

    def anchor(self, update, deadline, distance_m):
        """Begin an attempt.

        Inputs: ``update`` is the index of the update that begins it, ``deadline`` its
        exact end, and ``distance_m`` the largest distance of a nominal center from its
        docking position.
        """
        self.deadline = deadline
        self.events.append(
            {
                "status": "ANCHORED",
                "update": update,
                "exact_deadline": str(deadline),
                "nominal_center_distance_to_preview_m": distance_m,
            }
        )

    def judge(self, event, admissible):
        """Judge the endpoint of an update and return whether it counts for the arrival.

        Inputs: ``event`` is the exact anomaly of the endpoint, and ``admissible`` tells
        whether the whole fleet meets the terminal limits there.
        """
        if self.deadline is None:
            return False
        if admissible and self.entry is None:
            self.entry = event
            self.events.append(
                {
                    "status": "WHOLE_SET_ENTRY",
                    "exact_q": str(event),
                    "by_deadline": event <= self.deadline,
                }
            )
        if event < self.deadline or (admissible and self.entered):
            return admissible
        self.events.append(
            {
                "status": "DEADLINE_MISSED",
                "exact_q": str(event),
                "exact_deadline": str(self.deadline),
                "whole_set_admissible": admissible,
            }
        )
        if sum(item["status"] == "ANCHORED" for item in self.events) < self.allowed:
            self.deadline = self.entry = None
        else:
            self.failed = True
        return False

    def as_dict(self):
        """Return the JSON-ready state."""
        return {
            "method": self.METHOD,
            "attempts_allowed": self.allowed,
            "exact_deadline": None if self.deadline is None else str(self.deadline),
            "first_admitted_exact_q": None if self.entry is None else str(self.entry),
            "entry_by_deadline": self.entered,
            "deadline_missed": self.failed,
            "events": self.events,
        }
