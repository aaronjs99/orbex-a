"""stages.py: Wall time that an update spends in each stage of its execution.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import time
from contextlib import contextmanager

# What a spacecraft must compute between two holds: estimation, proofs and the command.
FEEDBACK = frozenset(
    {
        "PRE_ADMISSION",
        "BLACKOUT_OBSERVATION_PREFLIGHT",
        "NAVIGATION_UPDATE",
        "RUNTIME_COMMIT",
        "CONTROLLER_STATE_UPDATE",
        "MEMBERSHIP",
        "TERMINAL_CHECK",
    }
)


class StageClock:
    """Charge the wall time of one update to the stages that it passes through.

    ``stage`` names the current stage. ``wall_s`` holds the time of each stage (s) since
    the last restart. ``holds_s`` holds the feedback time of each hold (s): the time in
    the stages of ``FEEDBACK``, without the simulated motion and the storage of records.
    """

    def __init__(self):
        """Start in the stage IDLE."""
        self.restart("IDLE")

    def restart(self, stage):
        """Forget the recorded times and begin a stage."""
        self.stage, self.wall_s, self.holds_s = stage, {}, []
        self._since = time.perf_counter()

    def enter(self, stage):
        """End the current stage and begin another one."""
        now = time.perf_counter()
        self.wall_s[self.stage] = self.wall_s.get(self.stage, 0.0) + now - self._since
        self.stage, self._since = stage, now

    @contextmanager
    def during(self, stage):
        """Charge a part of the current stage to another stage."""
        outer = self.stage
        self.enter(stage)
        try:
            yield
        finally:
            self.enter(outer)

    def complete_hold(self):
        """End a hold and keep its feedback time."""
        self.enter("HOLD_COMPLETE")
        self.holds_s.append(self._feedback_s() - sum(self.holds_s))

    def record(self):
        """Return the times (s) of the update for its JSON record."""
        self.enter(self.stage)
        return {
            "stage_wall_s": dict(self.wall_s),
            "feedback_wall_s": self._feedback_s(),
            "holds": len(self.holds_s),
            "longest_hold_feedback_wall_s": max(self.holds_s, default=None),
        }

    def _feedback_s(self):
        """Return the time in the feedback stages so far (s)."""
        return sum(self.wall_s.get(stage, 0.0) for stage in FEEDBACK)
