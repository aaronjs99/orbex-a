"""stages.py: Computing time of the stages of an update and of the command of each hold.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import math
import time
from contextlib import contextmanager

# What a spacecraft must compute between two holds: estimation, proofs and the command.
# Only the next plan uses the result of IDENTIFICATION, so it is not a part of this.
FEEDBACK = frozenset(
    {
        "UPDATE_START",
        "PRE_ADMISSION",
        "BLACKOUT_OBSERVATION_PREFLIGHT",
        "NAVIGATION_UPDATE",
        "RUNTIME_COMMIT",
        "CONTROLLER_STATE_UPDATE",
        "MEMBERSHIP",
        "TERMINAL_CHECK",
        "MEMORY_COLLECTION",
    }
)


class CommandSchedule:
    """Compare the computing time of every command with the time that a flight allows.

    The computation of a command begins when the previous one has ended, but not before
    its last measurements arrive, which is ``allowance_s`` before the hold starts. It must
    end when the hold starts. A late computation delays the next one.
    """

    def __init__(self, allowance_s):
        """Start without a command; ``allowance_s`` is positive (s)."""
        self.allowance_s, self._ready_s = allowance_s, -math.inf

    def margin_s(self, start_s, work_s):
        """Return how long before its hold a command is ready (s); negative is late.

        Inputs: ``start_s`` is the physical time at which the hold starts and ``work_s``
        the computing time since the previous command.
        """
        begin = max(self._ready_s, start_s - self.allowance_s)
        self._ready_s = begin + work_s
        return start_s - self._ready_s


class StageClock:
    """Charge the wall time of one update to the stages that it passes through.

    ``stage`` names the current stage. ``wall_s`` holds the time of each stage (s) since
    the last restart. ``holds_s`` holds the feedback time of each hold (s): the time in
    the stages of ``FEEDBACK``, without the simulated motion and the storage of records.
    ``margins_s`` holds the margin of each command in the ``CommandSchedule`` (s).
    """

    def __init__(self, allowance_s=0.0):
        """Start in the stage IDLE; without an allowance no schedule is kept."""
        self._schedule = CommandSchedule(allowance_s) if allowance_s else None
        self._work_s = 0.0
        self.restart("IDLE")

    def restart(self, stage):
        """Forget the recorded times and begin a stage."""
        self.stage, self.wall_s, self.holds_s, self.margins_s = stage, {}, [], []
        self._since = time.perf_counter()

    def enter(self, stage):
        """End the current stage and begin another one."""
        now = time.perf_counter()
        spent = now - self._since
        self.wall_s[self.stage] = self.wall_s.get(self.stage, 0.0) + spent
        if self.stage in FEEDBACK:
            self._work_s += spent
        self.stage, self._since = stage, now

    def command(self, start_s, stage):
        """End the computation of a command and begin another stage.

        Inputs: ``start_s`` is the physical time at which its hold starts (s).
        """
        self.enter(stage)
        if self._schedule is not None:
            self.margins_s.append(self._schedule.margin_s(start_s, self._work_s))
        self._work_s = 0.0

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
            "late_commands": sum(margin < 0 for margin in self.margins_s)
            if self.margins_s
            else None,
            "least_command_margin_s": min(self.margins_s, default=None),
        }

    def _feedback_s(self):
        """Return the time in the feedback stages so far (s)."""
        return sum(self.wall_s.get(stage, 0.0) for stage in FEEDBACK)
