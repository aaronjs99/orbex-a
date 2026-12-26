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

    One process computes the feedback of the whole fleet. ``own`` tells which part of it
    one spacecraft needs for itself; every other part counts as shared. With a computer on
    each spacecraft, each computer repeats the shared part and computes its own part.
    ``margins_s`` holds the margin of each command in the ``CommandSchedule`` (s) for one
    computer, and ``own_margins_s`` the least margin over the spacecraft with a computer
    on each.
    """

    def __init__(self, allowance_s=0.0):
        """Start in the stage IDLE; without an allowance no schedule is kept."""
        self._allowance_s = allowance_s
        # Feedback time since the last command and the schedule of each computer.
        # None stands for the shared part and for the one computer of the fleet.
        self._work_s, self._schedules, self._member = {}, {}, None
        self.restart("IDLE")

    def restart(self, stage):
        """Forget the recorded times and begin a stage."""
        self.stage, self.wall_s, self.holds_s = stage, {}, []
        self.feedback_s, self.margins_s, self.own_margins_s = {}, [], []
        self._since = time.perf_counter()

    def enter(self, stage):
        """End the current stage and begin another one."""
        now = time.perf_counter()
        spent = now - self._since
        self.wall_s[self.stage] = self.wall_s.get(self.stage, 0.0) + spent
        if self.stage in FEEDBACK:
            for times in (self._work_s, self.feedback_s):
                times[self._member] = times.get(self._member, 0.0) + spent
        self.stage, self._since = stage, now

    @contextmanager
    def own(self, member):
        """Charge the feedback time inside to one spacecraft; None is shared work."""
        self.enter(self.stage)
        outer, self._member = self._member, member
        try:
            yield
        finally:
            self.enter(self.stage)
            self._member = outer

    def command(self, start_s, stage):
        """End the computation of a command and begin another stage.

        Inputs: ``start_s`` is the physical time at which its hold starts (s).
        """
        self.enter(stage)
        if self._allowance_s:
            shared = self._work_s.pop(None, 0.0)
            self.margins_s.append(
                self._margin_s(None, start_s, shared + sum(self._work_s.values()))
            )
            self.own_margins_s.append(
                min(
                    self._margin_s(member, start_s, shared + work)
                    for member, work in self._work_s.items()
                )
            )
        self._work_s = {}

    def _margin_s(self, computer, start_s, work_s):
        """Return the margin of a command in the schedule of one computer (s)."""
        schedule = self._schedules.setdefault(
            computer, CommandSchedule(self._allowance_s)
        )
        return schedule.margin_s(start_s, work_s)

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
        self.holds_s.append(sum(self.feedback_s.values()) - sum(self.holds_s))

    def record(self):
        """Return the times (s) of the update for its JSON record."""
        self.enter(self.stage)
        own = dict(self.feedback_s)
        shared = own.pop(None, 0.0)
        return {
            "stage_wall_s": dict(self.wall_s),
            "feedback_wall_s": shared + sum(own.values()),
            "own_computer_feedback_wall_s": shared + max(own.values(), default=0.0),
            "holds": len(self.holds_s),
            "longest_hold_feedback_wall_s": max(self.holds_s, default=None),
            **self._command_record("", self.margins_s),
            **self._command_record("own_computer_", self.own_margins_s),
        }

    @staticmethod
    def _command_record(prefix, margins_s):
        """Return the late commands and the least margin (s) of one schedule."""
        return {
            prefix + "late_commands": sum(margin < 0 for margin in margins_s)
            if margins_s
            else None,
            prefix + "least_command_margin_s": min(margins_s, default=None),
        }
