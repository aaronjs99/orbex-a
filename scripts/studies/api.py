"""api.py: Freeze and execute, or resume, one explicit prospective nonlinear study arm.

Request declarations, source freezing, records, metrics, and execution live in
focused study modules; numerical dependencies load only at execution.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

from orbexa.common.layout import PACKAGE_ROOT
from orbexa.evidence.source import StudySourceFreezer
from orbexa.studies.request import StudyArmRequest, load_declaration


class StudyArmProcess:
    """Execute one arm in this process from the source frozen in its run directory.

    The frozen package replaces the imported checkout, so a process serves one arm.
    """

    def __init__(self):
        """Start with no arm executed."""
        self._started = False

    def run(self, request: StudyArmRequest):
        """Freeze then execute one arm; never choose a case or compare winners.

        Raises RuntimeError if this process already executed an arm and TypeError for
        anything but a StudyArmRequest.
        """
        self._require_unused()
        if not isinstance(request, StudyArmRequest):
            raise TypeError("Supply StudyArmRequest")
        load_declaration(request.study, request.case)
        destination, frozen = StudySourceFreezer(PACKAGE_ROOT).freeze(request)
        return self._execution(destination, frozen).run()

    def resume(self, directory):
        """Continue an interrupted arm from its last snapshot and return its summary.

        Inputs:
            directory: run directory of the interrupted arm. Its own frozen source and
                inputs are used, not the checkout's.
        Outputs:
            Raises RuntimeError if this process already executed an arm. Refusals of
            ``StudySourceFreezer.reopen`` and ``StudyArmExecution.resume`` propagate.
        """
        self._require_unused()
        directory = Path(directory).expanduser().resolve()
        destination, frozen = StudySourceFreezer.reopen(directory)
        if not (directory / "snapshots").is_dir():
            raise ValueError(f"The run in {directory} holds no mission snapshot")
        return self._execution(destination, frozen).resume()

    def _require_unused(self):
        """Raise RuntimeError if this process already executed an arm."""
        if self._started:
            raise RuntimeError("Run each study arm in a separate process")

    def _execution(self, destination, frozen):
        """Import the frozen package in place of this one and build its execution.

        Inputs:
            destination: frozen package directory.
            frozen: keyword arguments of ``StudyArmExecution``.
        """
        self._started = True
        for name in tuple(sys.modules):
            if name == "orbexa" or name.startswith("orbexa."):
                del sys.modules[name]
        spec = importlib.util.spec_from_file_location(
            "orbexa",
            destination / "__init__.py",
            submodule_search_locations=[str(destination)],
        )
        package = importlib.util.module_from_spec(spec)
        sys.modules["orbexa"] = package
        spec.loader.exec_module(package)
        from orbexa.studies.execution import StudyArmExecution

        return StudyArmExecution(**frozen)


_process = StudyArmProcess()
run_study_arm = _process.run
resume_study_arm = _process.resume
