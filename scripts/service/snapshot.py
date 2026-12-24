"""snapshot.py: Coherent Python and explicit-input snapshots before worker execution.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import shutil
from dataclasses import replace

from orbexa.common.layout import PACKAGE_ROOT
from orbexa.common.serialization import file_digest
from orbexa.evidence.artifacts import _write_json


class JobSnapshot:
    """Copy of the package and of the explicit inputs that one live job runs from."""

    def __init__(self, settings, directory):
        """Hold the LiveServiceSettings and the folder of the job."""
        self.settings, self.directory = settings, directory

    def freeze(self):
        """Copy the package and the inputs before any scientific import.

        Outputs:
            The settings with the paths of the copied inputs. Writes
            snapshot-manifest.json. Raises RuntimeError when a file changes while it
            is copied.
        """
        package_files = self._freeze_package()
        changes, input_records = self._freeze_inputs()
        _write_json(
            self.directory / "snapshot-manifest.json",
            {
                "package_files": package_files,
                "inputs": input_records,
                "package_scope": "Python runtime; viewer assets are exported separately for the selected UI port",
                "scope": "Per-job coherent Python/input snapshot; scientific modules execute only these frozen bytes",
            },
        )
        return replace(self.settings, **changes)

    @staticmethod
    def _inventory():
        """Return the SHA-256 of each .py file under PACKAGE_ROOT.

        Outputs:
            A dict keyed by path relative to PACKAGE_ROOT, skipping __pycache__.
        """
        return {
            str(path.relative_to(PACKAGE_ROOT)): file_digest(path)
            for path in PACKAGE_ROOT.rglob("*.py")
            if "__pycache__" not in path.parts
        }

    def _freeze_package(self):
        """Copy the package below runtime/orbexa and return its inventory."""
        destination = self.directory / "runtime" / "orbexa"
        before = self._inventory()
        destination.mkdir(parents=True, exist_ok=False)
        for name in before:
            target = destination / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(PACKAGE_ROOT / name, target)
        if self._inventory() != before or any(
            file_digest(destination / name) != value for name, value in before.items()
        ):
            raise RuntimeError(
                "Source changed during job snapshot; retry with a coherent source"
            )
        return before

    def _freeze_inputs(self):
        """Copy the scenario and the spacecraft file below inputs.

        Outputs:
            The new settings paths and the manifest record of each input.
        """
        inputs = self.directory / "inputs"
        inputs.mkdir()
        changes, records = {}, {}
        for name in ("config_path", "spacecraft_path"):
            original = getattr(self.settings, name)
            frozen = inputs / (name + original.suffix)
            expected = file_digest(original)
            shutil.copyfile(original, frozen)
            if file_digest(original) != expected or file_digest(frozen) != expected:
                raise RuntimeError("An explicit input changed during job snapshot")
            changes[name] = frozen
            records[name] = {
                "original": str(original),
                "frozen": str(frozen.relative_to(self.directory)),
                "sha256": expected,
            }
        return changes, records
