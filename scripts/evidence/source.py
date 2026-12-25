"""source.py: Freeze coherent study source, explicit inputs, and runtime identities.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

import importlib.metadata
import json
import os
import platform
import shutil
import sys
from pathlib import Path

from orbexa.common.serialization import file_digest


def runtime_environment():
    """Read installed dependency identities without importing scientific code."""
    packages = {}
    for name in (
        "numpy",
        "scipy",
        "gekko",
        "casadi",
        "python-flint",
        "PyYAML",
        "zstandard",
    ):
        try:
            packages[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            packages[name] = None
    native = None
    try:
        distribution = importlib.metadata.distribution("gekko")
        executable = (
            "apm.exe"
            if os.name == "nt"
            else "apm_mac"
            if sys.platform == "darwin"
            else "apm"
        )
        relative = "gekko/bin/" + executable
        path = Path(distribution.locate_file(relative))
        if path.is_file():
            native = {
                "distribution": "gekko",
                "path": relative,
                "sha256": file_digest(path),
            }
    except importlib.metadata.PackageNotFoundError:
        pass
    return {
        "python": sys.version,
        "platform": platform.platform(),
        "packages": packages,
        "native_gekko_executable": native,
        "scope": "Installed version and native binary identities before motion; unavailable metadata remains null",
    }


def host_identity():
    """Return the processor model and the number of logical processors.

    The model comes from ``/proc/cpuinfo`` where that file exists. It is None when the
    system does not report one.
    """
    model, info = platform.processor() or None, Path("/proc/cpuinfo")
    if info.is_file():
        for line in info.read_text(errors="replace").splitlines():
            if line.startswith("model name"):
                model = line.partition(":")[2].strip()
                break
    return {"cpu_model": model, "logical_cpus": os.cpu_count()}


class RunDirectoryClaim:
    """Exclusive claim of one run directory by the process that writes it.

    Resuming a run truncates its files, so it must not start while another process
    still writes them. The operating system drops the claim when the process ends,
    and a killed run can be resumed at once.
    """

    filename = "run.lock"

    def __init__(self, directory):
        """Claim the directory.

        Creates ``run.lock`` in it. Raises RuntimeError if another process holds the
        claim. ``exclusive`` is False when the filesystem cannot lock files, so another
        writer cannot be ruled out.
        """
        path = Path(directory) / self.filename
        self.exclusive = True
        self._stream = path.open("ab")
        try:
            if os.name == "nt":
                import msvcrt

                msvcrt.locking(self._stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl

                fcntl.flock(self._stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except (BlockingIOError, PermissionError) as error:
            self._stream.close()
            raise RuntimeError(
                f"Another process is still writing {path.parent}"
            ) from error
        except OSError:
            # Some network filesystems offer no locks.
            self.exclusive = False

    def release(self):
        """Give up the claim by closing the lock file."""
        self._stream.close()


class StudySourceFreezer:
    """Reserve one new output directory and bind its executable source bytes."""

    def __init__(self, package_source):
        """Store the directory holding the package's Python source."""
        self.package_source = Path(package_source)

    def freeze(self, request):
        """Create the output directory, copy source and inputs, and record hashes.

        Inputs:
            request: StudyArmRequest giving the output directory, the config,
                spacecraft and study files, and the case, adaptation, bandwidth and
                steps.
        Outputs:
            Creates ``request.output_dir`` (it must not exist), copies every ``.py``
            file outside ``__pycache__`` to ``runtime/orbexa``, copies the three inputs
            to ``inputs/``, and writes ``source-manifest.json``. Returns the copied
            package directory and a dictionary of frozen input paths and run settings.
            Raises FileExistsError if the directory exists and RuntimeError if any
            source or input file changes or differs from its hash during the copy.
        """
        directory = request.output_dir
        directory.mkdir(parents=True, exist_ok=False)
        source = self.package_source
        destination = directory / "runtime" / "orbexa"
        before = {
            path.relative_to(source).as_posix(): file_digest(path)
            for path in source.rglob("*.py")
            if "__pycache__" not in path.parts
        }
        for name, expected in before.items():
            target = destination / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source / name, target)
            if file_digest(target) != expected:
                raise RuntimeError("Python source changed while freezing " + name)
        after = {
            path.relative_to(source).as_posix(): file_digest(path)
            for path in source.rglob("*.py")
            if "__pycache__" not in path.parts
        }
        if before != after:
            raise RuntimeError("Source changed during snapshot; no arm was executed")
        inputs, frozen = {}, {}
        (directory / "inputs").mkdir()
        for name in ("config", "spacecraft", "study"):
            original = getattr(request, name)
            target = directory / "inputs" / (name + original.suffix)
            expected = file_digest(original)
            shutil.copyfile(original, target)
            if file_digest(original) != expected or file_digest(target) != expected:
                raise RuntimeError(
                    "Explicit " + name + " input changed during snapshot"
                )
            inputs[name] = {
                "original": str(original),
                "frozen": str(target.relative_to(directory)),
                "sha256": expected,
            }
            frozen[name] = str(target)
        # This standard-library record intentionally precedes scientific imports.
        manifest = {
            "schema": "orbexa.nonlinear-study-source.v1",
            "package_python_sha256": before,
            "inputs": inputs,
            "selected_case": request.case,
            "adaptation": request.adaptation,
            "bandwidth": request.bandwidth,
            "steps": request.steps,
            "runtime_environment": runtime_environment(),
            "host": host_identity(),
            "scope": "One explicit predeclared arm; coherent source/input bytes before any motion; a cap is not completion",
        }
        (directory / "source-manifest.json").write_text(
            json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        return destination, dict(
            **frozen,
            case=request.case,
            adaptation=request.adaptation,
            bandwidth=request.bandwidth,
            output_dir=str(directory),
            steps=request.steps,
        )

    @staticmethod
    def require_unfinished(directory):
        """Raise ValueError if the run directory already holds a final result."""
        if (Path(directory) / "run-result.json").is_file():
            raise ValueError(f"The run in {directory} already published its result")

    @staticmethod
    def reopen(directory):
        """Verify the frozen source and inputs of an interrupted run directory.

        Inputs:
            directory: run directory created by ``freeze``.
        Outputs:
            Returns the same pair as ``freeze``. Raises ValueError when the directory
            holds no study source or already holds a final result, and RuntimeError
            when a frozen file, the Python version, a package version or the native
            solver binary differs from ``source-manifest.json``. A different operating
            system release is accepted.
        """
        directory = Path(directory)
        path = directory / "source-manifest.json"
        if not path.is_file():
            raise ValueError(f"No frozen study source in {directory}")
        StudySourceFreezer.require_unfinished(directory)
        manifest = json.loads(path.read_text(encoding="utf-8"))
        destination = directory / "runtime" / "orbexa"
        found = {
            item.relative_to(destination).as_posix(): file_digest(item)
            for item in destination.rglob("*.py")
            if "__pycache__" not in item.parts
        }
        if found != manifest["package_python_sha256"]:
            raise RuntimeError("Frozen Python source differs from its manifest")
        frozen = {}
        for name, record in manifest["inputs"].items():
            target = directory / record["frozen"]
            if file_digest(target) != record["sha256"]:
                raise RuntimeError(
                    "Frozen " + name + " input differs from its manifest"
                )
            frozen[name] = str(target)
        recorded, current = manifest["runtime_environment"], runtime_environment()
        # An older run did not record every package that this source reads.
        current["packages"] = {
            name: current["packages"].get(name) for name in recorded["packages"]
        }
        for name in ("python", "packages", "native_gekko_executable"):
            if current[name] != recorded[name]:
                raise RuntimeError(
                    f"Installed {name} differs from the interrupted run: "
                    f"{recorded[name]} then, {current[name]} now"
                )
        return destination, dict(
            **frozen,
            case=manifest["selected_case"],
            adaptation=manifest["adaptation"],
            bandwidth=manifest["bandwidth"],
            output_dir=str(directory),
            steps=manifest["steps"],
        )
