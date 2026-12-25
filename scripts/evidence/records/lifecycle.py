"""lifecycle.py: Record file of the stages after the approach.

Copyright: Aaron John Sabu
"""

from __future__ import annotations

from pathlib import Path

from orbexa.common.io.data import load_data, save_data
from orbexa.common.serialization import file_digest

LIFECYCLE_SCHEMA = "orbexa.physical-mission-lifecycle.v2"
# Version 1 repeated the whole approach and every assembly state in its result.
REPEATING_LIFECYCLE_SCHEMA = "orbexa.physical-mission-lifecycle.v1"


class AssemblyHistory:
    """List the recorded states of the captured assembly in time order."""

    def __call__(self, result):
        """Join the states that the stage records of a lifecycle hold.

        Inputs:
            result: lifecycle result as a mapping.
        Outputs:
            The state after the attachment, then the detumbling and deorbit records
            after their initial entries. Every entry names its phase. The list is empty
            when the attachment gave no state.
        """
        attached = result["attachment"].get("final_state")
        history = [] if attached is None else [dict(attached, phase="attachment")]
        if result.get("detumbling") is not None:
            history.extend(
                dict(record, phase="detumbling")
                for record in result["detumbling"]["history"][1:]
            )
        if result.get("deorbit") is not None:
            history.extend(result["deorbit"]["history"][1:])
        return history


assembly_history = AssemblyHistory()


class MissionLifecycleStore:
    """Write and read the lifecycle file, which names its approach file by hash."""

    filename = "lifecycle_data.json"

    @staticmethod
    def save(result, output_dir, approach_reference) -> Path:
        """Write the result without its approach under ``output_dir``.

        Inputs:
            result: lifecycle result as a mapping.
            output_dir: folder that receives ``lifecycle_data.json``.
            approach_reference: path and SHA-256 of the saved approach file.
        Outputs:
            Path of the file. Raises OSError when the save fails.
        """
        path = Path(output_dir) / MissionLifecycleStore.filename
        if not save_data(
            path,
            {
                "schema": LIFECYCLE_SCHEMA,
                "approach": approach_reference,
                "result": {
                    key: value for key, value in result.items() if key != "approach"
                },
            },
        ):
            raise OSError(f"Could not save mission lifecycle to {path}")
        return path

    @staticmethod
    def load(path, approach_path, approach) -> dict:
        """Read a lifecycle result together with its approach.

        Inputs:
            path: lifecycle file of version 1 or 2.
            approach_path: approach file that belongs to the lifecycle.
            approach: result that was read from ``approach_path``, as a mapping.
        Outputs:
            The result with its ``approach``. A file of version 1 gives its own copy of
            the approach. Raises ValueError for another schema, or when a file of
            version 2 names another approach file.
        """
        record = load_data(path)
        result = record["result"]
        if record.get("schema") == REPEATING_LIFECYCLE_SCHEMA:
            del result["assembly_history"]
        elif record.get("schema") != LIFECYCLE_SCHEMA:
            raise ValueError("Unknown saved completion lifecycle schema")
        elif record["approach"]["sha256"] != file_digest(approach_path):
            raise ValueError("The completion lifecycle continues another approach file")
        else:
            result["approach"] = approach
        return result
