# /***********************************************************
# *                                                         *
# * Copyright (c) 2026                                      *
# *                                                         *
# * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
# * University of California, Los Angeles                   *
# *                                                         *
# * Authors: Aaron John Sabu                                *
# * Contact: aaronjs@ucla.edu                               *
# *                                                         *
# ***********************************************************/

"""data.py: Atomic JSON persistence and NumPy data conversion.

Copyright: Aaron John Sabu
"""

import json
import logging
import os
import tempfile
from pathlib import Path
from typing import Any

import numpy as np

logger = logging.getLogger(__name__)


def save_data(filename: str | Path, data: Any) -> bool:
    """
    Save data to a compact JSON file. Handles conversion and path creation.

    The text is written in parts, so a record of several gigabytes needs little memory
    beyond the data itself.

    Args:
        filename (str | Path): File path.
        data (Any): Data to save.

    Returns:
        bool: True if success, False if the file could not be written.

    Raises:
        TypeError, ValueError: The data holds a value that JSON cannot express.
    """
    temporary = None
    try:
        path = Path(filename)
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=path.parent,
            prefix=f".{path.name}.",
            suffix=".tmp",
            delete=False,
        ) as stream:
            temporary = Path(stream.name)
            # The destination is replaced only after every value was written.
            stream.writelines(_json_parts(data))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
        temporary = None
        return True
    except OSError as error:
        logger.error("Error saving %s: %s", filename, error)
        return False
    finally:
        if temporary is not None:
            try:
                temporary.unlink()
            except OSError:
                logger.warning("Could not remove incomplete save %s", temporary)


def _json_parts(data: Any, depth: int = 6):
    """
    Yield the compact JSON text of data in parts.

    Args:
        data (Any): Data to write.
        depth (int): Container levels that are split; a deeper value is one part.

    Yields:
        str: The next part of the text.
    """
    options = {"ensure_ascii": False, "separators": (",", ":")}
    if depth == 0 or not isinstance(data, (dict, list, tuple)) or not data:
        yield json.dumps(convert_numpy_to_list(data), **options)
    elif isinstance(data, dict):
        for position, (key, value) in enumerate(data.items()):
            # The encoder also turns a key that is not text into its JSON name.
            yield "," if position else "{"
            yield json.dumps({key: 0}, **options)[1:-2]
            yield from _json_parts(value, depth - 1)
        yield "}"
    else:
        for position, value in enumerate(data):
            yield "," if position else "["
            yield from _json_parts(value, depth - 1)
        yield "]"


def load_data(filename: str | Path) -> Any:
    """
    Load data from a JSON file.

    Args:
        filename (str | Path): File path.

    Returns:
        Any: Parsed data.
    """
    with open(filename, "r", encoding="utf-8") as f:
        return json.load(f)


def convert_numpy_to_list(obj: Any) -> Any:
    """
    Recursively convert numpy arrays/scalars in data to native Python types.

    Args:
        obj (Any): Data to convert.

    Returns:
        Any: Converted data.
    """
    if isinstance(obj, dict):
        return {k: convert_numpy_to_list(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [convert_numpy_to_list(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    return obj
