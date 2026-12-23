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

"""configuration.py: Explicit YAML loading and relocated-checkout configuration fallback.

Copyright: Aaron John Sabu
"""

from pathlib import Path

import yaml


def load_config(path=None):
    """
    Load a YAML configuration file.

    Args:
        path (str, optional): YAML path, or the relocated checkout's default scenario.

    Returns:
        dict: Parsed configuration dictionary. A file that is not valid YAML raises
            ValueError.
    """
    if path is None:
        from orbexa.common.layout import default_config_path

        path = default_config_path()
    with open(Path(path), "r", encoding="utf-8") as file:
        try:
            return yaml.safe_load(file)
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid YAML: {error}") from error
