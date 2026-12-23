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

"""cli/__init__.py: Command-line entrypoints for ORBEX-A.

Python imports this file before an entrypoint loads NumPy or SciPy, so it can set the
number of threads of their linear algebra. The missions factor matrices of a few rows.
Splitting one between threads costs far more than the work itself, and the results are
the same.

Copyright: Aaron John Sabu
"""

import os

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
