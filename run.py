#!/usr/bin/env python3
"""run.py: Run or resume one sensed nonlinear mission arm from a source checkout.

Copyright: Aaron John Sabu
"""

import sys
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

ROOT = Path(__file__).resolve().parent
package_root = ROOT / "scripts"
package_spec = spec_from_file_location(
    "orbexa",
    package_root / "__init__.py",
    submodule_search_locations=[str(package_root)],
)
if package_spec is None or package_spec.loader is None:
    raise ImportError("Could not load the ORBEX-A scripts package")
package = module_from_spec(package_spec)
sys.modules["orbexa"] = package
package_spec.loader.exec_module(package)

from orbexa.cli.run_nonlinear import main

if __name__ == "__main__":
    raise SystemExit(
        main(
            defaults={
                "config": ROOT / "config/envisat.yaml",
                "spacecraft": ROOT / "config/spacecraft/envisat.json",
                "study": ROOT / "config/nonlinear-study.json",
            }
        )
    )
