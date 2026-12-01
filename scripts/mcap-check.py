#!/usr/bin/env python3
"""Thin CLI shim for the MCAP regression checker.

The reusable logic lives in the importable ``mcap_check`` module (underscore);
this hyphenated script exists so the documented invocation
``python3 scripts/mcap-check.py <file.mcap>`` works. Run with ``--help`` for
options.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from mcap_check import main

if __name__ == "__main__":
    sys.exit(main())
