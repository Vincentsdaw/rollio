"""Locate the existing checkout for editable installs and module entry points."""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if not (ROOT / "scripts/compare_piper_pi05_rtc.py").is_file():
    ROOT = Path.cwd()


def ensure_rollio_root() -> Path:
    if not (ROOT / "scripts/compare_piper_pi05_rtc.py").is_file():
        raise FileNotFoundError("Run the harness from the Rollio checkout")
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    return ROOT
