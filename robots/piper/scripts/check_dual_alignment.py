"""Compatibility entry point; shared implementation also supports single PiPER/Nero."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from check_episode_alignment import check, main, stats_us  # noqa: F401

if __name__ == "__main__":
    sys.exit(main())
