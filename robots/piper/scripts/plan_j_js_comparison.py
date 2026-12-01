"""Print J/JS absolute-goal comparison commands. Completely offline."""

import argparse
import json
from pathlib import Path

from rollio_device_piper.comparison import comparison_plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-trace", type=Path, required=True)
    parser.add_argument("--limits-report", type=Path, required=True)
    args = parser.parse_args()
    try:
        result = comparison_plan(args.reference_trace, args.limits_report)
    except (ValueError, RuntimeError, OSError) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
