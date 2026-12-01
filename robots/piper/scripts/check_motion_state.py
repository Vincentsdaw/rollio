"""Read-only commissioning diagnostics: current angles, bounds, mode and enables.

Run from robots/piper with its virtual environment activated. This script only
connects and reads feedback. It never enables motors or sends position commands.
"""

import argparse
import json
import math
import time
from pathlib import Path

from rollio_device_piper.backend import JointMotionBackend
from rollio_device_piper.motion import JointLimits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--limits-report", type=Path, required=True)
    args = parser.parse_args()
    backend = None
    try:
        report = json.loads(args.limits_report.read_text(encoding="utf-8"))
        limits = JointLimits.from_report(report, args.interface)
        backend = JointMotionBackend.connect(args.interface)
        time.sleep(0.5)
        outside = False
        for sample in range(1, 4):
            print(f"Sample {sample}: interface={args.interface}; report firmware={limits.firmware}")
            status = backend.piper.GetArmStatus().arm_status
            print(
                f"ctrl_mode={status.ctrl_mode}, mode_feed={status.mode_feed}, "
                f"motion_status={status.motion_status}, "
                f"arm_status={status.arm_status}, err_code={status.err_code}"
            )
            state = backend.read()
            print("Motor enabled (joints 1..6):", list(state.enabled))
            print("Joint   current (rad)   current (deg)   report range (deg)       in range")
            for i, (q, lo, hi) in enumerate(
                zip(state.positions, limits.minimum, limits.maximum, strict=True), 1
            ):
                valid = lo - 1e-12 <= q <= hi + 1e-12
                outside |= not valid
                print(
                    f"{i:>5}   {q:>13.6f}   {math.degrees(q):>13.3f}   "
                    f"[{math.degrees(lo):>8.3f}, {math.degrees(hi):>8.3f}]   {valid}"
                )
            print()
            if sample < 3:
                time.sleep(0.5)
        return 1 if outside else 0
    except (RuntimeError, OSError, ValueError, ImportError) as exc:
        print(f"Read-only diagnostic: {exc}")
        return 1
    finally:
        if backend is not None:
            backend.close()


if __name__ == "__main__":
    raise SystemExit(main())
