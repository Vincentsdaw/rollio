"""Offline model/host-loop comparison. No CAN, firmware or physical plant.

Run with the PiPER venv from the repository checkout. Uses real Nero/PiPER
IK implementations; ideal kinematic feedback assumes q instantly equals IK.
This deliberately cannot rank the arms' physical tracking performance.
"""

import argparse
import json
import math
import statistics
import sys
import threading
import time
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=2)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 30:
        parser.error("seconds must be in 1..30")
    if args.output.exists():
        parser.error("choose a new output path")
    root = Path(__file__).resolve().parents[3]
    sys.path[:0] = [str(root / "robots" / name / "src") for name in ("piper", "nero")]
    # Fail closed if any benchmark dependency accidentally tries a real SDK.
    sys.modules["piper_sdk"] = None
    sys.modules["pyAgxArm"] = None
    import numpy as np
    from rollio_device_nero.gravity import NeroModel
    from rollio_device_nero.ik import solve as nero_ik
    from rollio_device_piper.backend import MotionFeedback
    from rollio_device_piper.controllers.move_j import MoveJController
    from rollio_device_piper.ik import solve as piper_ik
    from rollio_device_piper.kinematics import PiperModel, pose_error
    from rollio_device_piper.motion import JointLimits
    from rollio_device_piper.targets import JointTarget
    from rollio_device_piper.timing import Deadline

    # Compare bare flanges on both robots, as in the original benchmark.
    piper = PiperModel(with_gripper=False)
    nero = NeroModel(with_gripper=False)
    # Simulation-only model bounds; NEVER a report for hardware commands.
    limits = JointLimits(
        "offline",
        "simulation_only",
        tuple(map(float, piper.model.lowerPositionLimit)),
        tuple(map(float, piper.model.upperPositionLimit)),
        (0.1,) * 6,
        (0.2,) * 6,
    )
    cases = []
    stop = threading.Event()
    for name, model, initial in (
        ("piper", piper, [0.1, 0.7, -1.0, 0.1, 0.4, 0.2]),
        ("nero", nero, [0.4, -0.3, 0.5, 0.7, -0.2, 0.4, 0.6]),
    ):
        for hz in (50, 200, 250):
            q = np.asarray(initial, dtype=float)
            origin = model.end_effector_pose7(q.tolist() if name == "piper" else q)
            schedule = Deadline(hz, time.monotonic)
            costs, errors, rotations, ticks = [], [], [], []
            failures = 0
            for i in range(round(args.seconds * hz)):
                target = list(origin)
                target[2] += 0.001 * math.sin(2 * math.pi * i / (hz * 2))
                before = time.perf_counter()
                if name == "piper":
                    result = piper_ik(model, target, q0=q.tolist(), limits=limits)
                    q, converged = np.array(result.positions_rad), result.converged
                else:
                    q, converged, _ = nero_ik(model, target, q0=q, q_anchor=q)
                costs.append((time.perf_counter() - before) * 1000)
                failures += not converged
                # Recompute from final returned q, rather than trusting the
                # Nero solver's pre-update error diagnostic.
                position, rotation = pose_error(
                    model.end_effector_pose7(q.tolist() if name == "piper" else q), target
                )
                errors.append(position * 1000)
                rotations.append(math.degrees(rotation))
                ticks.append(time.monotonic())
                schedule.wait(stop)
            cases.append(
                {
                    "robot": name,
                    "requested_hz": hz,
                    "achieved_host_hz": (len(ticks) - 1) / (ticks[-1] - ticks[0]),
                    "missed_slots": schedule.missed_slots,
                    "ik_median_ms": statistics.median(costs),
                    "ik_p95_ms": float(np.percentile(costs, 95)),
                    "max_final_fk_position_residual_mm": max(errors),
                    "max_final_fk_rotation_residual_deg": max(rotations),
                    "nonconverged_calls": failures,
                    "initial_q_rad": initial,
                }
            )

    class IdealBackend:
        """Instant position feedback, no simulated firmware or dynamics."""

        positions = (0.1, 0.7, -1.0, 0.1, 0.4, 0.2)

        def read(self):
            return MotionFeedback(self.positions, (True,) * 6, True, True)

        def send(self, q):
            self.positions = tuple(q)

        def select_mode(self):
            pass

    loops = []
    for hz in (50, 200, 250):
        backend = IdealBackend()
        controller = MoveJController(backend, frequency_hz=hz)
        event = threading.Event()
        started = None
        supplied = False

        def source(state, event=event):
            nonlocal started, supplied
            if started is None:
                started = time.monotonic()
            if time.monotonic() - started >= args.seconds:
                event.set()
            if not supplied:
                supplied = True
                return JointTarget(tuple(q + 0.001 for q in state.positions))
            return None

        controller.follow_targets(limits, source, event)
        loops.append(controller.diagnostics.describe())
    report = {
        "kind": "offline_ideal_kinematic_and_host_scheduling_benchmark",
        "can_opened": False,
        "seconds_per_case": args.seconds,
        "python": sys.version,
        "numpy": np.__version__,
        "pinocchio": piper._pin.__version__,
        "model_cases": cases,
        "piper_common_controller_cases": loops,
        "limits_of_comparison": [
            "Different robots and initial joint configurations; matched relative Z wave only.",
            "Bare model endpoints, no gripper TCP or AIRBOT alignment.",
            "Ideal q=IK feedback; no dynamics, CAN, firmware, friction or tracking latency.",
            "Nero native solver uses q_anchor=previous q; PiPER has no redundant-axis anchor.",
            "Host scheduling results depend on current CPU/OS load; not a real-time guarantee.",
            "No MuJoCo simulation was run; official models are documented separately.",
        ],
    }
    with args.output.open("x", encoding="utf-8") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
