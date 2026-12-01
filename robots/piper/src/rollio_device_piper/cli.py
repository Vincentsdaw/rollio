"""PiPER 命令入口:状态发布、参数查询与独立的关节位置调试。"""

import argparse
import json
import sys
from collections.abc import Sequence
from pathlib import Path

from . import DEFAULT_ARM_COMMAND_FREQUENCY_HZ, DEFAULT_ARM_CONTROLLER
from .query import build_device_query_response


def _positive_int(value: str) -> int:
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return number


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="rollio-device-piper",
        description="PiPER device driver for Rollio",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    from .probe import DEFAULT_PROBE_TIMEOUT_MS

    probe = subparsers.add_parser("probe", help="find active CAN sources with fresh arm feedback")
    probe.add_argument("--json", action="store_true")
    probe.add_argument("--timeout-ms", type=_positive_int, default=DEFAULT_PROBE_TIMEOUT_MS)
    validate = subparsers.add_parser(
        "validate", help="check selected channels without motor commands"
    )
    validate.add_argument("id", help="CAN interface name")
    validate.add_argument("--channel-type", action="append", default=[])
    validate.add_argument("--json", action="store_true")
    validate.add_argument("--timeout-ms", type=_positive_int, default=DEFAULT_PROBE_TIMEOUT_MS)

    inspect = subparsers.add_parser(
        "inspect", help="query firmware and device-reported limits without motion"
    )
    inspect.add_argument("id", help="CAN interface name")
    inspect.add_argument("--json", action="store_true")
    inspect.add_argument("--timeout-ms", type=_positive_int, default=3000)
    inspect.add_argument("--output", type=Path, help="save the JSON report to a file")

    fk = subparsers.add_parser("fk", help="offline modern PiPER FK; no SDK/CAN connection")
    fk.add_argument("--joints-rad", nargs=6, type=float, required=True)
    fk_check = subparsers.add_parser(
        "check-fk", help="receive-only comparison of modern URDF FK and firmware end-pose"
    )
    fk_check.add_argument("id", help="CAN interface name")
    fk_check.add_argument("--timeout-ms", type=_positive_int, default=5000)

    ik = subparsers.add_parser("ik", help="offline local IK using a saved limits report; no CAN")
    ik.add_argument("--limits-report", type=Path, required=True)
    ik.add_argument("--seed-rad", nargs=6, type=float, required=True)
    ik_target = ik.add_mutually_exclusive_group(required=True)
    ik_target.add_argument(
        "--target-pose7",
        nargs=7,
        type=float,
        help="base_link -> gripper TCP xyz(m), quaternion xyzw",
    )
    ik_target.add_argument(
        "--offset-m",
        nargs=3,
        type=float,
        help="base_link xyz offset from seed FK, preserving orientation",
    )

    pose = subparsers.add_parser(
        "move-pose", help="preview a small IK/MOVE J move; --execute sends commands"
    )
    pose.add_argument("id", help="CAN interface name")
    pose.add_argument("--limits-report", type=Path, required=True)
    pose_target = pose.add_mutually_exclusive_group(required=True)
    pose_target.add_argument(
        "--target-pose7",
        nargs=7,
        type=float,
        help="base_link -> gripper TCP xyz(m), quaternion xyzw",
    )
    pose_target.add_argument(
        "--offset-m",
        nargs=3,
        type=float,
        help="base_link xyz offset from live FK, preserving orientation",
    )
    pose.add_argument(
        "--duration", type=float, default=3.0, help="joint target profile duration, 0.5..30 s"
    )
    pose.add_argument(
        "--execute", action="store_true", help="execute the validated joint trajectory"
    )
    pose.add_argument(
        "--enable", action="store_true", help="with --execute, enable six arm motors if disabled"
    )
    pose.add_argument(
        "--frequency-hz",
        type=int,
        choices=[50, 100, 200, 250],
        default=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
        help="host send rate (default: 200 Hz); current hardware validation pending",
    )
    pose.add_argument("--trace", type=Path, help="new JSON tracking log (with --execute)")
    pose.add_argument(
        "--controller",
        choices=["move_j", "js"],
        default=DEFAULT_ARM_CONTROLLER,
        help="position controller; default js (nonzero JS field validation pending)",
    )

    enable_check = subparsers.add_parser(
        "check-enable",
        help="preview startup; --execute enables arm motors and selects CAN MOVE J",
    )
    enable_check.add_argument("id", help="CAN interface name")
    enable_check.add_argument(
        "--execute", action="store_true", help="enable arm motors, select mode and verify feedback"
    )

    move = subparsers.add_parser(
        "move-joints", help="preview a small joint move; --execute sends motor commands"
    )
    move.add_argument("id", help="CAN interface name")
    move.add_argument(
        "--limits-report", type=Path, required=True, help="reviewed inspect JSON report"
    )
    target = move.add_mutually_exclusive_group(required=True)
    target.add_argument("--target-rad", nargs=6, type=float, help="six absolute joint angles (rad)")
    target.add_argument(
        "--offset-deg", nargs=6, type=float, help="six offsets from live feedback (degrees)"
    )
    move.add_argument(
        "--duration", type=float, default=3.0, help="target profile duration, 0.5..30 s"
    )
    move.add_argument("--execute", action="store_true", help="send the planned position commands")
    move.add_argument(
        "--enable", action="store_true", help="with --execute, enable six arm motors if disabled"
    )
    move.add_argument(
        "--frequency-hz",
        type=int,
        choices=[50, 100, 200, 250],
        default=DEFAULT_ARM_COMMAND_FREQUENCY_HZ,
        help="host send rate (default: 200 Hz); current hardware validation pending",
    )
    move.add_argument("--trace", type=Path, help="new JSON tracking log (with --execute)")
    move.add_argument(
        "--controller",
        choices=["move_j", "js"],
        default=DEFAULT_ARM_CONTROLLER,
        help="position controller; default js (nonzero JS field validation pending)",
    )

    entry = subparsers.add_parser(
        "enter-limits", help="preview a small MOVE J from outside feedback into command limits"
    )
    entry.add_argument("id", help="CAN interface name")
    entry.add_argument("--limits-report", type=Path, required=True, help="reviewed inspect JSON")
    entry.add_argument(
        "--timeout", type=float, default=10.0, help="arrival deadline in seconds, 1..30"
    )
    entry.add_argument("--execute", action="store_true", help="send the computed valid target")

    query = subparsers.add_parser("query", help="describe device capabilities without CAN access")
    query.add_argument("id", help="CAN interface name, e.g. can0")
    query.add_argument("--json", action="store_true", help="emit JSON instead of text")
    query.add_argument(
        "--timeout-ms",
        type=int,
        default=2000,
        help="accepted for driver compatibility; static query does not wait for hardware",
    )
    config = query.add_mutually_exclusive_group()
    config.add_argument(
        "--config", type=Path, help="optional device config (unused by static query)"
    )
    config.add_argument("--config-inline", help="optional inline config (unused by static query)")

    run = subparsers.add_parser(
        "run", help="publish states; explicit [motion] enables arm command IPC"
    )
    source = run.add_mutually_exclusive_group(required=True)
    source.add_argument("--config", type=Path, help="path to one device's TOML config")
    source.add_argument("--config-inline", help="inline TOML config for one device")
    run.add_argument(
        "--dry-run", action="store_true", help="validate config without hardware access"
    )
    args = parser.parse_args(argv)

    if args.command in {"ik", "move-pose"}:
        from .cartesian_control import move_pose, offline_ik

        try:
            if args.command == "ik":
                result = offline_ik(
                    args.limits_report,
                    args.seed_rad,
                    target_pose7=args.target_pose7,
                    offset_m=args.offset_m,
                )
            else:
                result = move_pose(
                    args.id,
                    args.limits_report,
                    target_pose7=args.target_pose7,
                    offset_m=args.offset_m,
                    duration_s=args.duration,
                    execute=args.execute,
                    enable=args.enable,
                    frequency_hz=args.frequency_hz,
                    trace_path=args.trace,
                    controller_mode=args.controller,
                )
        except KeyboardInterrupt:
            return 130
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return 0 if result.get("converged", True) and result.get("target_reached", True) else 1

    if args.command in {"fk", "check-fk"}:
        try:
            if args.command == "fk":
                from .kinematics import (
                    BASE_FRAME,
                    END_FRAME,
                    MODEL_PROFILE,
                    PiperModel,
                    validate_joints,
                )

                joints = validate_joints(args.joints_rad)
                model = PiperModel()
                result = {
                    "model_profile": MODEL_PROFILE,
                    "base_frame": BASE_FRAME,
                    "end_frame": END_FRAME,
                    "joints_rad": list(joints),
                    "pose7": model.end_effector_pose7(joints),
                    "translation_unit": "m",
                    "quaternion_order": "xyzw",
                }
            else:
                from .fk_check import check_fk

                result = check_fk(args.id, timeout_s=args.timeout_ms / 1000)
        except KeyboardInterrupt:
            return 130
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return 0 if result.get("comparison_passed", True) else 1

    if args.command == "check-enable":
        from .startup import run_enable_check

        try:
            result = run_enable_check(args.id, execute=args.execute)
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return 0 if result.get("ready", True) else 1

    if args.command == "enter-limits":
        from .joint_control import enter_limits

        try:
            result = enter_limits(
                args.id, args.limits_report, timeout_s=args.timeout, execute=args.execute
            )
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return 0 if result["ready"] else 1

    if args.command == "move-joints":
        from .joint_control import move_joints

        try:
            result = move_joints(
                args.id,
                args.limits_report,
                target_rad=args.target_rad,
                offset_deg=args.offset_deg,
                duration_s=args.duration,
                execute=args.execute,
                enable=args.enable,
                frequency_hz=args.frequency_hz,
                trace_path=args.trace,
                controller_mode=args.controller,
            )
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        return 0

    if args.command == "inspect":
        from .inspection import format_report, inspect_device

        report = inspect_device(args.id, args.timeout_ms)
        encoded = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        if args.output is not None:
            try:
                args.output.write_text(encoded + "\n", encoding="utf-8")
            except OSError as exc:
                print(f"rollio-device-piper: cannot save report: {exc}", file=sys.stderr)
                return 1
        print(encoded if args.json else format_report(report))
        return 0 if report["complete"] else 1

    if args.command == "probe":
        from .probe import probe_devices

        devices = probe_devices(args.timeout_ms)
        if args.json:
            print(json.dumps(devices))
        else:
            for device in devices:
                print(f"AgileX PiPER-compatible feedback ({device['id']})")
            if not devices:
                print("No active CAN interface with fresh arm feedback found")
        return 0

    if args.command == "validate":
        from .probe import validate_device

        channels = tuple(dict.fromkeys(args.channel_type)) or ("arm", "gripper")
        result = validate_device(args.id, channels, args.timeout_ms)
        report = {
            "valid": result.valid,
            "id": args.id,
            "channel_types": list(channels),
            "observed_channels": list(result.observed_channels),
            "reason": result.reason,
        }
        if args.json:
            print(json.dumps(report))
        else:
            print(f"{args.id}: {'valid' if result.valid else 'invalid'} ({result.reason})")
        return 0 if result.valid else 1

    if args.command == "run":
        # query 和 dry-run 都不加载 SDK 或 iceoryx2。
        from .config import load_runtime_config

        try:
            runtime = load_runtime_config(config=args.config, config_inline=args.config_inline)
            if not args.dry_run:
                from .runtime import run_device

                return run_device(runtime)
        except (RuntimeError, OSError, UnicodeError, ImportError, ValueError) as exc:
            print(f"rollio-device-piper: {exc}", file=sys.stderr)
            return 1
        channels = [c.channel_type for c in (runtime.arm, runtime.gripper) if c is not None]
        print(
            f"Configuration valid (dry-run): interface={runtime.interface}, bus_root={runtime.bus_root}"
        )
        print(f"Enabled channels: {', '.join(channels)}")
        if runtime.motion is not None:
            print(
                f"Motion IPC enabled: controller={runtime.motion.controller}, "
                f"frequency_hz={runtime.arm.control_frequency_hz:g}, "
                f"allow_enable={runtime.motion.allow_enable}, "
                f"home_on_start={runtime.motion.home_on_start}, "
                f"home_on_exit={runtime.motion.home_on_exit}, "
                f"limits_report={runtime.motion.limits_report}"
            )
            if runtime.motion.gripper_effort_nm is not None:
                print(f"Gripper width IPC enabled: torque={runtime.motion.gripper_effort_nm:g} N m")

        return 0

    # 只导入说明生成函数。此分支不导入 backend 或 SDK。
    response = build_device_query_response(args.id)
    if args.json:
        print(json.dumps(response, ensure_ascii=False))
    else:
        print(response["driver"])
        for device in response["devices"]:
            print(f"  {device['device_label']} ({device['id']})")
            for channel in device["channels"]:
                print(f"    - {channel['channel_type']} [robot, dof={channel['dof']}]")
    return 0
