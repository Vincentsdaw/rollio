"""Relocatable launch and offline checks for the PiPER runtime bundle."""

# ruff: noqa: RUF001 -- CLI messages intentionally use Chinese punctuation.

import ctypes
import hashlib
import json
import os
import platform
import subprocess
import sys
from pathlib import Path

import tomllib

ROOT = Path(__file__).resolve().parent
PYTHON = ROOT / "python/bin/python3.11"
BINARIES = (
    "rollio",
    "rollio-config",
    "rollio-device-xrobot",
    "rollio-teleop-router",
    "rollio-visualizer",
    "rollio-control-server",
    "rollio-web-gateway",
    "rollio-episode-mcap",
    "rollio-storage-local",
)


def render_config():
    template = (ROOT / "config/xrobot-piper.toml").read_text()
    # The placeholder is inside TOML basic strings. JSON string escaping is compatible.
    rendered = template.replace("__BUNDLE_ROOT__", json.dumps(str(ROOT), ensure_ascii=False)[1:-1])
    config = tomllib.loads(rendered)
    destination = ROOT / ".runtime/project.toml"
    destination.parent.mkdir(exist_ok=True)
    destination.write_text(rendered)
    return destination, config


def execute(args):
    os.chdir(ROOT)
    os.execv(str(args[0]), [str(a) for a in args])


def service_env():
    service = ROOT / "xrobot"
    return dict(
        os.environ,
        LD_LIBRARY_PATH=f"{service}:{service}/lib:{service}/SDK/x64",
        QT_PLUGIN_PATH=str(service / "plugins"),
    )


def check_command(args, env=None):
    result = subprocess.run([str(a) for a in args], capture_output=True, text=True, env=env)
    if result.returncode:
        raise RuntimeError(f"{' '.join(map(str, args))}\n{result.stdout}{result.stderr}")
    return result.stdout + result.stderr


def doctor():
    if platform.machine() != "x86_64":
        raise RuntimeError("此包仅支持 x86_64，不能在 ARM64 主机运行")
    # Verify immutable files; operator-owned project config and device report may change.
    for line in (ROOT / "MANIFEST.sha256").read_text().splitlines():
        digest, name = line.split("  ", 1)
        if name.startswith("config/") or name == "xrobot/setting.ini":
            continue
        with (ROOT / name).open("rb") as stream:
            actual = hashlib.file_digest(stream, "sha256").hexdigest()
        if actual != digest:
            raise RuntimeError(f"文件校验失败：{name}")
    print("[OK] 运行文件 SHA256（可编辑配置除外）", flush=True)
    import can
    import iceoryx2
    import numpy
    import pinocchio
    import piper_sdk
    from rollio_device_piper.kinematics import PiperModel
    from rollio_device_piper.motion import JointLimits

    _ = can, iceoryx2, piper_sdk
    pose = PiperModel().end_effector_pose7([0.0] * 6)
    if len(pose) != 7 or not numpy.isfinite(pose).all():
        raise RuntimeError("离线 FK 无效")
    print(
        f"[OK] Python {platform.python_version()} / numpy {numpy.__version__} / Pinocchio {pinocchio.__version__} / PiPER FK",
        flush=True,
    )
    project, config = render_config()
    check_command([ROOT / "bin/rollio-config", "validate", "--config", project])
    # Derive driver-only configs without using controller collect or creating IPC nodes.
    for device in config["devices"]:
        driver = dict(device)
        if device["driver"] == "piper":
            JointLimits.from_report(
                json.loads(Path(device["motion"]["limits_report"]).read_text()), device["interface"]
            )
            check_command(
                [
                    ROOT / "bin/rollio-device-piper",
                    "run",
                    "--config-inline",
                    to_toml(driver),
                    "--dry-run",
                ]
            )
        else:
            check_command(
                [
                    ROOT / "bin/rollio-device-xrobot",
                    "run",
                    "--config-inline",
                    to_toml(driver),
                    "--dry-run",
                ]
            )
    ctypes.CDLL(str(ROOT / "xrobot/SDK/x64/libPXREARobotSDK.so"))  # No SDK Init call.
    for name in BINARIES:
        check_command([ROOT / "bin" / name, "--help"])
    native = [ROOT / "bin" / n for n in BINARIES]
    native += [ROOT / "xrobot/RoboticsServiceProcess"]
    native += list((ROOT / "xrobot").rglob("*.so*"))
    for path in native:
        output = check_command(
            ["ldd", path], env=service_env() if path.is_relative_to(ROOT / "xrobot") else None
        )
        if "not found" in output:
            raise RuntimeError(f"缺少动态库：{path}\n{output}")
    print("[OK] 配置、设备 dry-run、Rust 入口、XR SDK 加载和 PC Service 动态库", flush=True)
    print(
        "离线自检通过。未打开 CAN、未启动 PC Service、未发布 IPC 控制；头显连接及真机遥操需在目标主机确认。"
    )


def to_toml(data, prefix=""):
    """Serialize the small driver configs using only Python's standard library."""
    rows = []
    for key, value in data.items():
        if isinstance(value, dict) or (
            isinstance(value, list) and value and isinstance(value[0], dict)
        ):
            continue
        rows.append(f"{key} = {json.dumps(value, ensure_ascii=False)}")
    for key, value in data.items():
        full = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            rows.extend([f"[{full}]", to_toml(value, full)])
        elif isinstance(value, list) and value and isinstance(value[0], dict):
            for child in value:
                rows.extend([f"[[{full}]]", to_toml(child, full)])
    return "\n".join(rows) + "\n"


def main():
    if len(sys.argv) < 2 or sys.argv[1] in {"-h", "--help"}:
        print(
            "用法：./rollio-piper {doctor|start|pc-service|configure|piper ...|python ...|state ...}\n"
            "doctor 离线自检；pc-service 单独启动头显服务；start 启动遥操（会使能和回 Home）。"
        )
        return
    command, *args = sys.argv[1:]
    if command == "doctor":
        doctor()
    elif command == "configure":
        print(render_config()[0])
    elif command == "start":
        if args:
            raise ValueError("请编辑 config/xrobot-piper.toml；start 不接受额外参数")
        project, _ = render_config()
        print("启动 PiPER：自动使能，启动和正常退出回六轴全零 Home。", flush=True)
        execute([ROOT / "bin/rollio", "collect", "--config", project])
    elif command == "pc-service":
        os.chdir(ROOT / "xrobot")
        os.execve(
            str(ROOT / "xrobot/RoboticsServiceProcess"),
            ["RoboticsServiceProcess", *args],
            service_env(),
        )
    elif command == "piper":
        execute(
            [
                PYTHON,
                "-c",
                "from rollio_device_piper.cli import main; raise SystemExit(main())",
                *args,
            ]
        )
    elif command == "python":
        execute([PYTHON, *args])
    elif command == "state":
        execute([PYTHON, ROOT / "tools/subscribe_state.py", *args])
    else:
        raise ValueError(f"未知命令：{command}")


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"rollio-piper: {exc}", file=sys.stderr)
        raise SystemExit(1) from None
