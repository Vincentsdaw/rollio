"""Render host paths for PiPER collection; never start devices or access CAN."""

from __future__ import annotations

import argparse
import json
import platform
import re
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib

ROOT = Path(__file__).resolve().parents[1]
PATH_SETTING = re.compile(r'^(executable|limits_report)\s*=\s*("[^"\n]*")\s*$', re.MULTILINE)


def render(template: str, root: Path, profile: str) -> str:
    def replace(match: re.Match) -> str:
        value = json.loads(match[2])
        path = Path(value)
        if path.is_absolute():
            raise ValueError(f"Template contains a host-specific path: {value}")
        value = value.replace("target/debug/", f"target/{profile}/")
        value = value.replace("cameras/build-amd64-debug/", f"cameras/build-amd64-{profile}/")
        return f"{match[1]} = {json.dumps(str(root / value), ensure_ascii=False)}"

    text = PATH_SETTING.sub(replace, template)
    tomllib.loads(text)
    return text


def missing_runtime(config: dict, root: Path, profile: str) -> list[str]:
    paths = [
        root / "target" / profile / name
        for name in (
            "rollio",
            "rollio-config",
            "rollio-device-xrobot",
            "rollio-teleop-router",
            "rollio-visualizer",
            "rollio-control-server",
            "rollio-web-gateway",
            "rollio-encoder",
            "rollio-episode-lerobot",
            "rollio-storage-local-lerobot",
        )
    ]
    paths.append(root / "ui/web/dist/index.html")
    for device in config["devices"]:
        if "executable" in device:
            paths.append(Path(device["executable"]))
        if device.get("driver") == "piper":
            paths.append(Path(device["motion"]["limits_report"]))
        if device.get("driver") == "xrobot":
            paths.append(
                Path(
                    device.get(
                        "sdk_library", "/opt/apps/roboticsservice/SDK/x64/libPXREARobotSDK.so"
                    )
                )
            )
    return sorted({str(path) for path in paths if not path.is_file()})


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("single", "dual"), default="dual")
    parser.add_argument("--profile", choices=("debug", "release"), default="debug")
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--check", action="store_true", help="Check required files without starting hardware"
    )
    args = parser.parse_args()
    if platform.machine() != "x86_64":
        parser.error(
            "This deployment recipe targets Linux x86_64; ARM needs its own XR SDK and build configuration"
        )
    stem = "xrobot-piper-dual" if args.mode == "dual" else "xrobot-piper"
    template = ROOT / "config" / f"{stem}.toml"
    destination = args.output or ROOT / "config/local" / f"{stem}.toml"
    if args.check:
        # Check the edited host config; do not overwrite local CAN/camera settings.
        text = destination.read_text()
        missing = missing_runtime(tomllib.loads(text), ROOT, args.profile)
        if missing:
            print("Missing runtime files:\n" + "\n".join(missing))
            return 1
        print(
            "Required files exist. Hardware, shared-library resolution and collection are not tested."
        )
        return 0
    text = render(template.read_text(), ROOT, args.profile)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("x") as stream:
        stream.write(text)
    print(destination)
    print(
        "Review CAN mapping, camera IDs, device reports, SDK path and storage paths before collection."
    )
    print("Existing host configs are never overwritten; use a different --output to regenerate.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
