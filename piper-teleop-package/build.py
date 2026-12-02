"""Package the existing amd64 PiPER teleop runtime, without building or hardware IO."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import tarfile
import tempfile
from dataclasses import dataclass
from pathlib import Path

PACKAGE_ROOT = Path(__file__).resolve().parent
REPO_ROOT = PACKAGE_ROOT.parent


@dataclass
class Config:
    build_type: str = "debug"
    dry_run: bool = False
    arch: str = "amd64"

    @property
    def host(self) -> str:
        return "amd64" if platform.machine() == "x86_64" else platform.machine()

    @property
    def target_build_dir(self) -> Path:
        return REPO_ROOT / "target" / self.build_type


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
NAME = "rollio-piper-ubuntu24.04-x86_64"
EXCLUDED = {"__pycache__", ".pytest_cache", ".ruff_cache", "tests", "test"}


def ignore(directory: str, names: list[str]) -> list[str]:
    return [n for n in names if n in EXCLUDED or n.endswith((".pyc", ".pyo", ".a", ".debug"))]


def copy(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    if source.is_dir():
        shutil.copytree(source, destination, ignore=ignore, symlinks=True, dirs_exist_ok=True)
    else:
        shutil.copy2(source, destination)


def linked_libraries(path: Path, env: dict[str, str] | None = None) -> list[Path]:
    result = subprocess.run(["ldd", str(path)], env=env, text=True, capture_output=True)
    output = result.stdout + result.stderr
    if result.returncode or "not found" in output:
        raise RuntimeError(f"Unresolved runtime dependency for {path}:\n{output}")
    return [Path(p) for p in re.findall(r"=> (/\S+)", output)]


def is_elf(path: Path) -> bool:
    with path.open("rb") as stream:
        return stream.read(4) == b"\x7fELF"


def copy_python(stage: Path, venv: Path) -> None:
    interpreter = (venv / "bin/python").resolve()
    prefix = interpreter.parent.parent
    if not (prefix / "lib/python3.11").is_dir():
        raise RuntimeError("This runtime recipe requires the installed standalone CPython 3.11")
    out = stage / "python"
    copy(interpreter, out / "bin/python3.11")
    stdlib = prefix / "lib/python3.11"
    for item in stdlib.iterdir():
        if item.name not in {
            "site-packages",
            "config-3.11-x86_64-linux-gnu",
            "ensurepip",
            "idlelib",
            "tkinter",
            "turtledemo",
            *EXCLUDED,
        }:
            copy(item, out / "lib/python3.11" / item.name)
    # python-build-standalone embeds libpython; only copy a separate libpython
    # for interpreters that actually link it, instead of shipping two unused copies.
    for item in linked_libraries(interpreter):
        if item.is_relative_to(prefix):
            copy(item, out / item.relative_to(prefix))
    site = venv / "lib/python3.11/site-packages"
    dest = out / "lib/python3.11/site-packages"
    for item in site.iterdir():
        if item.name in {
            "cmeel.prefix",
            "_virtualenv.py",
            "_virtualenv.pth",
            *EXCLUDED,
        } or item.name.startswith("__editable__"):
            continue
        copy(item, dest / item.name)
    # Install the current source, rather than copying the venv's absolute editable link.
    copy(REPO_ROOT / "robots/piper/src/rollio_device_piper", dest / "rollio_device_piper")
    cmeel = site / "cmeel.prefix"
    copy(cmeel / "lib/python3.11", dest / "cmeel.prefix/lib/python3.11")
    # Keep license texts, without Qhull manuals, Boost build tools or ROS hooks.
    for item in (cmeel / "share").rglob("*"):
        if item.is_file() and any(
            word in item.name.lower() for word in ("license", "copyright", "copying", "notice")
        ):
            copy(item, dest / "cmeel.prefix" / item.relative_to(cmeel))
    for relative in ("numpy/_core/include", "numpy/_core/lib/pkgconfig", "numpy/_core/lib/cmake"):
        development_dir = dest / relative
        if development_dir.exists():
            shutil.rmtree(development_dir)
    # Extension ldd output is transitive. Keep only the native libraries actually
    # reached from Pinocchio/coal/eigenpy; omit ~197 MB of headers and unused Boost.
    required = set()
    for extension in (cmeel / "lib/python3.11").rglob("*.so"):
        required.update(p for p in linked_libraries(extension) if p.is_relative_to(cmeel))
    for library in sorted(required):
        copy(library, dest / "cmeel.prefix" / library.relative_to(cmeel))
    # Build metadata is useful for versions/licenses, not original machine paths.
    for direct_url in dest.rglob("direct_url.json"):
        direct_url.unlink()
    (stage / "PYTHON-PACKAGES.txt").write_text(
        subprocess.check_output(
            [
                str(venv / "bin/python"),
                "-c",
                "import importlib.metadata as m; print('\\n'.join(sorted(f'{d.metadata[\"Name\"]}=={d.version}' for d in m.distributions())))",
            ],
            text=True,
        )
    )


def copy_xrobot(stage: Path, service: Path) -> None:
    dest = stage / "xrobot"
    env = dict(os.environ, LD_LIBRARY_PATH=f"{service}:{service}/lib:{service}/SDK/x64")
    entry = service / "RoboticsServiceProcess"
    roots = [entry, service / "SDK/x64/libPXREARobotSDK.so"]
    # TLS and network plugins are loaded dynamically by Qt, not visible in ldd(entry).
    for folder in ("tls", "networkinformation"):
        roots.extend((service / "plugins" / folder).glob("*.so"))
    # OpenSSL and application logging are also loaded dynamically.
    roots.extend(service / n for n in ("libssl.so.3", "libcrypto.so.3", "libapplogrs.so"))
    required = set(roots)
    for entry in roots:
        required.update(p for p in linked_libraries(entry, env) if p.is_relative_to(service))
    for path in sorted(required):
        copy(path, dest / path.relative_to(service))
    # Use the vendor's default local configuration (no paired-device history).
    copy(PACKAGE_ROOT / "templates/setting.ini", dest / "setting.ini")


def write_manifest(stage: Path, cfg: Config) -> None:
    (stage / "BUILD-INFO.json").write_text(
        json.dumps(
            {
                "platform": "Ubuntu 24.04 x86_64",
                "python": "3.11",
                "cargo_profile": cfg.build_type,
                "binaries": list(BINARIES),
                "description": "Existing compiled binaries stripped; current PiPER Python source copied",
                "hardware_tested_by_packager": False,
            },
            indent=2,
        )
        + "\n"
    )
    lines = []
    for path in sorted(stage.rglob("*")):
        if path.is_symlink() and (
            not path.resolve().is_relative_to(stage.resolve()) or not path.exists()
        ):
            raise RuntimeError(f"Nonportable symlink: {path}")
        if path.is_file():
            with path.open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            lines.append(f"{digest}  {path.relative_to(stage)}\n")
    (stage / "MANIFEST.sha256").write_text("".join(lines))


def package(cfg: Config) -> None:
    if cfg.arch != "amd64" or cfg.host != "amd64":
        raise RuntimeError("piper-runtime currently supports native amd64 only")
    if cfg.dry_run:
        print(
            f"package existing {cfg.target_build_dir} PiPER binaries + Python + XRoboToolkit -> {PACKAGE_ROOT}/dist/{NAME}.tar.gz; no build or hardware access"
        )
        return
    service = Path(os.environ.get("ROLLIO_XROBOT_SERVICE_DIR", "/opt/apps/roboticsservice"))
    venv = Path(os.environ.get("ROLLIO_PIPER_VENV", str(REPO_ROOT / "robots/piper/.venv")))
    dist = PACKAGE_ROOT / "dist"
    dist.mkdir(exist_ok=True)
    # Temporary staging is removed automatically, so the deliverable contains no build tree.
    with tempfile.TemporaryDirectory(prefix="rollio-piper-package-") as tmp:
        stage = Path(tmp) / NAME
        stage.mkdir()
        for name in BINARIES:
            copy(cfg.target_build_dir / name, stage / "bin" / name)
        copy_python(stage, venv)
        copy_xrobot(stage, service)
        copy(REPO_ROOT / "ui/web/dist", stage / "share/ui/web/dist")
        copy(REPO_ROOT / "bfbs", stage / "share/bfbs")
        copy(REPO_ROOT / "LICENSE", stage / "LICENSE")
        copy(REPO_ROOT / "robots/piper/device-info.json", stage / "config/device-info.json")
        for name in ("subscribe_state.py",):
            copy(REPO_ROOT / "robots/piper/examples" / name, stage / "tools" / name)
        copy(
            REPO_ROOT / "robots/piper/scripts/check_motion_state.py",
            stage / "tools/check_motion_state.py",
        )
        for name in ("rollio-piper", "bundle.py", "使用说明.md"):
            copy(PACKAGE_ROOT / "templates" / name, stage / name)
        config = (REPO_ROOT / "config/xrobot-piper.toml").read_text()
        config = config.replace(
            str(REPO_ROOT / "robots/piper/.venv/bin/rollio-device-piper"),
            "__BUNDLE_ROOT__/bin/rollio-device-piper",
        )
        config = config.replace(
            str(REPO_ROOT / "robots/piper/device-info.json"),
            "__BUNDLE_ROOT__/config/device-info.json",
        )
        config = config.replace(
            'driver = "xrobot"',
            'driver = "xrobot"\nexecutable = "__BUNDLE_ROOT__/bin/rollio-device-xrobot"\nsdk_library = "__BUNDLE_ROOT__/xrobot/SDK/x64/libPXREARobotSDK.so"',
        )
        (stage / "config/xrobot-piper.toml").write_text(config)
        wrapper = stage / "bin/rollio-device-piper"
        wrapper.write_text(
            '#!/bin/bash\nset -euo pipefail\nroot="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"\nexec "$root/rollio-piper" piper "$@"\n'
        )
        wrapper.chmod(0o755)
        (stage / "rollio-piper").chmod(0o755)
        # Strip copies only. Never alter source binaries / installed Python / service.
        for path in stage.rglob("*"):
            if path.is_file() and not path.is_symlink() and is_elf(path):
                subprocess.run(["strip", "--strip-unneeded", str(path)], check=True)
        # Reject accidental home-path references in the operational configuration.
        assert "/home/yeti" not in config
        write_manifest(stage, cfg)
        subprocess.run([str(stage / "rollio-piper"), "doctor"], check=True)
        archive = dist / f"{NAME}.tar.gz"
        with tarfile.open(archive, "w:gz", compresslevel=6) as tar:
            tar.add(
                stage,
                arcname=NAME,
                filter=lambda info: (
                    None
                    if any(
                        p in {".runtime", "logs", "output", "__pycache__"}
                        for p in Path(info.name).parts
                    )
                    else info
                ),
            )
    with archive.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    archive.with_suffix(archive.suffix + ".sha256").write_text(f"{digest}  {archive.name}\n")
    copy(PACKAGE_ROOT / "templates/使用说明.md", dist / "PiPER遥操使用说明.md")
    print(f"Created {archive} ({archive.stat().st_size / 1024**2:.1f} MiB)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Read-only source packaging; writes only this folder and temporary staging"
    )
    parser.add_argument("verb", choices=["package"])
    parser.add_argument(
        "--release", action="store_true", help="use existing target/release binaries"
    )
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()
    package(Config(build_type="release" if args.release else "debug", dry_run=args.dry_run))
