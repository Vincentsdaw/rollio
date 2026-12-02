"""Prepare the Cora / Fast-DDS SDK from a prebuilt arch-matched deb.

Idempotent: skips when CORACAM is off or the selected deb is already
extracted; re-extracts when `prebuilt/cora-sdk_*_<arch>.deb` changes and
drops stale `cora_bridge_shim` cmake caches in `target/`.
"""

from __future__ import annotations

import shutil
from pathlib import Path

from . import shell
from .config import REPO_ROOT, Config

# Cargo build-script output dirs for crates that compile `libcora_bridge_shim`.
_BRIDGE_BUILD_PREFIXES = (
    "cora-bridge-",
    "imu-cora-",
    "gripper-cora-",
    "tactile-cora-",
    "metadata-cora-",
)


def _sdk_deb(deb_arch: str) -> Path | None:
    ref = REPO_ROOT / "prebuilt" / f"cargo-cache-key-{deb_arch}"
    if ref.is_file():
        for line in ref.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if line.endswith(".deb"):
                candidate = REPO_ROOT / "prebuilt" / line
                if candidate.is_file():
                    return candidate
                break
    matches = sorted((REPO_ROOT / "prebuilt").glob(f"cora-sdk_*_{deb_arch}.deb"))
    return matches[-1] if matches else None


def _stamp_path(sdk_dir: Path) -> Path:
    return sdk_dir / ".extracted-deb-stamp"


def _stamp_key(deb: Path) -> str:
    stat = deb.stat()
    return f"{deb.name}:{stat.st_mtime_ns}:{stat.st_size}"


def _read_stamp(sdk_dir: Path) -> str | None:
    stamp = _stamp_path(sdk_dir)
    if not stamp.is_file():
        return None
    return stamp.read_text(encoding="utf-8").strip()


def _write_stamp(sdk_dir: Path, deb: Path) -> None:
    if shell.DRY_RUN:
        return
    sdk_dir.mkdir(parents=True, exist_ok=True)
    _stamp_path(sdk_dir).write_text(_stamp_key(deb) + "\n", encoding="utf-8")


def purge_cora_bridge_caches(cargo_target_dir: Path | None = None) -> None:
    """Remove cmake-rs output for Cora bridge crates under `target/`."""
    root = cargo_target_dir or (REPO_ROOT / "target")
    if not root.is_dir():
        return
    for build_dir in root.rglob("build"):
        if build_dir.parent.name not in ("release", "debug"):
            continue
        for entry in build_dir.iterdir():
            if not any(entry.name.startswith(prefix) for prefix in _BRIDGE_BUILD_PREFIXES):
                continue
            if shell.DRY_RUN:
                shell.log(f"prepare-cora-sdk: would clear stale cmake cache {entry}")
            else:
                shutil.rmtree(entry, ignore_errors=True)
                shell.log(f"prepare-cora-sdk: cleared stale cmake cache {entry.name}")


def _extract(deb: Path, sdk_dir: Path, sdk_config: Path) -> None:
    shell.log(f"prepare-cora-sdk: extracting {deb.name} -> {sdk_dir.relative_to(REPO_ROOT)}")
    if not shell.DRY_RUN:
        shutil.rmtree(sdk_dir, ignore_errors=True)
    shell.ensure_dir(sdk_dir)
    shell.run(["dpkg-deb", "-x", str(deb), str(sdk_dir)])
    if not shell.DRY_RUN and not sdk_config.is_file():
        shell.die(f"prepare-cora-sdk: missing {sdk_config} after extraction")
    _write_stamp(sdk_dir, deb)


_PREPARED: set[str] = set()


def prepare(cfg: Config) -> None:
    if cfg.deb_arch in _PREPARED:
        return
    _PREPARED.add(cfg.deb_arch)
    if not cfg.coracam:
        shell.log("prepare-cora-sdk: ROLLIO_BUILD_CORACAM=OFF; skip")
        return

    sdk_dir = REPO_ROOT / f"prebuilt/cora-sdk-{cfg.deb_arch}"
    sdk_root = sdk_dir / "opt/cora"
    sdk_config = sdk_root / "lib/cmake/cora/coraConfig.cmake"

    deb = _sdk_deb(cfg.deb_arch)
    if deb is None or not deb.is_file():
        if sdk_config.is_file():
            shell.log(f"prepare-cora-sdk: found {sdk_root.relative_to(REPO_ROOT)}")
            return
        shell.die(
            "prepare-cora-sdk: missing "
            f"{sdk_config}\n"
            f"  add prebuilt/cora-sdk_*_{cfg.deb_arch}.deb or pass --no-coracam "
            "(ROLLIO_BUILD_CORACAM=OFF)"
        )

    key = _stamp_key(deb)
    if sdk_config.is_file() and _read_stamp(sdk_dir) == key:
        shell.log(f"prepare-cora-sdk: up to date ({deb.name})")
        return

    if sdk_config.is_file():
        shell.log(f"prepare-cora-sdk: {deb.name} differs from extracted SDK; re-extracting")
        purge_cora_bridge_caches(cfg.cargo_target_dir)

    _extract(deb, sdk_dir, sdk_config)
