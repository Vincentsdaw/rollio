"""Invalidate cached AIRBOT Pinocchio outputs when native inputs change.

GitLab caches the shared Cargo target directory. Cargo's restored build-script
fingerprints can otherwise keep a pre-static Pinocchio build alive even after
the AIRBOT submodule switches to ``BUILD_SHARED_LIBS=OFF``. The resulting
binaries depend on private ``libpinocchio_*.so`` files that are neither staged
nor valid Debian package dependencies.
"""

from __future__ import annotations

import hashlib
import shutil
from pathlib import Path

from . import shell
from .config import REPO_ROOT, Config

AIRBOT_ROOT = REPO_ROOT / "third_party/airbot-play-rust"


def _native_source_key() -> str:
    digest = hashlib.sha256()
    inputs = [
        AIRBOT_ROOT / "build.rs",
        AIRBOT_ROOT / "third_party/pinocchio/src/CMakeLists.txt",
    ]
    inputs.extend(path for path in (AIRBOT_ROOT / "ffi").rglob("*") if path.is_file())
    for path in sorted(inputs):
        digest.update(str(path.relative_to(AIRBOT_ROOT)).encode())
        digest.update(path.read_bytes())

    pinocchio_revision = shell.capture(
        ["git", "rev-parse", "HEAD"],
        cwd=AIRBOT_ROOT / "third_party/pinocchio",
    )
    digest.update(pinocchio_revision.encode())
    return digest.hexdigest()


def purge_native_cache(target_root: Path) -> None:
    """Remove cached AIRBOT build-script outputs without touching other crates."""
    patterns = (
        "**/build/airbot_play_rust-*",
        "**/.fingerprint/airbot_play_rust-*",
        "**/deps/airbot_play_rust-*",
        "**/deps/libairbot_play_rust-*",
    )
    matches = {path for pattern in patterns for path in target_root.glob(pattern)}
    for path in sorted(matches, key=lambda candidate: len(candidate.parts), reverse=True):
        if shell.DRY_RUN:
            shell.log(f"airbot-native-cache: would remove {path}")
        elif path.is_dir():
            shutil.rmtree(path, ignore_errors=True)
        else:
            path.unlink(missing_ok=True)


def prepare(cfg: Config) -> None:
    """Refresh stale native outputs before Cargo evaluates its fingerprints."""
    key = _native_source_key()
    stamp = cfg.cargo_target_dir / f".airbot-native-cache-{cfg.deb_arch}"
    previous = stamp.read_text(encoding="utf-8").strip() if stamp.is_file() else ""
    if previous == key:
        return

    shell.log("airbot-native-cache: native inputs changed; clearing stale Pinocchio outputs")
    purge_native_cache(cfg.cargo_target_dir)
    if not shell.DRY_RUN:
        stamp.parent.mkdir(parents=True, exist_ok=True)
        stamp.write_text(key + "\n", encoding="utf-8")
