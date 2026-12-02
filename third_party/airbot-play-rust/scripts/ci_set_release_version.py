#!/usr/bin/env python3
"""Derive CI package versions and stamp release-tag builds."""

from __future__ import annotations

import os
import re
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
CARGO_TOML = REPO_ROOT / "Cargo.toml"


def read_package_version(path: Path) -> str:
    in_package = False
    for line in path.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            in_package = stripped == "[package]"
            continue
        if in_package:
            match = re.match(r'\s*version\s*=\s*"([^"]+)"', line)
            if match:
                return match.group(1)
    return "1.0.0"


def stamp_package_version(path: Path, version: str) -> None:
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    in_package = False
    for idx, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("[") and stripped.endswith("]"):
            in_package = stripped == "[package]"
            continue
        if in_package and re.match(r"\s*version\s*=", line):
            lines[idx] = re.sub(
                r'(^\s*version\s*=\s*")[^"]*(".*$)',
                rf"\g<1>{version}\2",
                line,
            )
            path.write_text("".join(lines), encoding="utf-8")
            return
    raise SystemExit(f"{path.relative_to(REPO_ROOT)}: missing [package] version")


def write_env_file(path: Path, package_version: str, deb_version: str) -> None:
    path.write_text(
        f"AIRBOT_PLAY_RUST_VERSION={package_version}\nDEB_VERSION={deb_version}\n",
        encoding="utf-8",
    )


def main() -> int:
    os.chdir(REPO_ROOT)
    env_file = REPO_ROOT / os.environ.get("CI_VERSION_ENV_FILE", "ci-version.env")
    tag = os.environ.get("CI_COMMIT_TAG", "")

    if tag:
        if not re.fullmatch(r"v?[0-9]+\.[0-9]+\.[0-9]+", tag):
            print(f"release tags must be vX.Y.Z or X.Y.Z; got {tag}", file=sys.stderr)
            return 2
        package_version = tag.removeprefix("v")
        deb_version = f"{package_version}-1"
        if os.environ.get("AIRBOT_PLAY_RUST_SKIP_VERSION_STAMP", "0") != "1":
            stamp_package_version(CARGO_TOML, package_version)
    else:
        base_version = os.environ.get(
            "AIRBOT_PLAY_RUST_VERSION", read_package_version(CARGO_TOML)
        )
        package_version = f"{base_version}-ci.{os.environ.get('CI_PIPELINE_IID', '0')}"
        deb_version = os.environ.get(
            "DEB_VERSION",
            f"{base_version}~ci.{os.environ.get('CI_PIPELINE_IID', '0')}",
        )
        stamp_package_version(CARGO_TOML, package_version)

    write_env_file(env_file, package_version, deb_version)
    print(f"AIRBOT_PLAY_RUST_VERSION={package_version}")
    print(f"DEB_VERSION={deb_version}")
    print(f"wrote {env_file.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
