#!/usr/bin/env python3
"""Upload GitLab package artifacts and create a release with package links."""

from __future__ import annotations

import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from urllib.parse import quote

REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_NAME = "airbot-play-rust"


def die(message: str) -> None:
    print(f"ci-publish-gitlab-release: {message}", file=sys.stderr)
    raise SystemExit(1)


def require_env(key: str) -> str:
    value = os.environ.get(key)
    if not value:
        die(f"missing required env: {key}")
    return value


def load_env_file(path: Path) -> None:
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        os.environ.setdefault(key, value)


def run_version_helper() -> None:
    env_file = REPO_ROOT / "ci-version.env"
    if not env_file.exists():
        subprocess.run(
            [sys.executable, str(REPO_ROOT / "scripts/ci_set_release_version.py")],
            check=True,
            cwd=REPO_ROOT,
        )
    load_env_file(env_file)


def curl(*args: str, capture_output: bool = False) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        ["curl", *args],
        check=not capture_output,
        cwd=REPO_ROOT,
        text=True,
        capture_output=capture_output,
    )


def find_artifacts(root: Path) -> list[Path]:
    if not root.is_dir():
        die(f"missing artifact root: {root}")
    files = [path for path in root.rglob("*.deb") if path.is_file()]
    if not files:
        die(f"no .deb files under {root}")
    return sorted(files, key=lambda path: path.as_posix())


def main() -> int:
    os.chdir(REPO_ROOT)
    run_version_helper()

    api_v4_url = require_env("CI_API_V4_URL").rstrip("/")
    project_id = quote(require_env("CI_PROJECT_ID"), safe="")
    job_token = require_env("CI_JOB_TOKEN")
    tag = require_env("CI_COMMIT_TAG")
    package_version = quote(require_env("AIRBOT_PLAY_RUST_VERSION"), safe="")

    artifact_root = REPO_ROOT / os.environ.get("CI_ARTIFACT_ROOT", "ci-artifacts")
    artifacts = find_artifacts(artifact_root)
    uploaded_names: set[str] = set()
    links: list[dict[str, str]] = []
    for file in artifacts:
        rel = file.relative_to(artifact_root).as_posix()
        if file.name in uploaded_names:
            print(f"skipping duplicate package basename {rel}", flush=True)
            continue
        uploaded_names.add(file.name)
        registry_name = quote(file.name, safe="")
        upload_url = (
            f"{api_v4_url}/projects/{project_id}/packages/generic/"
            f"{PACKAGE_NAME}/{package_version}/{registry_name}"
        )
        print(f"uploading {rel}", flush=True)
        curl(
            "--fail",
            "--silent",
            "--show-error",
            "--header",
            f"JOB-TOKEN: {job_token}",
            "--upload-file",
            str(file),
            "--output",
            os.devnull,
            upload_url,
        )
        links.append({"name": file.name, "url": upload_url, "link_type": "package"})

    payload = {
        "name": f"Airbot Play Rust {tag}",
        "tag_name": tag,
        "description": (
            f"Debian packages for AIRBOT Play Rust CLI tools ({tag}). "
            "Install with `apt` from the linked generic packages or download the `.deb` artifacts."
        ),
        "assets": {"links": links},
    }
    release_url = f"{api_v4_url}/projects/{project_id}/releases"
    with (
        tempfile.NamedTemporaryFile("w", encoding="utf-8") as payload_file,
        tempfile.NamedTemporaryFile("w+", encoding="utf-8") as response_file,
    ):
        json.dump(payload, payload_file, sort_keys=True)
        payload_file.flush()
        result = curl(
            "--silent",
            "--show-error",
            "--write-out",
            "%{http_code}",
            "--request",
            "POST",
            "--header",
            f"JOB-TOKEN: {job_token}",
            "--header",
            "Content-Type: application/json",
            "--data",
            f"@{payload_file.name}",
            "--output",
            response_file.name,
            release_url,
            capture_output=True,
        )
        response_file.seek(0)
        response_body = response_file.read()

    if result.returncode != 0 or result.stdout.strip() != "201":
        if result.stderr:
            print(result.stderr, file=sys.stderr, end="")
        if response_body:
            print(response_body, file=sys.stderr, end="")
        die(f"GitLab release create failed with HTTP {result.stdout.strip() or 'unknown'}")

    print(f"created GitLab release for {tag}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
