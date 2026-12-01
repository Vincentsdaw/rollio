"""Build the single unified CI / devcontainer image from `Dockerfile`.

One toolchain-only image (host amd64 + arm64 cross) is used by every CI job and
as the devcontainer base. The arm64 target links against an external rootfs, so
the image bakes in no target OS libs beyond the 24.04 host.
"""

from __future__ import annotations

import os

from . import shell
from .config import REPO_ROOT

DEFAULT_IMAGE = "rollio-ci-build:dev"


def _proxy_build_args() -> list[str]:
    args: list[str] = []
    for var in ("HTTP_PROXY", "HTTPS_PROXY", "http_proxy", "https_proxy", "NO_PROXY", "no_proxy"):
        val = os.environ.get(var)
        if val:
            args += ["--build-arg", f"{var}={val}"]
    return args


def build() -> None:
    docker = os.environ.get("DOCKER", "docker")
    image = os.environ.get("ROLLIO_CI_IMAGE") or os.environ.get("CI_IMAGE") or DEFAULT_IMAGE
    dockerfile = REPO_ROOT / "Dockerfile"
    if not dockerfile.is_file():
        shell.die(f"missing {dockerfile}")
    net = ["--network", "host"] if os.environ.get("ROLLIO_DOCKER_HOST_NET") else []
    shell.run(
        [docker, "build", *net, *_proxy_build_args(), "-f", str(dockerfile), "-t", image, "."],
        cwd=REPO_ROOT,
    )
    shell.log(f"built {image}")
