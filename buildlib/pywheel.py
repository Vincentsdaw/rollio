"""Python wheel packaging -- the Python port of build.sh's wheel paths.

Builds the Nero, iceoryx2 (maturin), and policy-client wheels. Wheel versions
come from the git-derived version via `SETUPTOOLS_SCM_PRETEND_VERSION`, so they
stay aligned with the deb version without depending on CI clone depth.
"""

from __future__ import annotations

import os
import shutil

from . import shell, version
from .config import REPO_ROOT, Config
from .deb import DEB_DIST, STAGING, Ctx, _generate_provenance


def _scm_env() -> dict[str, str]:
    return {"SETUPTOOLS_SCM_PRETEND_VERSION": version.field("pep440")}


def _wheel_builder() -> tuple[list[str], str]:
    if shutil.which("uv"):
        return ["uv", "build", "--wheel"], "--out-dir"
    try:
        import build  # noqa: F401

        return ["python3", "-m", "build", "--wheel"], "--outdir"
    except ImportError:
        shell.die("need uv (preferred) or python3-build for wheels; try `pipx install uv`")
        raise  # unreachable


def build_nero(cfg: Config) -> None:
    if not (REPO_ROOT / "robots/nero/pyproject.toml").is_file():
        shell.die("robots/nero/pyproject.toml not found")
    ctx = Ctx.make(cfg)
    _generate_provenance(ctx)
    builder, out_flag = _wheel_builder()
    wheel_src = STAGING / "nero-wheel-src"
    shutil.rmtree(wheel_src, ignore_errors=True)
    STAGING.mkdir(parents=True, exist_ok=True)
    shutil.copytree(REPO_ROOT / "robots/nero", wheel_src, symlinks=True)
    assets = wheel_src / "src/rollio_device_nero/assets"
    assets.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ctx.provenance_file, assets / "build-provenance.txt")
    DEB_DIST.mkdir(parents=True, exist_ok=True)
    shell.log(f"Building Nero wheel via {' '.join(builder)}")
    shell.run([*builder, out_flag, str(DEB_DIST), str(wheel_src)], extra_env=_scm_env())


def build_policy_client(cfg: Config) -> None:
    src = REPO_ROOT / "robots/policy-client"
    if not (src / "pyproject.toml").is_file():
        shell.die(f"{src}/pyproject.toml not found")
    builder, out_flag = _wheel_builder()
    DEB_DIST.mkdir(parents=True, exist_ok=True)
    shell.log(f"Building rollio-policy-client wheel via {' '.join(builder)}")
    shell.run([*builder, out_flag, str(DEB_DIST), str(src)], extra_env=_scm_env())


def build_iceoryx2_python(cfg: Config) -> None:
    shell.require_cmd("uv", "needed for the iceoryx2 wheel; try `pipx install uv`")
    host = shell.capture(["dpkg", "--print-architecture"]) or "unknown"
    if cfg.deb_arch == "arm64" and host != "arm64":
        rc = shell.run(
            ["dpkg", "-s", "crossbuild-essential-arm64"], check=False, quiet=True
        ).returncode
        if rc != 0:
            shell.die(
                "crossbuild-essential-arm64 required for iceoryx2 arm64 wheel; "
                "run `build.py deps --arch arm64`"
            )
    src = REPO_ROOT / "third_party/iceoryx2/iceoryx2-ffi/python"
    if not (src / "pyproject.toml").is_file():
        shell.die(f"{src}/pyproject.toml not found")
    DEB_DIST.mkdir(parents=True, exist_ok=True)
    maturin_args = ["build", "--release", "--out", str(DEB_DIST)]
    if cfg.deb_arch == "arm64" and host != "arm64":
        maturin_args += ["--target", "aarch64-unknown-linux-gnu"]
        shell.log(f"Cross-compiling iceoryx2 wheel for DEB_ARCH={cfg.deb_arch} (host={host})")
    else:
        shell.log(f"Building iceoryx2 Python wheel (DEB_ARCH={cfg.deb_arch} host={host})")
    env = dict(os.environ)
    env.pop("_PYTHON_HOST_PLATFORM", None)
    env["CARGO_TARGET_DIR"] = str(cfg.cargo_target_dir)
    shell.run(
        [
            "uv",
            "run",
            "--directory",
            str(src),
            "--with",
            "maturin>=1.8,<2",
            "maturin",
            *maturin_args,
        ],
        env=env,
    )
    _assert_iceoryx2_wheel_arch(cfg)


def _assert_iceoryx2_wheel_arch(cfg: Config) -> None:
    if shell.DRY_RUN:
        return
    tag = {"arm64": "aarch64", "amd64": "x86_64"}.get(cfg.deb_arch)
    if tag is None:
        shell.log(f"DEB_ARCH={cfg.deb_arch}: skipping iceoryx2 wheel arch sanity check")
        return
    wheels = sorted(DEB_DIST.glob("iceoryx2-*.whl"))
    if not wheels:
        shell.die(f"no iceoryx2-*.whl found in {DEB_DIST}")
    if tag not in wheels[-1].name:
        shell.die(
            f"iceoryx2 wheel {wheels[-1].name} missing platform tag *{tag}* (DEB_ARCH={cfg.deb_arch})"
        )
