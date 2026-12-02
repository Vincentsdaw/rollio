"""C++ camera drivers: cmake configure/build, ctest, clang-format."""

from __future__ import annotations

import os

from . import cora, shell, version
from .config import REPO_ROOT, Config

_FORMAT_ROOTS = ["cameras", "cpp/common"]
_FORMAT_EXTS = {".cpp", ".h", ".hpp"}


def build(cfg: Config) -> None:
    cora.prepare(cfg)
    build_dir = cfg.cameras_build_dir
    configure = [
        "cmake",
        "-B",
        str(build_dir),
        "-S",
        "cameras",
        *cfg.cmake_toolchain_args,
        f"-DCMAKE_BUILD_TYPE={cfg.cmake_build_type}",
        f"-DROLLIO_VERSION={version.field('rollio')}",
    ]
    build_time = os.environ.get("ROLLIO_BUILD_TIME", "").strip()
    if build_time:
        configure.append(f"-DROLLIO_BUILD_TIME={build_time}")
    configure += [
        f"-DROLLIO_BUILD_CORACAM={'ON' if cfg.coracam else 'OFF'}",
        f"-DROLLIO_CORA_SDK_ROOT={cfg.cora_sdk_root}",
    ]
    shell.run(configure)
    shell.run(["cmake", "--build", str(build_dir), "--parallel", str(cfg.jobs)])


def test(cfg: Config) -> None:
    build(cfg)
    if cfg.is_cross:
        shell.log(
            f"cpp-test: cross arch={cfg.arch} on host={cfg.host}; compile-only (no native runner)"
        )
        return
    shell.run(["ctest", "--test-dir", str(cfg.cameras_build_dir), "--output-on-failure"])


def _format_files() -> list[str]:
    files: list[str] = []
    for root in _FORMAT_ROOTS:
        base = REPO_ROOT / root
        if not base.exists():
            continue
        for path in base.rglob("*"):
            if path.suffix not in _FORMAT_EXTS or not path.is_file():
                continue
            # Skip any cmake build tree (cameras/build*, cameras/*/build*).
            if any(part.startswith("build") for part in path.relative_to(REPO_ROOT).parts):
                continue
            files.append(str(path))
    return sorted(files)


def _clang_format(write: bool) -> None:
    shell.require_cmd("clang-format", "install via `build.py deps`")
    files = _format_files()
    if not files:
        return
    args = ["clang-format", "--style=file"]
    args += ["-i"] if write else ["--dry-run", "--Werror"]
    shell.run([*args, *files])


def lint(cfg: Config) -> None:
    _clang_format(write=False)


def fmt(cfg: Config) -> None:
    _clang_format(write=True)
