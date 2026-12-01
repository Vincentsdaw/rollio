"""Apt prerequisites for the chosen target arch.

The host (amd64) list is always installed; arm64 layers the cross toolchain +
multiarch :arm64 dev libs on top. Rust (cargo/rustc), Node (node/npm) and `uv`
come from rustup / nvm / pipx, not apt — except the arm64 cross **rustup target**,
which `install()` adds when `--arch arm64`.
"""

from __future__ import annotations

from . import apt, shell
from .config import Config

ARM64_RUST_TARGET = "aarch64-unknown-linux-gnu"

# Each entry maps onto something concrete the build needs -- see the comments in
# the old Makefile `deps` recipe for the per-package rationale.
HOST_PKGS = [
    "patch",
    "dpkg-dev",
    "file",
    "cmake",
    "ninja-build",
    "pkg-config",
    "nasm",
    "clang",
    "clang-format",
    "lld",
    "libclang-dev",
    "llvm",
    "libstdc++-13-dev",
    "libavcodec-dev",
    "libavformat-dev",
    "libavutil-dev",
    "libavfilter-dev",
    "libavdevice-dev",
    "libswscale-dev",
    "liburdfdom-dev",
    "libtinyxml2-dev",
    "libeigen3-dev",
    "libboost-filesystem-dev",
    "libboost-serialization-dev",
    "libusb-1.0-0-dev",
    "libudev-dev",
    "git",
]

ARM64_PKGS = [
    "crossbuild-essential-arm64",
    "qemu-user-static",
    "binfmt-support",
    "dpkg-cross",
    "libstdc++-13-dev:arm64",
    "libavcodec-dev:arm64",
    "libavformat-dev:arm64",
    "libavutil-dev:arm64",
    "libavfilter-dev:arm64",
    "libavdevice-dev:arm64",
    "libswscale-dev:arm64",
    "liburdfdom-dev:arm64",
    "libtinyxml2-dev:arm64",
    "libeigen3-dev:arm64",
    "libboost-filesystem-dev:arm64",
    "libboost-serialization-dev:arm64",
    "libusb-1.0-0-dev:arm64",
    "libudev-dev:arm64",
]


def _ensure_rust_cross_target() -> None:
    shell.require_cmd("rustup", "install via https://rustup.rs/")
    shell.run(["rustup", "target", "add", ARM64_RUST_TARGET])


def install(cfg: Config) -> None:
    apt.ensure_cross_apt(cfg.arch, cfg.host)
    sudo = apt.sudo_prefix()
    shell.run([*sudo, "apt-get", "update"])
    shell.run([*sudo, "apt-get", "install", "-y", "--no-install-recommends", *HOST_PKGS])
    if cfg.arch == "arm64":
        shell.run([*sudo, "apt-get", "install", "-y", "--no-install-recommends", *ARM64_PKGS])
        _ensure_rust_cross_target()
