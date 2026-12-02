"""The arch/profile build matrix -- the Python replacement for the Makefile's
`ifeq ($(TARGET_ARCH),...)` / `ifeq ($(BUILD_TYPE),...)` blocks.

A single `Config` object is computed once from the parsed CLI flags (with
`BUILD_TYPE` / `TARGET_ARCH` / `CMAKE_BUILD_JOBS` / `ROLLIO_BUILD_CORACAM` env
fallbacks for backwards compatibility) and threaded through every verb.

Key change vs. the Makefile: a single shared `CARGO_TARGET_DIR` (`<repo>/target`)
is used for *all* cargo invocations -- the root workspace, the
`airbot-play-plan` submodule build, and the iceoryx2 CLI/zenoh
workspaces. Identical crate+feature builds (notably the iceoryx2 library, built
~3x before) are then compiled once, and every produced binary lands in one
predictable directory, so packaging no longer copies binaries between trees.
"""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path

from . import shell

REPO_ROOT = Path(__file__).resolve().parents[1]


def pkg_config_libdir(sysroot: str) -> str:
    """pkg-config search dirs inside an external arm64 rootfs."""
    return ":".join(
        [
            f"{sysroot}/usr/lib/aarch64-linux-gnu/pkgconfig",
            f"{sysroot}/usr/share/pkgconfig",
            f"{sysroot}/usr/lib/pkgconfig",
            f"{sysroot}/opt/ros/humble/lib/aarch64-linux-gnu/pkgconfig",
        ]
    )


CORA_EXCLUDE_PKGS = [
    "cora-bridge",
    "cora-relay-client",
    "imu-cora",
    "tactile-cora",
    "gripper-cora",
    "metadata-cora",
    "button-cora",
    "camera-cora",
]


def host_arch() -> str:
    out = shell.capture(["dpkg", "--print-architecture"])
    return out or "amd64"


@dataclass
class Config:
    arch: str = "amd64"  # amd64 | arm64
    build_type: str = "debug"  # debug | release
    jobs: int = 0
    coracam: bool = True
    dry_run: bool = False
    # Optional override path to an external arm64 rootfs used as the cross
    # sysroot + dpkg-shlibdeps chroot. Default behaviour (auto-discovery of
    # /usr/aarch64-linux-gnu + multiarch :arm64) is preserved when unset.
    arm64_sysroot: str = ""

    host: str = field(default_factory=host_arch)

    def __post_init__(self) -> None:
        if self.build_type not in ("debug", "release"):
            shell.die(f"Unsupported BUILD_TYPE={self.build_type}; supported: debug release")
        if self.arch not in ("amd64", "arm64"):
            shell.die(f"Unsupported TARGET_ARCH={self.arch}; supported: amd64 arm64")
        if self.jobs <= 0:
            self.jobs = shell.nproc()
        if not self.arm64_sysroot:
            self.arm64_sysroot = os.environ.get("ROLLIO_ARM64_SYSROOT", "")

    # ── profile ──────────────────────────────────────────────────────
    @property
    def profile_subdir(self) -> str:
        return self.build_type

    @property
    def cmake_build_type(self) -> str:
        return "Release" if self.build_type == "release" else "Debug"

    @property
    def cargo_profile_args(self) -> list[str]:
        return ["--release"] if self.build_type == "release" else []

    # ── arch ─────────────────────────────────────────────────────────
    @property
    def is_cross(self) -> bool:
        return self.arch != self.host

    @property
    def rust_target(self) -> str:
        return "aarch64-unknown-linux-gnu" if self.arch == "arm64" else ""

    @property
    def cargo_target_args(self) -> list[str]:
        return ["--target", self.rust_target] if self.rust_target else []

    @property
    def deb_arch(self) -> str:
        return self.arch

    @property
    def gnu_triple(self) -> str:
        return "aarch64-linux-gnu" if self.arch == "arm64" else "x86_64-linux-gnu"

    @property
    def npm_platform_args(self) -> list[str]:
        return ["--cpu=arm64", "--os=linux", "--libc=glibc"] if self.arch == "arm64" else []

    @property
    def cargo_target_dir(self) -> Path:
        """Single shared target dir for all cargo invocations (dedup + one
        predictable output location)."""
        return REPO_ROOT / "target"

    @property
    def target_build_dir(self) -> Path:
        base = self.cargo_target_dir
        if self.rust_target:
            return base / self.rust_target / self.profile_subdir
        return base / self.profile_subdir

    # iceoryx2 CLI + zenoh tools now share the same target dir as everything
    # else (CARGO_TARGET_DIR is global), so their binaries land beside the
    # rollio-* ones.
    @property
    def iox2_cli_build_dir(self) -> Path:
        return self.target_build_dir

    @property
    def iox2_zenoh_build_dir(self) -> Path:
        return self.target_build_dir

    @property
    def cameras_build_dir(self) -> Path:
        return REPO_ROOT / f"cameras/build-{self.arch}-{self.build_type}"

    @property
    def cmake_toolchain_args(self) -> list[str]:
        if self.arch == "arm64":
            # Resolve libusb against the external rootfs when one is provided,
            # else the host multiarch tree.
            usb_prefix = f"{self.arm64_sysroot}/usr" if self.arm64_sysroot else "/usr"
            return [
                f"-DCMAKE_TOOLCHAIN_FILE={REPO_ROOT}/cmake/aarch64-linux-gnu.cmake",
                f"-DLIBUSB_LIB={usb_prefix}/lib/aarch64-linux-gnu/libusb-1.0.so",
                f"-DLIBUSB_INC={usb_prefix}/include/libusb-1.0",
            ]
        return ["-DCMAKE_C_COMPILER=clang", "-DCMAKE_CXX_COMPILER=clang++"]

    @property
    def cargo_exclude_x5(self) -> list[str]:
        # rollio-encoder-x5 is arm64-only (Horizon X5 VPU).
        return ["--exclude", "rollio-encoder-x5"] if self.arch != "arm64" else []

    @property
    def cargo_exclude_cora(self) -> list[str]:
        if self.coracam:
            return []
        out: list[str] = []
        for pkg in CORA_EXCLUDE_PKGS:
            out += ["--exclude", pkg]
        return out

    # ── shared env for cargo / cmake sub-builds ──────────────────────
    @property
    def cora_sdk_root(self) -> Path:
        return REPO_ROOT / f"prebuilt/cora-sdk-{self.deb_arch}/opt/cora"

    def cargo_env(self) -> dict[str, str]:
        """Env layered onto cargo invocations: shared target dir + the
        Pinocchio cross toolchain hint + cora SDK root + build jobs."""
        env: dict[str, str] = {
            "CARGO_TARGET_DIR": str(self.cargo_target_dir),
            "CORA_SDK_ROOT": str(self.cora_sdk_root),
            "AIRBOT_PINOCCHIO_BUILD_JOBS": str(self.jobs),
        }
        if self.is_cross:
            env["AIRBOT_PINOCCHIO_CMAKE_TOOLCHAIN_FILE"] = str(
                REPO_ROOT / "cmake/aarch64-linux-gnu.cmake"
            )
        # Opt-in external arm64 rootfs: the cross-wrappers + cmake toolchain pick
        # up ROLLIO_ARM64_SYSROOT and add --sysroot for C/C++; here we also point
        # rustc's own link step, bindgen, and pkg-config at the rootfs. Default
        # (unset) leaves the auto-discovery path untouched.
        if self.arch == "arm64" and self.arm64_sysroot:
            sysroot = self.arm64_sysroot
            env["ROLLIO_ARM64_SYSROOT"] = sysroot
            env["BINDGEN_EXTRA_CLANG_ARGS_aarch64-unknown-linux-gnu"] = (
                f"--target=aarch64-linux-gnu --sysroot={sysroot}"
            )
            # Replaces (not augments) the .cargo/config.toml rustflags for this
            # target, so re-state the base flags and add the link sysroot.
            env["CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_RUSTFLAGS"] = " ".join(
                [
                    "-Clink-arg=--target=aarch64-linux-gnu",
                    "-Clink-arg=-fuse-ld=lld",
                    f"-Clink-arg=--sysroot={sysroot}",
                ]
            )
            env["PKG_CONFIG_SYSROOT_DIR_aarch64-unknown-linux-gnu"] = sysroot
            env["PKG_CONFIG_LIBDIR_aarch64-unknown-linux-gnu"] = pkg_config_libdir(sysroot)
            # Point the airbot/Pinocchio shim cc-build + its cmake sub-build at
            # the sysroot's deps (urdfdom, eigen) instead of the host /usr tree.
            # Otherwise the shim is compiled with -I /usr/include (host glibc
            # 2.39 headers), which pulls bits/ headers absent from the target
            # glibc 2.35 (e.g. bits/stdint-least.h).
            env["AIRBOT_PINOCCHIO_DEP_PREFIX"] = f"{sysroot}/usr"
            env["AIRBOT_EIGEN3_INCLUDE_DIR"] = f"{sysroot}/usr/include/eigen3"
        return env

    @property
    def shlibdeps_chroot(self) -> str:
        """The external rootfs doubles as the dpkg-shlibdeps chroot for cross
        packaging when provided (otherwise the host multiarch DB is used)."""
        if self.arch == "arm64" and self.arm64_sysroot:
            return self.arm64_sysroot
        return os.environ.get("ROLLIO_DEB_SHLIBDEPS_CHROOT", "")


def from_args(args) -> Config:
    """Build a Config from argparse Namespace + env fallbacks."""
    arch = args.arch or os.environ.get("TARGET_ARCH") or host_arch()
    if getattr(args, "release", False):
        build_type = "release"
    else:
        build_type = os.environ.get("BUILD_TYPE", "debug")
    jobs = args.jobs or int(os.environ.get("CMAKE_BUILD_JOBS", "0") or 0)
    coracam_env = os.environ.get("ROLLIO_BUILD_CORACAM", "ON")
    coracam = not getattr(args, "no_coracam", False) and coracam_env != "OFF"
    return Config(
        arch=arch,
        build_type=build_type,
        jobs=jobs,
        coracam=coracam,
        dry_run=getattr(args, "dry_run", False),
    )
