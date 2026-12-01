"""Populate `.sysroot/<triple>/` from `prebuilt/` archives (arch-aware).

amd64 builds only the `x86_64-linux-gnu` tree (cora-sdk + libdataloop, a few
MB) -- consumed by `storage/dataloop/build.rs` and `do_env`'s `LD_LIBRARY_PATH`.

arm64 additionally applies two clearly-separated kinds of fix-ups:

  * UPSTREAM-GAP overlays -- jammy packages the minimal `dr-system` runtime image
    omits. Two groups: build dependencies (Boost, urdfdom, eigen, ffmpeg
    avfilter/swscale, libusb, the gcc-11/glibc dev stack) that the rust + C++ +
    Pinocchio cross build needs; and packaging tooling (dpkg-dev + its
    perl/binutils closure) that `dpkg-shlibdeps` needs when it runs *inside* the
    sysroot via qemu during `build.py package`. These shrink as a future
    dr-system ships them.
  * ASSEMBLY-INVARIANT fix-ups -- needed for any sysroot assembled by extracting
    loose `.deb`s, regardless of upstream: the device-root `system/` flatten, the
    ELF-interpreter symlink (`_link_loader`), and the unversioned `.so` symlinks.

Everything is idempotent (guarded by on-disk sentinels), so re-running -- or a
refreshed upstream rootfs -- neither double-applies nor breaks. The same
`.sysroot/aarch64-linux-gnu` tree doubles as the external link rootfs +
dpkg-shlibdeps chroot when `ROLLIO_ARM64_SYSROOT` points at it.
"""

from __future__ import annotations

import os
import shutil
import tempfile
from pathlib import Path

from . import apt, shell
from .config import REPO_ROOT, Config

PREBUILT = REPO_ROOT / "prebuilt"
SYSROOT = REPO_ROOT / ".sysroot"

_TRIPLE = {"amd64": "x86_64-linux-gnu", "arm64": "aarch64-linux-gnu"}

# ════════════════════════════════════════════════════════════════════════════
# UPSTREAM-GAP overlays  (jammy :arm64 / Architecture:all packages)
# ════════════════════════════════════════════════════════════════════════════
# These exist ONLY because the prebuilt dr-system rootfs is a minimal runtime
# image: it lacks -dev headers/libs and packaging tooling. `apt-get download`
# does not resolve dependencies, so every needed package -- including the runtime
# soname libs a `-dev` package would normally pull -- is listed explicitly. As a
# future dr-system starts shipping these, the corresponding entries can shrink.
#
# arch-specific packages come from ubuntu-ports (arm64); `Architecture: all`
# packages come from the main archive (resolved/pinned dynamically, see
# apt.download_arch_all).

# ── build dependencies: headers/libs the rust + C++ + Pinocchio build needs ──
_BUILD_PORTS = [
    # In-sysroot jammy gcc-11 + glibc dev stack so the cross-wrappers can pin
    # clang to it (--gcc-install-dir) instead of the host's glibc-2.39 cross-gcc,
    # whose headers inject symbols (e.g. __isoc23_strtol) the target 2.35 lacks.
    "libc6-dev:arm64",
    "libstdc++-11-dev:arm64",
    "libgcc-11-dev:arm64",
    # Boost: headers + filesystem/serialization/system component .so + runtime
    # (.so.1.74.0); atomic is filesystem's NEEDED runtime dep.
    "libboost1.74-dev:arm64",
    "libboost-filesystem1.74-dev:arm64",
    "libboost-filesystem1.74.0:arm64",
    "libboost-serialization1.74-dev:arm64",
    "libboost-serialization1.74.0:arm64",
    "libboost-system1.74-dev:arm64",
    "libboost-system1.74.0:arm64",
    "libboost-atomic1.74.0:arm64",
    # ffmpeg pieces dr-system omits (rollio-encoder filter + software-scaling);
    # libavfilter.pc Requires.private pulls swscale + postproc.
    "libavfilter-dev:arm64",
    "libavfilter7:arm64",
    "libswscale-dev:arm64",
    "libswscale5:arm64",
    "libpostproc-dev:arm64",
    "libpostproc55:arm64",
    # urdfdom: -dev symlinks + the four runtime soname libs Pinocchio links.
    "liburdfdom-dev:arm64",
    "liburdfdom-model3.0:arm64",
    "liburdfdom-model-state3.0:arm64",
    "liburdfdom-sensor3.0:arm64",
    "liburdfdom-world3.0:arm64",
    "libtinyxml2-dev:arm64",
    "libconsole-bridge-dev:arm64",
    # librealsense links libusb (dr-system has the runtime, not the -dev symlink).
    "libusb-1.0-0-dev:arm64",
]
_BUILD_MAIN = [  # Architecture: all
    "libeigen3-dev",
    "liburdfdom-headers-dev",
]

# ── packaging tooling: dpkg-shlibdeps + its perl/binutils closure, run INSIDE
#    the sysroot (qemu binfmt) by `build.py package --arch arm64` for the deb ──
_PKG_PORTS = [
    "dpkg:arm64",
    "perl:arm64",
    "perl-base:arm64",
    "libperl5.34:arm64",
    "binutils:arm64",
    "binutils-common:arm64",
    "binutils-aarch64-linux-gnu:arm64",  # provides /usr/bin/objdump
    "libbinutils:arm64",
    "libctf0:arm64",
    "libctf-nobfd0:arm64",
    "libjansson4:arm64",
    "libzstd1:arm64",
    "zlib1g:arm64",
]
_PKG_MAIN = [  # Architecture: all
    "dpkg-dev",  # /usr/bin/dpkg-shlibdeps
    "libdpkg-perl",  # Dpkg::* perl modules
    "perl-modules-5.34",
]


def remove(cfg: Config | None = None, *, all_archs: bool = False) -> None:
    """Drop `.sysroot/` (all archs) or one arch's triple tree + stamp."""
    if all_archs or cfg is None:
        if shell.DRY_RUN:
            shell.log(f"would remove {SYSROOT}")
            return
        shutil.rmtree(SYSROOT, ignore_errors=True)
        return

    triple = _TRIPLE[cfg.arch]
    stamp = SYSROOT / f".stamp-{cfg.arch}"
    root = SYSROOT / triple
    if shell.DRY_RUN:
        shell.log(f"would remove {root} and {stamp}")
        return
    shutil.rmtree(root, ignore_errors=True)
    stamp.unlink(missing_ok=True)


def setup(cfg: Config | None = None, *, force: bool = False) -> None:
    """Assemble `.sysroot/<triple>/` for `cfg.arch` (default: host)."""
    if cfg is None:
        cfg = Config()

    triple = _TRIPLE[cfg.arch]
    root = SYSROOT / triple
    stamp = SYSROOT / f".stamp-{cfg.arch}"

    if force:
        remove(cfg)

    if not force and not _needs_rebuild(stamp):
        shell.log(f"sysroot: up to date for {cfg.arch} (stamp newer than all prebuilt archives)")
        return

    shell.log(f"sysroot: populating .sysroot/{triple}/ from prebuilt/ ...")
    if not shell.DRY_RUN:
        shutil.rmtree(root, ignore_errors=True)
        for sub in ("usr/lib", "usr/include", "usr/lib/cmake"):
            (root / sub).mkdir(parents=True, exist_ok=True)

    _extract_debs(triple, root)
    _extract_cora_tarballs(triple, root)

    if cfg.arch == "arm64":
        # upstream-gap overlay (fills what the minimal dr-system rootfs omits)
        _flatten_system_dir(root)
        _overlay_jammy_arm64(root)
        # assembly-invariant fixups (needed for any deb-extracted cross sysroot)
        _usrmerge_lib(root)

    _make_so_symlinks(root)

    if not shell.DRY_RUN:
        SYSROOT.mkdir(parents=True, exist_ok=True)
        stamp.touch()
    shell.log("sysroot: done.")


def _needs_rebuild(stamp: Path) -> bool:
    """True unless `stamp` exists and is newer than every prebuilt archive."""
    if not stamp.is_file():
        return True
    stamp_mtime = stamp.stat().st_mtime
    for pat in ("*.deb", "cora_*.tar.gz"):
        for f in PREBUILT.glob(pat):
            if f.stat().st_mtime > stamp_mtime:
                return True
    return False


def _deb_triple(deb_arch: str) -> str:
    # Arch-independent device packages (e.g. dr-system-jammy_*_all.deb) belong in
    # the external arm64 (jammy/X5) rootfs used as the cross link sysroot.
    return {
        "amd64": "x86_64-linux-gnu",
        "arm64": "aarch64-linux-gnu",
        "all": "aarch64-linux-gnu",
    }.get(deb_arch, "")


def _extract_debs(triple: str, root: Path) -> None:
    for deb in sorted(PREBUILT.glob("*.deb")):
        base = deb.name
        deb_arch = base.rsplit("_", 1)[-1][: -len(".deb")]
        if _deb_triple(deb_arch) != triple:
            continue
        shell.log(f"  deb: {base} -> .sysroot/{triple}/")
        shell.run(["dpkg-deb", "-x", str(deb), str(root)])


def _extract_cora_tarballs(triple: str, root: Path) -> None:
    """Extract `cora_<arch>.tar.gz` (outer holds a nested cora-sdk tarball)."""
    tar_triple = {"x86_64": "x86_64-linux-gnu", "aarch64": "aarch64-linux-gnu"}
    for outer in sorted(PREBUILT.glob("cora_*.tar.gz")):
        base = outer.name
        tar_arch = base[len("cora_") : -len(".tar.gz")]
        if tar_triple.get(tar_arch) != triple:
            continue
        shell.log(f"  cora: {base} -> .sysroot/{triple}/")
        if shell.DRY_RUN:
            continue
        tmp = Path(tempfile.mkdtemp())
        try:
            shell.run(["tar", "xzf", str(outer), "-C", str(tmp)])
            inner = next(tmp.rglob("cora-sdk_*_linux_*.tar.gz"), None)
            if inner is None:
                shell.warn(f"    warning: no nested cora-sdk tarball found in {base}")
                continue
            shell.run(["tar", "xzf", str(inner), "-C", str(tmp)])
            sdk_dir = next(
                (p for p in tmp.iterdir() if p.is_dir() and p.name.startswith("cora-sdk_")),
                None,
            )
            if sdk_dir is None:
                shell.warn("    warning: no cora-sdk directory found after extraction")
                continue
            libdir = sdk_dir / "opt/cora/lib"
            incdir = sdk_dir / "opt/cora/include"
            if libdir.is_dir():
                shell.run(["cp", "-a", f"{libdir}/.", str(root / "usr/lib")])
            if incdir.is_dir():
                shell.run(["cp", "-a", f"{incdir}/.", str(root / "usr/include")])
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


def _flatten_system_dir(root: Path) -> None:
    """Lift a device-root deb's `system/` payload up to the tree root.

    `dr-system-jammy_*_all.deb` installs under `system/{usr,opt,...}` rather than
    at the sysroot root; pkg-config, clang --sysroot, and dpkg-shlibdeps all
    expect a normal FHS layout (`usr/lib/...`, not `system/usr/lib/...`).
    """
    sysdir = root / "system"
    if not sysdir.is_dir():
        return
    shell.log(f"  flatten: {root.name}/system/ -> {root.name}/")
    shell.run(["cp", "-a", f"{sysdir}/.", str(root)])
    if not shell.DRY_RUN:
        shutil.rmtree(sysdir, ignore_errors=True)


def _overlay_jammy_arm64(root: Path) -> None:
    """Overlay the jammy packages dr-system omits (build deps + packaging tools).

    Cross-only, amd64-host-only, idempotent. Skip with `ROLLIO_SYSROOT_SKIP_JAMMY_DEV`.
    Build deps are fatal (the cross build needs them); packaging tooling is only
    needed by `build.py package`, so its absence warns rather than dies.
    """
    if os.environ.get("ROLLIO_SYSROOT_SKIP_JAMMY_DEV"):
        return
    host = shell.capture(["dpkg", "--print-architecture"]) or "unknown"
    if host != "amd64" or not (root / "usr").is_dir():
        return

    lib = root / "usr/lib/aarch64-linux-gnu"
    boost_hdr = root / "usr/include/boost/filesystem.hpp"
    boost_lib = lib / "libboost_filesystem.so"
    avfilter_pc = lib / "pkgconfig/libavfilter.pc"
    shlibdeps = root / "usr/bin/dpkg-shlibdeps"

    # `*.exists()` follows symlinks, so a dangling `.so` (missing runtime soname
    # package) is correctly treated as "not done".
    def _build_done() -> bool:
        return boost_hdr.is_file() and boost_lib.exists() and avfilter_pc.is_file()

    def _pkg_done() -> bool:
        return shlibdeps.is_file()

    if _build_done() and _pkg_done():
        shell.log("  jammy-dev: build + packaging overlays already present; skipping")
        return
    if shutil.which("apt-get") is None:
        shell.warn("  jammy-dev: apt-get not available; skipping overlay")
        return

    shell.log(f"  jammy-dev: overlaying jammy packages into .sysroot/{root.name}/ ...")
    apt.ensure_cross_apt("arm64", host)

    ports_uri = apt.ports_mirror()
    main_uri = apt.main_mirror()
    suites = "jammy jammy-updates jammy-security"
    ports_src = apt.deb822_source(
        ports_uri, "arm64", suites=suites, components="main restricted universe multiverse"
    )
    main_src = apt.deb822_source(main_uri, "amd64", suites=suites, components="main universe")

    cache = REPO_ROOT / ".cache"
    if not shell.DRY_RUN:
        cache.mkdir(parents=True, exist_ok=True)
        tmp = Path(tempfile.mkdtemp(prefix="sysroot-overlay.", dir=cache))
    else:
        tmp = cache / "sysroot-overlay.dryrun"

    try:
        # arch-specific from ports; Architecture:all from main (version-pinned).
        # check=False on both: fatality is decided by the sentinels below so a
        # missing packaging tool does not abort a build-only sysroot.
        apt.download_debs(
            ports_src, [*_BUILD_PORTS, *_PKG_PORTS], tmp, label="jammy-ports", check=False
        )
        apt.download_arch_all(
            main_src, [*_BUILD_MAIN, *_PKG_MAIN], tmp, label="jammy-main", check=False
        )
        for deb in sorted(tmp.glob("*.deb")):
            shell.log(f"    dpkg-deb -x {deb.name}")
            shell.run(["dpkg-deb", "-x", str(deb), str(root)])
    finally:
        if not shell.DRY_RUN:
            shutil.rmtree(tmp, ignore_errors=True)

    if shell.DRY_RUN:
        return
    if not _build_done():
        shell.die(
            "  jammy-dev: build -dev packages still missing after overlay; arm64 build will fail\n"
            f"  hint: ensure the CI image can reach {ports_uri} and {main_uri}"
        )
    if not _pkg_done():
        shell.warn(
            "  jammy-dev: dpkg-shlibdeps not staged into the sysroot; "
            "`build.py package --arch arm64` will fail at shlibdeps"
        )


def _usrmerge_lib(root: Path) -> None:
    """usr-merge the arm64 lib dir + ELF loader (assembly-invariant).

    Independent of upstream contents: libc6-dev ships GNU-ld linker scripts
    (`libc.so`, `libm.so`, ...) that `GROUP` absolute `/lib/<triple>/lib*.so.N`
    and `AS_NEEDED ( /lib/ld-linux-aarch64.so.1 )`. A sysroot assembled by
    extracting loose `.deb`s keeps `/lib` as a real directory (those runtime libs
    live only under `/usr/lib/<triple>`), so the scripts' paths dangle and both
    the cross link (under `--sysroot`) and the qemu chroot fail. Mirror
    `/lib/<triple>` onto `/usr/lib/<triple>` and point the loader at the real
    file, using RELATIVE symlinks so they resolve under both roots. Idempotent.
    """
    triple = "aarch64-linux-gnu"
    libdir = root / "lib" / triple
    usrlibdir = root / "usr/lib" / triple
    loader_rel = f"../usr/lib/{triple}/ld-linux-aarch64.so.1"
    if not usrlibdir.is_dir():
        return

    if libdir.is_dir() and not libdir.is_symlink():
        shell.log(f"  usrmerge: /lib/{triple} -> ../usr/lib/{triple}")
        if not shell.DRY_RUN:
            for entry in libdir.iterdir():
                dest = usrlibdir / entry.name
                if not dest.exists() and not dest.is_symlink():
                    shutil.move(str(entry), str(dest))
            shutil.rmtree(libdir)
            libdir.symlink_to(f"../usr/lib/{triple}")

    if (usrlibdir / "ld-linux-aarch64.so.1").exists():
        loader = root / "lib/ld-linux-aarch64.so.1"
        shell.log(f"  loader: /lib/ld-linux-aarch64.so.1 -> {loader_rel}")
        if not shell.DRY_RUN:
            if loader.exists() or loader.is_symlink():
                loader.unlink()
            loader.symlink_to(loader_rel)


def _make_so_symlinks(root: Path) -> None:
    """Create unversioned `libfoo.so` symlinks where only `libfoo.so.X` exists."""
    for versioned in root.rglob("*.so.*"):
        if versioned.is_dir():
            continue
        filename = versioned.name
        # Strip all version suffixes: libfoo.so.1.2.3 -> libfoo.so
        bare = filename.split(".", 1)[0] + ".so"
        link = versioned.parent / bare
        if link.exists() or link.is_symlink():
            continue
        shell.log(f"  symlink: {bare} -> {filename}")
        if not shell.DRY_RUN:
            link.symlink_to(filename)
