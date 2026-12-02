"""Debian packaging -- the Python port of build.sh's deb path.

Stages already-built artifacts into `rollio_<ver>_<arch>.deb` (+ the optional
`rollio-cora` deb), computing Depends via dpkg-shlibdeps over the staged
`usr/bin/` ELFs. Does NOT compile -- run `build.py build` first.

The `debian/` and `debian-cora/` templates are used verbatim; only the
orchestration moved from bash to Python.
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from . import shell, version
from .config import REPO_ROOT, Config

STAGING = REPO_ROOT / ".deb-staging"
DEB_DIST = REPO_ROOT / "dist"

CORE_BINS = [
    "rollio",
    "rollio-encoder",
    "rollio-visualizer",
    "rollio-control-server",
    "rollio-web-gateway",
    "rollio-teleop-router",
    "rollio-episode-lerobot",
    "rollio-episode-mcap",
    "rollio-storage-local",
    "rollio-storage-local-lerobot",
    "rollio-storage-dataloop",
    "rollio-monitor",
    "rollio-device-pseudo",
    "rollio-device-airbot-play",
    "rollio-device-airbot-replay",
    "airbot-play-plan",
    "rollio-device-v4l2",
    "rollio-device-paxini-high-speed",
    "rollio-device-cmd",
    "rollio-device-cmd-native",
    "rollio-bus-tap",
    "rollio-test-publisher",
    "rollio-episode-cli",
]
CORA_BINS = [
    "rollio-cora-bridge",
    "rollio-device-imu-cora",
    "rollio-device-tactile-cora",
    "rollio-device-gripper-cora",
    "rollio-device-metadata-cora",
    "rollio-device-button-cora",
    # camera-cora is now a cargo crate (cameras/camera_cora/), not a CMake C++
    # target, so its binary lands in the cargo target dir alongside the other
    # cora device bins — not under cameras/build-*/.
    "rollio-device-camera-cora",
]
CAMERA_BINS = ["realsense/rollio-device-realsense"]
# No CMake-built cora camera binary: camera-cora moved to the cargo workspace
# (see CORA_BINS above). Kept empty so the staging/assert loops are no-ops.
CORA_CAMERA_BINS: list[str] = []
IOX2_CLI_BINS = ["iox2", "iox2-node", "iox2-service", "iox2-config", "iox2-tunnel"]
IOX2_ZENOH_BINS = ["iox2-tunnel-zenoh"]
SHLIBDEPS_EXCLUDE = ["rollio-encoder", "rollio-storage-dataloop"]


@dataclass
class Ctx:
    cfg: Config
    deb_version: str
    target_dir: Path
    cameras_build_dir: Path
    cora_sdk_root: Path
    core_bins: list[str] = field(default_factory=list)
    cora_bins: list[str] = field(default_factory=list)
    shlibdeps_exclude: list[str] = field(default_factory=list)
    provenance_file: Path = STAGING / "build-provenance.txt"

    @classmethod
    def make(cls, cfg: Config) -> Ctx:
        core = list(CORE_BINS)
        excl = list(SHLIBDEPS_EXCLUDE)
        if cfg.deb_arch == "arm64":
            core.append("rollio-encoder-x5")
            excl.append("rollio-encoder-x5")
        return cls(
            cfg=cfg,
            deb_version=version.field("deb"),
            target_dir=cfg.target_build_dir,
            cameras_build_dir=cfg.cameras_build_dir,
            cora_sdk_root=cfg.cora_sdk_root,
            core_bins=core,
            cora_bins=list(CORA_BINS),
            shlibdeps_exclude=excl,
        )


# ── filesystem helpers ───────────────────────────────────────────────
def _install(src: Path, dst: Path, mode: int) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)
    os.chmod(dst, mode)


def _copytree(src: Path, dst: Path) -> None:
    shutil.copytree(src, dst, dirs_exist_ok=True, symlinks=True)


def _skip_camera(entry: str) -> bool:
    return os.environ.get("ROLLIO_SKIP_CAMERAS", "") == "1"


# ── preflight / asserts ──────────────────────────────────────────────
def _preflight_deb() -> None:
    shell.require_cmd("dpkg-deb", "apt install dpkg-dev")
    shell.require_cmd("dpkg-shlibdeps", "apt install dpkg-dev")
    shell.require_cmd("file", "apt install file")


def _assert_core_built(ctx: Ctx) -> None:
    for b in ctx.core_bins:
        if not os.access(ctx.target_dir / b, os.X_OK):
            shell.die(f"missing {ctx.target_dir / b} -- run `build.py build` first")
    for entry in CAMERA_BINS:
        path = ctx.cameras_build_dir / entry
        if os.access(path, os.X_OK):
            continue
        if _skip_camera(entry):
            shell.warn(f"skipping {path} (ROLLIO_SKIP_CAMERAS=1)")
        else:
            shell.die(f"missing {path} -- run `build.py build` (cpp) first")
    must_exist = [
        REPO_ROOT / "ui/web/dist",
        REPO_ROOT / "ui/terminal/dist",
        REPO_ROOT / "ui/terminal/dist/index.js",
        REPO_ROOT / "ui/terminal/dist/native-rust.worker.js",
        REPO_ROOT / "ui/terminal/dist/package.json",
        REPO_ROOT / "ui/terminal/native/rollio-native-ascii.node",
    ]
    for p in must_exist:
        if not p.exists():
            shell.die(f"missing {p} -- run `build.py build` (ui) first")
    if not list((REPO_ROOT / "bfbs").glob("*.bfbs")):
        shell.die("missing bfbs/*.bfbs -- vendored FlatBuffer schema files not found")
    sharp = REPO_ROOT / "ui/terminal/.deb-vendor/node_modules/sharp/package.json"
    if not sharp.is_file():
        shell.die(
            "missing ui/terminal/.deb-vendor/node_modules/sharp -- run `build.py build` (ui) first"
        )
    img = REPO_ROOT / "ui/terminal/.deb-vendor/node_modules/@img"
    if not (img.is_dir() and list(img.glob("sharp-*"))):
        shell.die(
            "missing ui/terminal/.deb-vendor/node_modules/@img/sharp-* -- rebuild ui on the target arch"
        )
    _assert_sharp_arch(ctx)


def _assert_sharp_arch(ctx: Ctx) -> None:
    base = REPO_ROOT / "ui/terminal/.deb-vendor/node_modules/@img"
    if ctx.cfg.deb_arch == "arm64":
        native, libvips = "sharp-linux-arm64", "sharp-libvips-linux-arm64"
    elif ctx.cfg.deb_arch == "amd64":
        native, libvips = "sharp-linux-x64", "sharp-libvips-linux-x64"
    else:
        shell.log(f"DEB_ARCH={ctx.cfg.deb_arch}: skipping @img/sharp-* arch sanity check")
        return
    if not (base / native).is_dir():
        shell.die(
            f"missing {base / native} for DEB_ARCH={ctx.cfg.deb_arch} -- rebuild ui on the target arch"
        )
    if not (base / libvips).is_dir():
        shell.die(
            f"missing {base / libvips} for DEB_ARCH={ctx.cfg.deb_arch} -- rebuild ui on the target arch"
        )


def _assert_cora_built(ctx: Ctx) -> None:
    for b in ctx.cora_bins:
        if not os.access(ctx.target_dir / b, os.X_OK):
            shell.die(f"missing {ctx.target_dir / b} -- build with CORACAM on first")
    for entry in CORA_CAMERA_BINS:
        path = ctx.cameras_build_dir / entry
        if os.access(path, os.X_OK):
            continue
        if _skip_camera(entry):
            shell.warn(f"skipping {path} (ROLLIO_SKIP_CAMERAS=1)")
        else:
            shell.die(f"missing {path} -- build cpp with CORACAM on first")
    if not (ctx.cora_sdk_root / "lib").is_dir():
        shell.die(f"missing Cora SDK lib dir: {ctx.cora_sdk_root / 'lib'} -- run cora prep")


# ── provenance ───────────────────────────────────────────────────────
def _generate_provenance(ctx: Ctx) -> None:
    script = REPO_ROOT / "scripts/write-build-provenance.sh"
    if not os.access(script, os.X_OK):
        shell.die("missing scripts/write-build-provenance.sh")
    ctx.provenance_file.parent.mkdir(parents=True, exist_ok=True)
    extra = {"ROLLIO_BUILD_TYPE": ctx.cfg.build_type}
    t = os.environ.get("BUILD_PROVENANCE_TIME_UTC") or os.environ.get("ROLLIO_BUILD_TIME")
    if t:
        extra["BUILD_PROVENANCE_TIME_UTC"] = t
    shell.run([str(script), str(ctx.provenance_file)], extra_env=extra)


# ── shlibdeps ────────────────────────────────────────────────────────
def _find_bin_elfs(root: Path, exclude: list[str]) -> list[str]:
    elfs: list[str] = []
    bindir = root / "usr/bin"
    if not bindir.is_dir():
        return elfs
    for f in sorted(bindir.iterdir()):
        if not f.is_file():
            continue
        if f.name in exclude:
            continue
        kind = subprocess.run(["file", "-b", str(f)], text=True, capture_output=True).stdout
        if re.search(r"ELF.*(executable|shared object)", kind):
            elfs.append(str(f.resolve()))
    return elfs


def _run_shlibdeps(ctx: Ctx, root: Path, subst: Path, pkg: str) -> None:
    subst_abs = Path(os.path.abspath(subst))
    root_abs = root.resolve()
    ctldir = STAGING.resolve() / f".shlibdeps-{pkg}"
    shutil.rmtree(ctldir, ignore_errors=True)
    (ctldir / "debian").mkdir(parents=True, exist_ok=True)
    (ctldir / "debian/control").write_text(
        f"""Source: {pkg}
Section: video
Priority: optional
Maintainer: Rollio Maintainers <rollio@localhost>

Package: {pkg}
Architecture: any
Description: shlibdeps stub for {pkg}
 Synthetic control file used only by build.py to satisfy dpkg-shlibdeps.
""",
        encoding="utf-8",
    )
    if subst_abs.exists():
        subst_abs.unlink()

    elfs = _find_bin_elfs(root_abs, ctx.shlibdeps_exclude)
    if not elfs:
        shell.die(f"no ELFs found under {root}/usr/bin for shlibdeps")

    host = shell.capture(["dpkg", "--print-architecture"]) or ctx.cfg.deb_arch
    extra_args: list[str] = []
    private_lib_dirs: list[str] = []
    cora_lib = root_abs / "opt/cora/lib"
    if cora_lib.is_dir():
        private_lib_dirs.append(str(cora_lib))
        extra_args.append(f"-l{cora_lib}")
    if ctx.cfg.deb_arch != host:
        extra_args.append("--ignore-missing-info")
        shell.log(f"Cross-arch shlibdeps: DEB_ARCH={ctx.cfg.deb_arch} host={host}")

    chroot = ctx.cfg.shlibdeps_chroot
    if chroot:
        _run_shlibdeps_in_chroot(chroot, ctldir, subst_abs, private_lib_dirs, elfs)
        return

    shell.run(
        ["dpkg-shlibdeps", *extra_args, f"-T{subst_abs}", "-pshlibs", *elfs],
        cwd=ctldir,
    )


def _run_shlibdeps_in_chroot(
    chroot_root: str, ctldir: Path, subst_abs: Path, private_lib_dirs: list[str], elfs: list[str]
) -> None:
    chroot = Path(chroot_root)
    if not chroot.is_dir():
        shell.die(f"ROLLIO_DEB_SHLIBDEPS_CHROOT={chroot_root} is not a directory")
    shell.require_cmd("sudo", "needed to bind-mount and chroot")
    # The chroot runs the rootfs's native (aarch64) /bin/sh + dpkg-shlibdeps, so
    # the host kernel must have qemu-<arch> registered with binfmt_misc. Without
    # it the chroot dies with a cryptic "Exec format error"; surface the real
    # cause + remediation instead.
    interp = "ld-linux-aarch64.so.1" if (chroot / "lib/ld-linux-aarch64.so.1").exists() else ""
    qemu_reg = Path("/proc/sys/fs/binfmt_misc/qemu-aarch64")
    host = shell.capture(["dpkg", "--print-architecture"]) or ""
    if interp and host != "arm64" and not qemu_reg.exists():
        shell.die(
            "cross dpkg-shlibdeps needs qemu-aarch64 registered with binfmt_misc to run the "
            "arm64 rootfs under chroot, but /proc/sys/fs/binfmt_misc/qemu-aarch64 is absent.\n"
            "  Register it on the runner host (persists until reboot), e.g.:\n"
            "    docker run --privileged --rm tonistiigi/binfmt --install arm64\n"
            "  (the unified CI image already ships qemu-user-static; only the binfmt "
            "registration is host-side)."
        )
    shell.log(f"Running dpkg-shlibdeps inside chroot {chroot_root}")
    rel_workdir = f".rollio-shlibdeps-{os.getpid()}"
    in_chroot = chroot / rel_workdir
    shell.run(["sudo", "mkdir", "-p", str(in_chroot)])
    shell.run(["sudo", "cp", "-a", f"{ctldir}/.", f"{in_chroot}/"])
    elf_args: list[str] = []
    for i, elf in enumerate(elfs):
        rel = f"elf-{i}-{Path(elf).name}"
        shell.run(["sudo", "cp", elf, str(in_chroot / rel)])
        elf_args.append(f"/{rel_workdir}/{rel}")
    private_args: list[str] = []
    for i, d in enumerate(private_lib_dirs):
        if not Path(d).is_dir():
            continue
        rel = f"private-lib-{i}"
        shell.run(["sudo", "mkdir", "-p", str(in_chroot / rel)])
        shell.run(["sudo", "cp", "-a", f"{d}/.", f"{in_chroot / rel}/"])
        private_args.append(f"-l/{rel_workdir}/{rel}")
    shell.run(["sudo", "cp", str(subst_abs), str(in_chroot / "substvars")], check=False)
    inner = (
        f"cd /{rel_workdir} && dpkg-shlibdeps --ignore-missing-info "
        f"{' '.join(private_args)} -Tsubstvars -pshlibs {' '.join(elf_args)}"
    )
    shell.run(["sudo", "chroot", str(chroot), "/bin/sh", "-c", inner])
    if not shell.DRY_RUN and (in_chroot / "substvars").exists():
        shell.run(["sudo", "cp", str(in_chroot / "substvars"), str(subst_abs)])
    shell.run(["sudo", "rm", "-rf", str(in_chroot)])


def _extract_shlibs_depends(subst: Path) -> str:
    try:
        for line in subst.read_text(encoding="utf-8").splitlines():
            if line.startswith("shlibs:Depends="):
                return line.split("=", 1)[1]
    except OSError:
        pass
    return ""


# ── debian template rendering ────────────────────────────────────────
def _stage_debian_template(
    ctx: Ctx, root: Path, shlibs: str, template_dir: Path, cora_sdk_depends: str = ""
) -> None:
    shlibs_suffix = f", {shlibs}" if shlibs else ""
    if not template_dir.is_dir():
        shell.die(f"missing {template_dir}/ template")
    control_in = template_dir / "DEBIAN/control.in"
    if not control_in.is_file():
        shell.die(f"missing {control_in}")

    shell.log(f"Copying {template_dir.name}/ template into {root}")
    _copytree(template_dir, root)
    # Normalize modes (git does not track dir modes; dpkg-deb rejects 0777 DEBIAN).
    for p in root.rglob("*"):
        if p.is_dir():
            os.chmod(p, 0o755)
    for p in (root / "DEBIAN").iterdir():
        if p.is_file():
            os.chmod(p, 0o644)
    for script in ("preinst", "postinst", "prerm", "postrm", "config"):
        sp = root / "DEBIAN" / script
        if sp.is_file():
            os.chmod(sp, 0o755)

    for junk in (root / "README.md", root / "DEBIAN/control.in"):
        if junk.exists():
            junk.unlink()

    text = control_in.read_text(encoding="utf-8")
    text = (
        text.replace("@DEB_VERSION@", ctx.deb_version)
        .replace("@DEB_ARCH@", ctx.cfg.deb_arch)
        .replace("@SHLIBS@", shlibs)
        .replace("@SHLIBS_SUFFIX@", shlibs_suffix)
        .replace("@CORA_SDK_DEPENDS@", cora_sdk_depends)
    )
    control = root / "DEBIAN/control"
    control.write_text(text, encoding="utf-8")
    os.chmod(control, 0o644)


def _select_cora_sdk_deb(ctx: Ctx) -> Path | None:
    """Select the same pinned SDK deb used by ``prepare-cora-sdk``."""
    # Keep package metadata tied to the artifact selected by cora.prepare().
    # The cargo cache key is the build system's primary pin; the arch-specific
    # pointer is retained as a fallback for older checkouts.
    for ref_name in (
        f"cargo-cache-key-{ctx.cfg.deb_arch}",
        f"cora-sdk-{ctx.cfg.deb_arch}.deb-ref",
    ):
        ref = REPO_ROOT / "prebuilt" / ref_name
        if not ref.is_file():
            continue
        for line in ref.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or not line.endswith(".deb"):
                continue
            candidate = REPO_ROOT / "prebuilt" / line
            if candidate.is_file():
                return candidate
            break
    matches = sorted((REPO_ROOT / "prebuilt").glob(f"cora-sdk_*_{ctx.cfg.deb_arch}.deb"))
    return matches[-1] if matches else None


def _detect_cora_sdk_depends(ctx: Ctx) -> str:
    override = os.environ.get("CORA_SDK_DEPENDS")
    if override:
        return override
    pkg, ver = "cora-sdk", ""
    deb = _select_cora_sdk_deb(ctx)
    if deb is not None:
        pkg = shell.capture(["dpkg-deb", "-f", str(deb), "Package"]) or pkg
        ver = shell.capture(["dpkg-deb", "-f", str(deb), "Version"])
    # The bridge is linked against this SDK's Fast-DDS ABI. An exact package
    # dependency prevents apt from satisfying it with an incompatible SDK.
    return f"{pkg} (= {ver})" if ver else pkg


def _cora_runtime_wrapper(name: str) -> str:
    """Return a wrapper that pins Cora's ABI before launching a Cora ELF."""
    return (
        "#!/bin/sh\n"
        "# Auto-generated by build.py. cora-sdk supplies /opt/cora.\n"
        "# Keep the SDK ahead of ROS/robot-app libraries and preload its stable\n"
        "# symlinks so the participant uses one consistent ABI.\n"
        "set -eu\n\n"
        'CORA_LIB_DIR="/opt/cora/lib"\n'
        f'REAL_BRIDGE="/usr/libexec/rollio/{name}"\n\n'
        'CORA_PRELOAD="$CORA_LIB_DIR/libcora_framework.so:$CORA_LIB_DIR/libfastrtps.so:$CORA_LIB_DIR/libfastcdr.so"\n'
        'for library in "$CORA_LIB_DIR/libcora_framework.so" "$CORA_LIB_DIR/libfastrtps.so" "$CORA_LIB_DIR/libfastcdr.so"; do\n'
        '    if [ ! -r "$library" ]; then\n'
        "        printf '%s\\n' \"rollio-cora: missing $library (install cora-sdk)\" >&2\n"
        "        exit 127\n"
        "    fi\n"
        "done\n\n"
        'LD_LIBRARY_PATH="$CORA_LIB_DIR:/opt/robot_app/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"\n'
        'if [ -n "${LD_PRELOAD:-}" ]; then\n'
        '    LD_PRELOAD="$CORA_PRELOAD:$LD_PRELOAD"\n'
        "else\n"
        '    LD_PRELOAD="$CORA_PRELOAD"\n'
        "fi\n"
        "export LD_LIBRARY_PATH LD_PRELOAD\n"
        'exec "$REAL_BRIDGE" "$@"\n'
    )


def _stage_cora_wrappers(root: Path) -> None:
    names = [
        "rollio-cora-bridge",
        "rollio-device-camera-cora",
        "rollio-device-imu-cora",
        "rollio-device-tactile-cora",
        "rollio-device-gripper-cora",
        "rollio-device-metadata-cora",
        "rollio-device-button-cora",
    ]
    present = [n for n in names if os.access(root / "usr/bin" / n, os.X_OK)]
    if not present:
        return
    libexec = root / "usr/libexec/rollio"
    libexec.mkdir(parents=True, exist_ok=True)
    for name in present:
        wrapper = root / "usr/bin" / name
        real = libexec / name
        shutil.move(str(wrapper), str(real))
        wrapper.write_text(_cora_runtime_wrapper(name), encoding="utf-8")
        os.chmod(wrapper, 0o755)


# ── builders ─────────────────────────────────────────────────────────
def build_core(ctx: Ctx) -> Path:
    _preflight_deb()
    _assert_core_built(ctx)
    _generate_provenance(ctx)
    staging = STAGING / "rollio"
    shell.log(f"Staging rollio -> {staging}")
    shutil.rmtree(staging, ignore_errors=True)
    for sub in ("usr/bin", "usr/share/rollio/ui/web", "usr/share/rollio/ui/terminal"):
        (staging / sub).mkdir(parents=True, exist_ok=True)

    for b in ctx.core_bins:
        _install(ctx.target_dir / b, staging / "usr/bin" / b, 0o755)
    for entry in CAMERA_BINS:
        src = ctx.cameras_build_dir / entry
        if src.is_file():
            _install(src, staging / "usr/bin" / Path(entry).name, 0o755)
        else:
            shell.warn(f"skipping {entry} (not built)")
    for b in IOX2_CLI_BINS + IOX2_ZENOH_BINS:
        src = ctx.target_dir / b
        if os.access(src, os.X_OK):
            _install(src, staging / "usr/bin" / b, 0o755)
        else:
            shell.warn(f"skipping iox2 tool {b} (not built; run the build verb)")

    _copytree(REPO_ROOT / "ui/web/dist", staging / "usr/share/rollio/ui/web/dist")
    _copytree(REPO_ROOT / "ui/terminal/dist", staging / "usr/share/rollio/ui/terminal/dist")
    (staging / "usr/share/rollio/ui/terminal/native").mkdir(parents=True, exist_ok=True)
    _install(
        REPO_ROOT / "ui/terminal/native/rollio-native-ascii.node",
        staging / "usr/share/rollio/ui/terminal/native/rollio-native-ascii.node",
        0o644,
    )
    _copytree(
        REPO_ROOT / "ui/terminal/.deb-vendor/node_modules",
        staging / "usr/share/rollio/ui/terminal/node_modules",
    )

    bfbs_dst = staging / "usr/share/rollio/bfbs"
    bfbs_dst.mkdir(parents=True, exist_ok=True)
    for f in sorted((REPO_ROOT / "bfbs").glob("*.bfbs")):
        _install(f, bfbs_dst / f.name, 0o644)
    _install(ctx.provenance_file, staging / "usr/share/rollio/build-provenance.txt", 0o644)

    subst = STAGING / "substvars-rollio"
    shell.log("Computing rollio Depends via dpkg-shlibdeps")
    _run_shlibdeps(ctx, staging, subst, "rollio")
    shlibs = _extract_shlibs_depends(subst)
    if not shlibs and not shell.DRY_RUN:
        shell.die("dpkg-shlibdeps produced no Depends for rollio")
    _stage_debian_template(ctx, staging, shlibs, REPO_ROOT / "debian")

    DEB_DIST.mkdir(parents=True, exist_ok=True)
    out = DEB_DIST / f"rollio_{ctx.deb_version}_{ctx.cfg.deb_arch}.deb"
    shell.log(f"Building {out}")
    shell.run(["dpkg-deb", "--root-owner-group", "--build", str(staging), str(out)])
    return out


def build_cora(ctx: Ctx) -> Path:
    _preflight_deb()
    _assert_cora_built(ctx)
    _generate_provenance(ctx)
    staging = STAGING / "rollio-cora"
    shell.log(f"Staging rollio-cora -> {staging}")
    shutil.rmtree(staging, ignore_errors=True)
    (staging / "usr/bin").mkdir(parents=True, exist_ok=True)
    for b in ctx.cora_bins:
        _install(ctx.target_dir / b, staging / "usr/bin" / b, 0o755)
    for entry in CORA_CAMERA_BINS:
        src = ctx.cameras_build_dir / entry
        if src.is_file():
            _install(src, staging / "usr/bin" / Path(entry).name, 0o755)
        else:
            shell.warn(f"skipping {entry} (not built)")
    _stage_cora_wrappers(staging)

    docdir = staging / "usr/share/doc/rollio-cora"
    docdir.mkdir(parents=True, exist_ok=True)
    _install(ctx.provenance_file, docdir / "build-provenance.txt", 0o644)

    cora_sdk_depends = _detect_cora_sdk_depends(ctx)
    if not cora_sdk_depends:
        shell.die("could not determine cora-sdk dependency")
    _stage_debian_template(ctx, staging, "", REPO_ROOT / "debian-cora", cora_sdk_depends)

    DEB_DIST.mkdir(parents=True, exist_ok=True)
    out = DEB_DIST / f"rollio-cora_{ctx.deb_version}_{ctx.cfg.deb_arch}.deb"
    shell.log(f"Building {out}")
    shell.run(["dpkg-deb", "--root-owner-group", "--build", str(staging), str(out)])
    return out


def clean() -> None:
    shell.log(f"Removing {STAGING} and {DEB_DIST}")
    shutil.rmtree(STAGING, ignore_errors=True)
    shutil.rmtree(DEB_DIST, ignore_errors=True)
