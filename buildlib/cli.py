"""argparse front-end + verb dispatch for build.py.

Verbs mirror the old Makefile surface:

    build / test / lint / fmt   (with --lang scoping)
    package                     (with --targets)
    deps / sysroot / clean / distclean / env / version / ci-image
    setup-can-host / remove-can-host

Flags: --release (BUILD_TYPE=release), --arch amd64|arm64, --jobs N,
--no-coracam, --dry-run. BUILD_TYPE / TARGET_ARCH / CMAKE_BUILD_JOBS /
ROLLIO_BUILD_CORACAM env vars are honoured as fallbacks.
"""

from __future__ import annotations

import argparse
import os
import shutil
from pathlib import Path

from . import (
    ci_image,
    config,
    cora,
    cpp,
    deb,
    deps,
    pylang,
    pywheel,
    rust,
    shell,
    sysroot,
    ui,
    version,
)
from .config import REPO_ROOT, Config

_ALL_LANGS = ["rust", "cpp", "ui", "python"]
_PACKAGE_TARGETS = ["core", "cora", "nero", "iceoryx2-python", "policy-client"]


def _langs(args) -> list[str]:
    if args.lang and args.lang != "all":
        return [args.lang]
    return list(_ALL_LANGS)


# ── verb implementations ─────────────────────────────────────────────
def do_build(cfg: Config, langs: list[str]) -> None:
    sysroot.setup(cfg)
    if "rust" in langs:
        rust.build(cfg)
    if "cpp" in langs:
        cpp.build(cfg)
    if "ui" in langs:
        ui.build(cfg)
    # python has no compile step.


def do_test(cfg: Config, langs: list[str]) -> None:
    if "rust" in langs:
        rust.test(cfg)
    if "cpp" in langs:
        cpp.test(cfg)
    if "ui" in langs:
        ui.test(cfg)
    if "python" in langs:
        pylang.test(cfg)


def do_lint(cfg: Config, langs: list[str]) -> None:
    if "rust" in langs:
        rust.lint(cfg)
    if "cpp" in langs:
        cpp.lint(cfg)
    if "ui" in langs:
        ui.lint(cfg)
    if "python" in langs:
        pylang.lint(cfg)


def do_fmt(cfg: Config, langs: list[str]) -> None:
    if "rust" in langs:
        rust.fmt(cfg)
    if "cpp" in langs:
        cpp.fmt(cfg)
    if "python" in langs:
        pylang.fmt(cfg)
    # ui has no formatter wired.


def do_package(cfg: Config, targets: list[str]) -> None:
    if shell.DRY_RUN:
        v = version.field("deb")
        shell.log(f"package: targets={','.join(targets)} arch={cfg.deb_arch} deb_version={v}")
        if "core" in targets:
            shell.log(f"  -> dist/rollio_{v}_{cfg.deb_arch}.deb")
        if "cora" in targets and cfg.coracam:
            shell.log(f"  -> dist/rollio-cora_{v}_{cfg.deb_arch}.deb")
        for whl in ("nero", "iceoryx2-python", "policy-client"):
            if whl in targets:
                shell.log(f"  -> dist/*{whl}*.whl")
        return
    cora.prepare(cfg)
    ctx = deb.Ctx.make(cfg)
    if "core" in targets:
        deb.build_core(ctx)
    if "cora" in targets and cfg.coracam:
        deb.build_cora(ctx)
    if "nero" in targets:
        pywheel.build_nero(cfg)
    if "iceoryx2-python" in targets:
        pywheel.build_iceoryx2_python(cfg)
    if "policy-client" in targets:
        pywheel.build_policy_client(cfg)


def do_env(cfg: Config) -> None:
    target = cfg.target_build_dir
    print(f'export PATH="{target}:$PATH"')
    print(f'export ROLLIO_SHARE_DIR="{REPO_ROOT}"')
    print(f'export ROLLIO_BFBS_DIR="{REPO_ROOT}/bfbs"')
    libdir = REPO_ROOT / ".sysroot" / cfg.gnu_triple / "usr/lib"
    print(f'export LD_LIBRARY_PATH="{libdir}${{LD_LIBRARY_PATH:+:${{LD_LIBRARY_PATH}}}}"')


def _remove(path: Path, denied: list[Path]) -> None:
    """Remove a file/dir, recording (not raising on) permission failures so we
    can surface one actionable message. Honors --dry-run."""
    if not (path.exists() or path.is_symlink()):
        return
    if shell.DRY_RUN:
        shell.log(f"would remove {path}")
        return
    try:
        if path.is_dir() and not path.is_symlink():
            shutil.rmtree(path)
        else:
            path.unlink()
    except PermissionError:
        denied.append(path)
    except OSError:
        shutil.rmtree(path, ignore_errors=True)
        if path.exists():
            denied.append(path)


def _report_denied(denied: list[Path]) -> None:
    if not denied:
        return
    shell.warn(
        "could not remove some paths -- they are owned by another user "
        "(commonly a root container/CI build that wrote into a bind-mounted dir):"
    )
    for p in denied:
        shell.warn(f"  {p}")
    shell.warn("remove with elevated permissions, e.g.:")
    shell.warn("  sudo rm -rf " + " ".join(str(p) for p in denied))


def _clean(cfg: Config, denied: list[Path]) -> None:
    # Single shared CARGO_TARGET_DIR -> remove target/ directly (clearer than
    # `cargo clean`, and surfaces permission errors uniformly).
    _remove(cfg.cargo_target_dir, denied)
    for pat in ("cameras/build", "cameras/build-*"):
        for p in REPO_ROOT.glob(pat):
            _remove(p, denied)
    for rel in (
        "ui/terminal/dist",
        "ui/terminal/native",
        "ui/terminal/.deb-vendor",
        "ui/web/dist",
        ".deb-staging",
        ".sysroot",
        "dist",
        "logs",
        "output",
        "rollio-logs",
    ):
        _remove(REPO_ROOT / rel, denied)


def do_clean(cfg: Config) -> None:
    denied: list[Path] = []
    _clean(cfg, denied)
    _report_denied(denied)


def do_distclean(cfg: Config) -> None:
    denied: list[Path] = []
    _clean(cfg, denied)
    _prune_nested("target", {".git", "node_modules", "target", "vendor"}, denied)
    _prune_nested("node_modules", {".git", "node_modules", "target"}, denied)
    _report_denied(denied)


def _prune_nested(sibling_of: str, prune: set[str], denied: list[Path]) -> None:
    """Remove every `<dir>/<sibling_of>` next to a manifest, skipping pruned dirs."""
    marker = "Cargo.toml" if sibling_of == "target" else "package.json"
    shell.log(f"Removing nested {sibling_of}/ directories...")
    for root, dirs, files in os.walk(REPO_ROOT):
        dirs[:] = [d for d in dirs if d not in prune]
        if marker in files:
            victim = Path(root) / sibling_of
            if victim.is_dir():
                _remove(victim, denied)


def do_version(args) -> None:
    if args.field == "export" or args.field is None:
        for line in version.export_lines():
            print(line)
    else:
        print(version.field(args.field))


def do_can_host(remove: bool) -> None:
    script = "remove-can-host.sh" if remove else "setup-can-host.sh"
    shell.run(["sudo", str(REPO_ROOT / "scripts" / script)])


# ── argparse ─────────────────────────────────────────────────────────
def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--release", action="store_true", help="BUILD_TYPE=release")
    p.add_argument("--arch", choices=["amd64", "arm64"], help="target arch (default: host)")
    p.add_argument("--jobs", type=int, default=0, help="parallel build jobs")
    p.add_argument("--no-coracam", action="store_true", help="skip Cora crates / bridge")
    p.add_argument("--dry-run", action="store_true", help="print commands without running")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="build.py", description="Rollio build orchestrator")
    sub = parser.add_subparsers(dest="cmd", required=True)

    for verb in ("build", "test", "lint", "fmt"):
        sp = sub.add_parser(verb, help=f"{verb} the workspace")
        _add_common(sp)
        sp.add_argument("--lang", choices=[*_ALL_LANGS, "all"], default="all")

    sp = sub.add_parser("package", help="stage deb(s) + wheels (no recompile)")
    _add_common(sp)
    sp.add_argument(
        "--targets",
        default="all",
        help="comma-separated: " + ",".join(_PACKAGE_TARGETS) + " (default all)",
    )

    for verb in ("deps", "clean", "distclean", "env", "ci-image"):
        sp = sub.add_parser(verb)
        _add_common(sp)

    sp = sub.add_parser("sysroot", help="populate .sysroot/ from prebuilt/")
    _add_common(sp)
    sp.add_argument(
        "--force",
        action="store_true",
        help="remove the current arch sysroot and rebuild even if the stamp is fresh",
    )

    sp = sub.add_parser("version", help="print git-derived version fields")
    sp.add_argument("--field", choices=["rollio", "deb", "pep440", "export"], default=None)

    sub.add_parser("setup-can-host")
    sub.add_parser("remove-can-host")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if getattr(args, "dry_run", False):
        shell.DRY_RUN = True

    if args.cmd == "version":
        do_version(args)
        return 0
    if args.cmd == "setup-can-host":
        do_can_host(remove=False)
        return 0
    if args.cmd == "remove-can-host":
        do_can_host(remove=True)
        return 0
    if args.cmd == "ci-image":
        ci_image.build()
        return 0

    cfg = config.from_args(args)

    if args.cmd == "build":
        do_build(cfg, _langs(args))
    elif args.cmd == "test":
        do_test(cfg, _langs(args))
    elif args.cmd == "lint":
        do_lint(cfg, _langs(args))
    elif args.cmd == "fmt":
        do_fmt(cfg, _langs(args))
    elif args.cmd == "package":
        targets = _PACKAGE_TARGETS if args.targets == "all" else args.targets.split(",")
        do_package(cfg, targets)
    elif args.cmd == "deps":
        deps.install(cfg)
    elif args.cmd == "sysroot":
        sysroot.setup(cfg, force=getattr(args, "force", False))
    elif args.cmd == "env":
        do_env(cfg)
    elif args.cmd == "clean":
        do_clean(cfg)
    elif args.cmd == "distclean":
        do_distclean(cfg)
    else:  # pragma: no cover
        shell.die(f"unknown command: {args.cmd}")
    return 0
