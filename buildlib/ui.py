"""Terminal + web UI build/test/lint.

`install()` is lockfile-stamped: it records a hash of the package-lock plus the
platform args under `node_modules/.rollio-install-stamp` and skips reinstalling
when nothing changed, so a repeated `build.py build` no longer wipes and
reinstalls `node_modules` every time.
"""

from __future__ import annotations

import hashlib
from pathlib import Path

from . import shell
from .config import REPO_ROOT, Config

_TERMINAL = REPO_ROOT / "ui/terminal"
_WEB = REPO_ROOT / "ui/web"
_STAMP_NAME = "node_modules/.rollio-install-stamp"


def _install_key(pkg_dir: Path, extra: list[str]) -> str:
    h = hashlib.sha256()
    lock = pkg_dir / "package-lock.json"
    if lock.is_file():
        h.update(lock.read_bytes())
    h.update("\0".join(extra).encode())
    return h.hexdigest()


def _npm_install(pkg_dir: Path, cmd: list[str], key_extra: list[str]) -> None:
    stamp = pkg_dir / _STAMP_NAME
    key = _install_key(pkg_dir, cmd + key_extra)
    if (pkg_dir / "node_modules").is_dir() and stamp.is_file():
        try:
            if stamp.read_text(encoding="utf-8").strip() == key and not shell.DRY_RUN:
                shell.log(f"ui-install: {pkg_dir.relative_to(REPO_ROOT)} up to date; skip")
                return
        except OSError:
            pass
    shell.run(cmd, cwd=pkg_dir)
    if not shell.DRY_RUN:
        stamp.write_text(key, encoding="utf-8")


def install(cfg: Config) -> None:
    # ui/terminal: npm ci (lockfile carries the right per-arch sharp binding,
    # seeded by --cpu/--os/--libc); ui/web: npm install (resolves rolldown
    # optionals fresh against the host).
    _npm_install(
        _TERMINAL,
        ["npm", "ci", "--include=optional", *cfg.npm_platform_args],
        key_extra=[cfg.arch],
    )
    _npm_install(
        _WEB,
        ["npm", "install", "--include=optional", "--no-audit", "--no-fund"],
        key_extra=[cfg.arch],
    )


def build(cfg: Config) -> None:
    install(cfg)
    shell.run(
        ["npm", "run", "build"], cwd=_TERMINAL, extra_env={"ROLLIO_NATIVE_TARGET": cfg.rust_target}
    )
    shell.run(["npm", "run", "build"], cwd=_WEB)


def test(cfg: Config) -> None:
    install(cfg)
    if cfg.is_cross:
        shell.log(f"ui-test: cross arch={cfg.arch} on host={cfg.host}; skipped (no native runner)")
        return
    shell.run(["npm", "test"], cwd=_TERMINAL)
    shell.run(["npm", "test"], cwd=_WEB)


def lint(cfg: Config) -> None:
    install(cfg)
    shell.run(["npm", "run", "typecheck"], cwd=_TERMINAL)
    shell.run(["npm", "run", "lint"], cwd=_WEB)
