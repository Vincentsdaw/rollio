"""Rollio build orchestration library.

`build.py` at the repo root is the single entrypoint; the verb implementations
live here, split by concern:

* `config`   -- the arch/profile build matrix (replaces the Makefile `ifeq` ladders)
* `shell`    -- command runner with `--dry-run` support + logging helpers
* `version`  -- git-tag-derived version (setuptools_scm-style)
* `sysroot`  -- `.sysroot/` population (incl. the external arm64 rootfs)
* `cora`     -- prepare the Cora/Fast-DDS SDK from a prebuilt deb
* `rust` / `cpp` / `ui` / `pylang` -- per-language build/test/lint/fmt
* `deps`     -- apt prerequisites
* `deb` / `pywheel` -- packaging (deb + wheels), replacing `build.sh`
* `ci_image` -- build the unified CI/devcontainer image
* `cli`      -- argparse front-end + verb dispatch
"""

from __future__ import annotations

__all__ = ["main"]


def main(argv: list[str] | None = None) -> int:
    from .cli import main as _main

    return _main(argv)
