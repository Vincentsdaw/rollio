"""Command runner and logging helpers shared by every verb.

A single `run()` wraps `subprocess`, honours `--dry-run` (print the exact
command instead of executing), and keeps env handling explicit so the matrix
in `config.py` can layer build-specific variables on top of `os.environ`.
"""

from __future__ import annotations

import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from typing import NoReturn

# Set by the CLI from `--dry-run`. When true, `run()` prints commands and
# returns a successful dummy result instead of executing.
DRY_RUN = False

_BLUE = "\033[1;34m"
_YELLOW = "\033[1;33m"
_RED = "\033[1;31m"
_RESET = "\033[0m"


def _color(code: str, text: str) -> str:
    if sys.stderr.isatty():
        return f"{code}{text}{_RESET}"
    return text


def log(msg: str) -> None:
    print(_color(_BLUE, "[build.py]") + f" {msg}", file=sys.stderr, flush=True)


def warn(msg: str) -> None:
    print(_color(_YELLOW, "[build.py]") + f" {msg}", file=sys.stderr, flush=True)


def die(msg: str, code: int = 1) -> NoReturn:
    print(_color(_RED, "[build.py]") + f" {msg}", file=sys.stderr, flush=True)
    raise SystemExit(code)


def _render(cmd: list[str]) -> str:
    return " ".join(shlex.quote(c) for c in cmd)


def run(
    cmd: list[str],
    *,
    cwd: str | os.PathLike[str] | None = None,
    env: dict[str, str] | None = None,
    extra_env: dict[str, str] | None = None,
    check: bool = True,
    capture: bool = False,
    quiet: bool = False,
    input_text: str | None = None,
) -> subprocess.CompletedProcess[str]:
    """Run `cmd`. With `extra_env`, layer those vars on top of the current
    environment. `input_text` is fed to the command's stdin (e.g. `sudo tee`).
    `--dry-run` prints the command (with any non-inherited env prefix) and skips
    execution."""
    # Precedence (low -> high): env/os.environ < extra_env.
    full_env: dict[str, str] | None = None
    if extra_env or env is not None:
        merged: dict[str, str] = dict(env if env is not None else os.environ)
        if extra_env:
            merged.update(extra_env)
        full_env = merged

    if not quiet:
        prefix = ""
        if extra_env:
            prefix = " ".join(f"{k}={shlex.quote(v)}" for k, v in extra_env.items()) + " "
        loc = f"(cd {cwd}) " if cwd else ""
        log(f"$ {loc}{prefix}{_render(cmd)}")

    if DRY_RUN:
        return subprocess.CompletedProcess(cmd, 0, stdout="", stderr="")

    return subprocess.run(
        cmd,
        cwd=str(cwd) if cwd is not None else None,
        env=full_env,
        check=check,
        text=True,
        capture_output=capture,
        input=input_text,
    )


def capture(cmd: list[str], *, cwd: str | os.PathLike[str] | None = None) -> str:
    """Run `cmd` and return stripped stdout. Not gated by `--dry-run` (used for
    read-only probes like `git describe` whose output the build needs)."""
    result = subprocess.run(
        cmd,
        cwd=str(cwd) if cwd is not None else None,
        check=False,
        text=True,
        capture_output=True,
    )
    if result.returncode != 0:
        return ""
    return result.stdout.strip()


def require_cmd(name: str, hint: str = "") -> None:
    if shutil.which(name) is None:
        suffix = f" ({hint})" if hint else ""
        die(f"missing required tool: {name}{suffix}")


def nproc() -> int:
    try:
        return len(os.sched_getaffinity(0))  # type: ignore[attr-defined]
    except (AttributeError, OSError):
        return os.cpu_count() or 4


def ensure_dir(path: str | os.PathLike[str]) -> None:
    if not DRY_RUN:
        Path(path).mkdir(parents=True, exist_ok=True)
