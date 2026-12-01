"""Python test/lint/fmt (pytest + ruff)."""

from __future__ import annotations

from . import shell
from .config import REPO_ROOT, Config

# Nero tests that import numpy/pinocchio at module scope need optional deps
# that the CI/dev image does not ship; the rest run in-process.
_NERO_HEAVY_TESTS = (
    "robots/nero/tests/test_runtime_modes.py",
    "robots/nero/tests/test_gravity.py",
    "robots/nero/tests/test_ik.py",
)


def test(cfg: Config) -> None:
    if cfg.is_cross:
        shell.log(
            f"python-test: cross arch={cfg.arch} on host={cfg.host}; skipped (no native runner)"
        )
        return

    shell.run(
        ["python3", "-m", "unittest", "discover", "-s", "robots/piper/tests", "-v"],
        extra_env={"PYTHONPATH": str(REPO_ROOT / "robots/piper/src")},
    )

    shell.run(["python3", "-m", "pytest", "buildlib/tests"])

    shell.run(
        ["python3", "-m", "pytest", "robots/policy-client/tests"],
        extra_env={"PYTHONPATH": str(REPO_ROOT / "robots/policy-client/src")},
    )

    nero_args = [
        "python3",
        "-m",
        "pytest",
        "robots/nero/tests",
        *[f"--ignore={path}" for path in _NERO_HEAVY_TESTS],
    ]
    shell.run(
        nero_args,
        extra_env={"PYTHONPATH": str(REPO_ROOT / "robots/nero/src")},
    )


def lint(cfg: Config) -> None:
    shell.run(["ruff", "check", "."])
    shell.run(["ruff", "format", "--check", "."])


def fmt(cfg: Config) -> None:
    shell.run(["ruff", "format", "."])
