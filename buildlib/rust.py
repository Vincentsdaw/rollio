"""Rust build/test/lint/fmt.

The Cora crates (`cora-bridge`, the relay-based device drivers, `camera-cora`)
are root-workspace members, so `cargo build --workspace` builds them; they are
excluded together when CORACAM is off. `airbot-play-plan` (submodule workspace)
and the iceoryx2 CLI/zenoh tools (submodule workspaces) are built separately but
share the global `CARGO_TARGET_DIR`, so their binaries land beside the rollio-*
ones and the iceoryx2 library is compiled once.
"""

from __future__ import annotations

from . import airbot, cora, shell
from .config import REPO_ROOT, Config


def _cargo(cfg: Config, args: list[str], *, cwd=None) -> None:
    shell.run(["cargo", *args], cwd=cwd, extra_env=cfg.cargo_env())


def _prereqs(cfg: Config) -> None:
    cora.prepare(cfg)
    airbot.prepare(cfg)


def _workspace_build_args(cfg: Config) -> list[str]:
    return [
        "build",
        "--workspace",
        *cfg.cargo_exclude_x5,
        *cfg.cargo_exclude_cora,
        *cfg.cargo_profile_args,
        *cfg.cargo_target_args,
        "-j",
        str(cfg.jobs),
    ]


def build(cfg: Config) -> None:
    _prereqs(cfg)
    _cargo(cfg, _workspace_build_args(cfg))
    airbot_play_plan(cfg)
    iox2_tools(cfg)


def airbot_play_plan(cfg: Config) -> None:
    _cargo(
        cfg,
        [
            "build",
            "--bin",
            "airbot-play-plan",
            *cfg.cargo_profile_args,
            *cfg.cargo_target_args,
            "-j",
            str(cfg.jobs),
        ],
        cwd=REPO_ROOT / "third_party/airbot-play-rust",
    )


def iox2_tools(cfg: Config) -> None:
    common = [*cfg.cargo_profile_args, *cfg.cargo_target_args, "-j", str(cfg.jobs)]
    _cargo(
        cfg,
        [
            "build",
            "--manifest-path",
            "third_party/iceoryx2/Cargo.toml",
            "-p",
            "iceoryx2-cli",
            *common,
        ],
    )
    _cargo(
        cfg,
        [
            "build",
            "--manifest-path",
            "third_party/iceoryx2/integrations/Cargo.toml",
            *common,
        ],
    )


def test(cfg: Config) -> None:
    _prereqs(cfg)
    base = [
        "test",
        "--workspace",
        *cfg.cargo_exclude_x5,
        *cfg.cargo_exclude_cora,
        *cfg.cargo_profile_args,
    ]
    if cfg.is_cross:
        shell.log(
            f"rust-test: cross arch={cfg.arch} on host={cfg.host}; compile-only (no native runner)"
        )
        _cargo(cfg, [*base, "--no-run", *cfg.cargo_target_args, "-j", str(cfg.jobs)])
    else:
        _cargo(cfg, [*base, "-j", str(cfg.jobs)])


def clippy(cfg: Config) -> None:
    _prereqs(cfg)
    _cargo(
        cfg,
        [
            "clippy",
            "--workspace",
            *cfg.cargo_exclude_x5,
            *cfg.cargo_exclude_cora,
            *cfg.cargo_profile_args,
            *cfg.cargo_target_args,
            "-j",
            str(cfg.jobs),
            "--",
            "-D",
            "warnings",
        ],
    )


def _has_nightly_fmt() -> bool:
    return shell.capture(["cargo", "+nightly", "fmt", "--version"]) != "" or shell.DRY_RUN


def _fmt(cfg: Config, check: bool) -> None:
    if not _has_nightly_fmt():
        verb = "rust-lint" if check else "rust-fmt"
        shell.die(
            f"{verb}: nightly rustfmt missing; install with\n"
            "  rustup toolchain install nightly --profile minimal --component rustfmt"
        )
    args = ["+nightly", "fmt", "--all"]
    if check:
        args += ["--", "--check"]
    shell.run(["cargo", *args])


def lint(cfg: Config) -> None:
    _prereqs(cfg)
    _fmt(cfg, check=True)
    clippy(cfg)


def fmt(cfg: Config) -> None:
    _fmt(cfg, check=False)
