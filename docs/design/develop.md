# Development practices

Design choices that keep Rollio maintainable across Rust, C++, TypeScript, and
packaged deployments.

## Supported platforms

See [support.md](support.md) for the full compatibility matrix (platforms,
devices, codecs, formats, storage). Summary:

| Architecture | OS | Role |
| --- | --- | --- |
| **linux/amd64** | **Ubuntu 24.04** | Native development, CI/devcontainer, amd64 `.deb` runtime |
| **linux/arm64** | **Ubuntu 22.04** (jammy) | Horizon X5 and similar; arm64 `.deb` runtime |

The arm64 build links an external jammy/X5 sysroot — not the host multiarch tree.
Cross-compile workflow is documented below under [Cross-compilation](#cross-compilation-arm64--horizon-x5).

## Deliverables

`./build.py package` stages artifacts into **`dist/`** without recompiling.
Run `./build.py build` first with matching `--release` and `--arch`.

| Output | Description |
| --- | --- |
| **`rollio_<version>_<arch>.deb`** | Core package: `rollio` CLI, in-tree device drivers (pseudo, v4l2, realsense, airbot-play), encoders, assembler, storage workers, web/terminal UI assets, systemd unit, CAN and udev helpers. Built from [`debian/`](../debian/). |
| **`rollio-cora_<version>_<arch>.deb`** | Optional Cora bridge package: `rollio-device-*-cora` binaries. Declares a dependency on upstream **`cora-sdk`**; does not vendor `/opt/cora`. Built from [`debian-cora/`](../debian-cora/). Omitted when building with `--no-coracam`. |
| **`rollio_device_nero-*.whl`** | Python wheel for AgiBot Nero (`rollio-device-nero` console script). |
| **`iceoryx2-*.whl`** | Python iceoryx2 bindings (maturin build). |
| **`rollio_policy_client-*.whl`** | Policy-client helper wheel. |

Select targets: `./build.py package --targets core,cora,nero,iceoryx2-python,policy-client`.

## Static binaries preferred

Runtime services ship as **standalone executables** with minimal dynamic
dependencies:

- Rust workspace binaries link iceoryx2 and (for encoders) FFmpeg — optionally
  via the `static-ffmpeg` feature on supported targets.
- C++ camera drivers build with CMake/clang and install beside Rust binaries in
  the `.deb`.
- Python drivers (e.g. Nero) package as wheels invoked as `rollio-device-nero`.

The controller **never** runs `cargo build` or `npm install` at runtime. Missing
binaries fail fast with a clear path message.

## Build orchestration

Everything goes through **`./build.py`** (Python; implementations in
`buildlib/`). There is no Makefile.

| Verb | Scope |
| --- | --- |
| `build` | Rust + C++ + UI |
| `test` | `cargo test`, `ctest`, npm test, pytest |
| `lint` | fmt, clippy, clang-format, tsc, eslint, ruff |
| `package` | `.deb` + wheels into `dist/` (does not recompile) |

Use `--lang rust|cpp|ui|python` to scope verbs. See [AGENTS.md](../AGENTS.md).

## Submodules

Third-party code lives under `third_party/` as **git submodules**:

| Submodule | Role |
| --- | --- |
| `iceoryx2` | Shared-memory IPC |
| `ascii-video-renderer` | Terminal UI native preview |
| `librealsense` | RealSense driver (static link) |
| `ffmpeg-sys-next` | Vendored FFmpeg bindings (Rollio patches) |
| `airbot-play-rust` | AIRBOT Play FFI |

**Rollio-specific changes** are pinned on branch **`rollio-build`** in each
submodule repo. Upstream updates are absorbed deliberately, not via floating
`main`.

**Large upstream artifacts** (prebuilt `.deb` packages, LFS blobs) live in
`prebuilt/` and are fetched with **git-lfs** — not rebuilt on every CI run.

Initialize after clone on a **local** machine (the devcontainer
[`postCreateCommand`](../.devcontainer/post-create.sh) runs this automatically):

```bash
git submodule update --init --recursive
```

## Toolchain

- **Rust 1.88+**, linker **clang** (see [`.cargo/config.toml`](../.cargo/config.toml))
- **C/C++**: clang + lld; arm64 cross uses external sysroot (`ROLLIO_ARM64_SYSROOT`)
- **Node.js**: terminal/web UI builds
- **Unified Docker image**: [`Dockerfile`](../Dockerfile) — same image for CI and devcontainer

## CI and devcontainer parity

GitLab CI (`CI_IMAGE` in [`.gitlab-ci.yml`](../.gitlab-ci.yml)) and
[`.devcontainer/devcontainer.json`](../.devcontainer/devcontainer.json) use the
**same builder image**. A green CI job and a devcontainer build see identical
toolchains.

Typical CI pipeline:

1. **precommit** — submodule checkout, `./build.py lint`, `./build.py test`
2. **package** — `./build.py build --release`, `./build.py package --release`
3. **release** — triggered on **git tags** (`vX.Y.Z`); publishes `.deb` and wheels

## Releases

Creating a **version tag** triggers the release stage:

```bash
git tag v1.4.3
git push origin v1.4.3
```

Tag format must be `vX.Y.Z` or `X.Y.Z`. Off-tag commits get `-dev.N+g<sha>` versions
(see [version.md](version.md)).

Release artifacts are listed under [Deliverables](#deliverables) above.

## Install from package

After `./build.py build --release && ./build.py package --release`:

```bash
sudo apt install ./dist/rollio_*_amd64.deb
sudo rollio setup
```

Cora devices additionally require `cora-sdk` and `rollio-cora` debs — see
[`debian-cora/README.md`](../debian-cora/README.md).

The core `.deb` ships `rollio-collect.service` and the
`rollio-collect-enable` helper, but **does not** start collection at boot.
Opt in after you have a config:

```bash
sudo rollio-collect-enable --start /etc/rollio/config.toml
```

`rollio-collect-enable` (run as root) copies your config to
`/etc/rollio/config.toml`, enables the systemd unit, and with `--start`
restarts the service. Re-run with a new config path to update the installed
file without disabling the unit. State and logs use `/var/lib/rollio` and
`/var/log/rollio`; override environment via `/etc/default/rollio-collect`.

Further FHS layout and maintainer-script behavior:
[`packaging.md`](../packaging.md) and [`debian/README.md`](../debian/README.md).

## Cross-compilation (arm64 / Horizon X5)

Opt-in via `./build.py build --arch arm64`. Produces a **`linux/arm64`** `.deb`
for **Ubuntu 22.04** on device by linking the external jammy/X5 sysroot — not
the host multiarch tree. One-time host setup:

```bash
./build.py deps --arch arm64
./build.py sysroot --arch arm64
export ROLLIO_ARM64_SYSROOT="$PWD/.sysroot/aarch64-linux-gnu"
./build.py build --release --arch arm64
./build.py package --release --arch arm64
```

There is no separate "x5-build" Docker image; the X5 package is the arm64 target
with `ROLLIO_ARM64_SYSROOT` set. Further detail in [AGENTS.md](../AGENTS.md).

## Code style

- Conventional commits (`feat:`, `fix:`, `chore:`, …)
- `./build.py fmt` before push; CI runs `./build.py lint`
- Pre-commit hooks configured in [`.pre-commit-config.yaml`](../.pre-commit-config.yaml)
