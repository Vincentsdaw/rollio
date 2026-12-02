# Rollio packaging

Two artifacts come out of one source tree (target: Ubuntu 24.04 / Python 3.12):

- **`rollio_<version>_<arch>.deb`** — all Rust binaries under `/usr/bin/` (including `rollio-encoder`) plus the C++ RealSense camera driver (`rollio-device-realsense`, built from [`cameras/realsense/`](../cameras/realsense/) by `cmake --build cameras/build`, with [`third_party/librealsense/`](../third_party/librealsense/) statically linked into the executable so there is no `librealsense2.so` runtime dependency) and terminal/web UI bundles under `/usr/share/rollio/ui/{web,terminal}/dist/`. The terminal UI is an esbuild-bundled ESM artifact (`react`, `ink`, `ws` inlined; `sharp` left external because it ships per-arch native bindings). The deb additionally vendors `sharp` and its runtime closure under `/usr/share/rollio/ui/terminal/node_modules/`, and the `rollio-native-ascii.node` N-API addon under `/usr/share/rollio/ui/terminal/native/`, so `node /usr/share/rollio/ui/terminal/dist/index.js` runs without a system `npm install`. It also ships `rollio-collect.service` and `rollio-collect-enable`; the package does not enable collection automatically. The package also bundles the AIRBOT Play CAN host setup (helper scripts under `/bin/`, udev rules under `/lib/udev/rules.d/`, and the `slcan@.service` unit under `/lib/systemd/system/`) — vendored verbatim from `third_party/airbot-play-rust/root/` into [`debian/`](../debian/) so packaging is self-contained, with maintainer scripts that load the CAN kernel modules and reload udev/systemd on install. `Depends:` is computed from `dpkg-shlibdeps` over the staged `usr/bin/` ELFs and includes the FFmpeg closure pulled in by the encoder plus `libusb-1.0-0` / `libudev1` for the RealSense driver; on top of that, it pins `can-utils, iproute2, kmod, udev, usbutils`. `nodejs` is intentionally **not** an apt dependency: the default setup wizard is served by `rollio-web-gateway`, and Node.js is only required when an operator manually runs the preserved Ink terminal UI.
- **`rollio_device_nero-<version>-py3-none-any.whl`** — Nero hardware driver wheel. Operators install it into a venv when they actually need the AGX Nero driver. The wheel pulls Pinocchio (`pin>=3.0`) and friends from PyPI; those wheels vendor a large C++ closure (Boost, Coal, Octomap, …) via `cmeel` and intentionally stay out of the `.deb`.

## Build and pack

```bash
./build.py build --release    # rust + C++ + UI, optimized
./build.py package --release  # stages + dpkg-deb + uv build (no recompile)
```

`./build.py package` is a *pure* packaging step -- it does NOT recompile. It stages artifacts from the `target/`/`cameras/build-*` dirs derived from the chosen `--release`/`--arch`. If artifacts are missing, it errors with the path of the missing file. Packaging:

1. Asserts `target/release/rollio*`, `cameras/build/realsense/rollio-device-realsense`, `ui/web/dist`, `ui/terminal/dist`, `ui/terminal/native/rollio-native-ascii.node`, and `ui/terminal/.deb-vendor/node_modules/sharp` exist (the last is produced by `npm run build:bundle`, which vendors sharp + its runtime deps including the per-arch `@img/sharp-*` native binding).
2. Stages the Rust binaries plus the C++ camera driver(s) into `.deb-staging/rollio/usr/bin/`, the UI bundles into `.deb-staging/rollio/usr/share/rollio/ui/{web,terminal}/dist/`, the native ASCII addon into `.deb-staging/rollio/usr/share/rollio/ui/terminal/native/`, and the vendored sharp tree into `.deb-staging/rollio/usr/share/rollio/ui/terminal/node_modules/`. Then runs `dpkg-shlibdeps` over `usr/bin/` only.
3. Copies the [`debian/`](../debian/) tree (`DEBIAN/`, `bin/`, `lib/`) wholesale into `.deb-staging/rollio/`, then renders [`debian/DEBIAN/control.in`](../debian/DEBIAN/control.in) into `DEBIAN/control` by substituting `@DEB_VERSION@`, `@DEB_ARCH@`, and `@SHLIBS@` (the `dpkg-shlibdeps` output). Everything that is not produced from build artifacts at pack time lives under `debian/` — edit it there.
4. Builds the Nero wheel via `uv build --wheel --out-dir dist robots/nero` (falls back to `python3 -m build --wheel` if `uv` is missing).
5. Writes the `.deb` with `dpkg-deb --root-owner-group --build` to `dist/`.

Tooling required at pack time:

- `dpkg-dev` (provides `dpkg-deb`, `dpkg-shlibdeps`)
- `uv` for the wheel (recommended): `pipx install uv` — or `python3-build` as fallback
- `./build.py deps` installs the apt-side helpers (omits Python — use `uv`). Pass `--arch arm64` to also pull the cross toolchain for cross-compile.

`./build.py package` accepts `--targets` when you only need some artifacts, e.g. `--targets core` or `--targets core,nero` (default builds `core,cora,nero,iceoryx2-python,policy-client`).

Versions are git-tag-derived (see "Versioning" below); set `DEB_VERSION` / `ROLLIO_VERSION` in the environment to override.

Network access is required at pack time so `uv build` can resolve `pyAgxArm` from GitHub (pinned by SHA in [`robots/nero/pyproject.toml`](../robots/nero/pyproject.toml)).

## Versioning

There is a single git-derived version source (setuptools_scm-style), so `--version` on every binary, the `.deb` version, and the wheel versions all agree:

- `git describe --tags` drives it: `1.2.0` on a release tag (`vX.Y.Z`), `1.2.0-dev.N+g<sha>` off-tag. `buildlib/version.py` renders the display (`ROLLIO_VERSION`), Debian-sortable (`DEB_VERSION` = `1.2.0~devN.g<sha>`), and PEP440 (`1.2.0.devN+g<sha>`) forms; print them with `./build.py version`.
- Rust binaries get the version from [`build-info/build.rs`](../build-info/build.rs) (same `git describe` rule), surfaced via `rollio_build_info::VERSION`. `[package] version` fields in `Cargo.toml` are static placeholders and are no longer stamped.
- Wheels use `setuptools_scm` (Nero) / `hatch-vcs` (policy-client); `build.py` passes `SETUPTOOLS_SCM_PRETEND_VERSION` so they match the deb version even on shallow CI clones.
- Overrides: set `ROLLIO_VERSION` / `DEB_VERSION` in the environment, or commit a `VERSION` file for release tarballs with no git.

## Cross-compile (linux/aarch64)

A second `.deb` (`rollio_<ver>_arm64.deb`) is produced on an x86_64 Ubuntu 24.04 host via a multiarch cross toolchain. The amd64 path stays untouched.

```bash
# One-time host setup (sudo): adds arm64 dpkg arch, cross toolchain,
# qemu-user-static, dpkg-cross, and rustup target aarch64-unknown-linux-gnu.
# (Already present in the devcontainer/CI image.)
./build.py deps --arch arm64

# Assemble the external jammy/X5 rootfs and point the build at it
./build.py sysroot --arch arm64
export ROLLIO_ARM64_SYSROOT="$PWD/.sysroot/aarch64-linux-gnu"

# Build + pack
./build.py build   --release --arch arm64  # cargo --target aarch64-unknown-linux-gnu --release + cmake toolchain + npm --cpu=arm64
./build.py package --release --arch arm64  # stages with DEB_ARCH=arm64, target/aarch64-unknown-linux-gnu/release
```

The arm64 target links against an external, swappable rootfs (jammy/X5) rather than the host multiarch tree, so the arm64 `.deb` keeps targeting Ubuntu 22.04 even though the builder image is 24.04. There is no separate Docker "x5-build": the X5 package is the `--arch arm64` target. When `ROLLIO_ARM64_SYSROOT` is unset the legacy auto-discovery path (`/usr/aarch64-linux-gnu` + multiarch `:arm64`) is used.

The arm64 deb has the same payload as amd64 (all Rust binaries including `rollio-encoder`, the C++ `rollio-device-realsense` driver with statically-embedded librealsense, plus the UI bundle) — only the per-arch native bits change:

- Rust binaries are linked against arm64 multiarch sonames (`/usr/lib/aarch64-linux-gnu/libavcodec.so.60`, etc.).
- `ui/terminal/native/rollio-native-ascii.node` is the arm64 N-API addon (built via `cargo build --target aarch64-unknown-linux-gnu` in [`ui/terminal/scripts/build-native-ascii.mjs`](../ui/terminal/scripts/build-native-ascii.mjs); driven by `ROLLIO_NATIVE_TARGET`).
- `ui/terminal/.deb-vendor/node_modules/@img/sharp-linux-arm64/` ships instead of `@img/sharp-linux-x64/`. Packaging asserts the right one was vendored before packing.
- `dist/iceoryx2-*aarch64*.whl` is the arm64 maturin wheel (`maturin build --target aarch64-unknown-linux-gnu` when the pack host is not arm64). Unlike the Nero wheel, it is platform-specific; packaging asserts the wheel filename contains `aarch64` or `x86_64` to match `DEB_ARCH` (maturin may emit `linux_<arch>` or `manylinux_*_<arch>` tags).
- `dpkg-shlibdeps`: when `ROLLIO_ARM64_SYSROOT` is set (the external jammy/X5 rootfs), build.py runs shlibdeps against that rootfs as a chroot, executing the rootfs's own (arm64) `dpkg-shlibdeps` + `perl` + `objdump` under `qemu-aarch64` binfmt. `build.py sysroot --arch arm64` stages that packaging toolchain into the sysroot (see `_PKG_PORTS` / `_PKG_MAIN` in [`buildlib/sysroot.py`](../buildlib/sysroot.py)) — it is **not** in the minimal dr-system rootfs. The CI runner host must have `qemu-aarch64` registered with `binfmt_misc` (the unified image ships `qemu-user-static`, but the registration is host-side: `docker run --privileged --rm tonistiigi/binfmt --install arm64`); packaging fails early with a clear message if it is missing. Otherwise (no `ROLLIO_ARM64_SYSROOT`) it falls back to the host's multiarch admin DB with `--ignore-missing-info` (needs the `:arm64` packages from `./build.py deps --arch arm64`); `ROLLIO_DEB_SHLIBDEPS_CHROOT` can still override the chroot path explicitly.

Cross plumbing lives in:

- [`.cargo/config.toml`](../.cargo/config.toml) — linker, `CC_<target>`, `CXX_<target>`, `BINDGEN_EXTRA_CLANG_ARGS_<target>`, `PKG_CONFIG_<target>`.
- [`cmake/aarch64-linux-gnu.cmake`](../cmake/aarch64-linux-gnu.cmake) — CMake toolchain file (used by `cameras/CMakeLists.txt` + the librealsense + iceoryx2-cxx sub-builds).
- [`third_party/airbot-play-rust/build.rs`](../third_party/airbot-play-rust/build.rs) — Pinocchio sub-build cross flags. Override the toolchain file with `AIRBOT_PINOCCHIO_CMAKE_TOOLCHAIN_FILE`; override eigen3 path with `AIRBOT_EIGEN3_INCLUDE_DIR`.
- [`third_party/ffmpeg-sys-next/`](../third_party/ffmpeg-sys-next/) (submodule, pinned fork of upstream 8.1.0) — carries a cross-build probe fix so `rollio-encoder` reads target ffmpeg version/feature macros while compiling the probe on the host (no QEMU). Native amd64 builds behave like upstream because `HOST == TARGET`. Workspace [`Cargo.toml`](../Cargo.toml) carries the matching `[patch.crates-io]` redirect.

The Nero wheel does not change — `rollio_device_nero-*-py3-none-any.whl` is shipped from the amd64 `package` job. Operators install it on the arm64 box with the usual `pip install` (Pinocchio + pyAgxArm runtime deps come as platform-tagged manylinux wheels from PyPI / the upstream GitHub).

`static-ffmpeg`, Jetson CUDA-arm64 / NVENC, `aarch64-unknown-linux-musl`, and bit-for-bit reproducibility are out of scope for v1.

## Operator install

```bash
sudo apt install ./dist/rollio_*.deb

# Optional legacy terminal UI: install a current Node.js build from
# https://nodejs.org/en/download before running the Ink bundle directly.
# The default `rollio setup` browser wizard does not require Node.js.

# Optional, only if you need the Nero hardware driver:
python3 -m venv ~/rollio-venv
~/rollio-venv/bin/pip install ./dist/rollio_device_nero-*.whl
source ~/rollio-venv/bin/activate                # exposes rollio-device-agx-nero on PATH
rollio collect -c /path/to/config.toml
```

The venv is required because Ubuntu 24.04's system Python is PEP 668 externally-managed. The controller spawns `rollio-device-agx-nero` from `PATH`, so as long as the operator's shell has the venv active (or `~/rollio-venv/bin` on `PATH`), it picks up the wheel-provided console-script.

## Runtime layout (FHS) — `rollio.deb`

| Path | Purpose |
|------|---------|
| `/usr/bin/rollio`, `/usr/bin/rollio-web-gateway`, `/usr/bin/rollio-control-server`, `/usr/bin/rollio-encoder`, … | Rust binaries (encoder included) |
| `/usr/bin/rollio-device-realsense` | C++ Intel RealSense camera driver (built from [`cameras/realsense/`](../cameras/realsense/); links [`third_party/librealsense/`](../third_party/librealsense/) statically, so the only runtime deps are `libusb-1.0-0` and `libudev1` from Ubuntu apt) |
| `/usr/share/rollio/ui/web/dist/` | Built web UI |
| `/usr/share/rollio/ui/terminal/dist/` | Built terminal UI (esbuild bundle; run with `node /usr/share/rollio/ui/terminal/dist/index.js`). Includes a `package.json` `{"type":"module"}` ESM marker. |
| `/usr/share/rollio/ui/terminal/node_modules/` | Vendored `sharp` runtime closure (kept external from the bundle because it ships per-arch native bindings) |
| `/usr/share/rollio/ui/terminal/native/rollio-native-ascii.node` | Rust N-API addon for the native ASCII renderer worker |
| `/usr/share/rollio/bfbs/` | Binary FlatBuffer reflection schemas (`.bfbs`) for the MCAP episode assembler |
| `/bin/can_add.sh`, `/bin/slcan_add.sh`, `/bin/bind_airbot_device`, `/bin/rollio-collect-enable` | AIRBOT Play CAN helper scripts and the opt-in collect service helper vendored under [`debian/bin/`](../debian/bin/). On Ubuntu (usrmerge) `/bin` is the same directory as `/usr/bin`. |
| `/lib/udev/rules.d/90-usb-can.rules`, `/lib/udev/rules.d/90-usb-slcan.rules` | udev rules that bring up `can*`/`ttyCAN*` devices via the helpers above |
| `/lib/systemd/system/slcan@.service` | Templated unit started by the `90-usb-slcan` rule for each `ttyCAN%n` |
| `/lib/systemd/system/rollio-collect.service` | System `rollio collect` unit. Not enabled by the package; run `sudo rollio-collect-enable <config.toml>` to install the config under `/etc/rollio/config.toml` and enable the unit. Re-run with a new config to update the installed file. State and logs use `/var/lib/rollio` and `/var/log/rollio`. |

The `.deb`'s `postinst` creates `/etc/rollio` (the default output path for `sudo rollio setup`), runs `modprobe` for `can`, `can_raw`, `slcan`, `can_dev` (best-effort), and reloads udev + `systemd-udevd`. It does **not** enable `rollio-collect.service`. After writing a config, opt in with:

```bash
sudo rollio-collect-enable --start /etc/rollio/config.toml
```

To update the system config later, run the same command with the new file (add `--start` to restart the running service).

`prerm` stops/disables the service on package removal; `postrm` reloads udev/systemd and removes any `*airbot*.rules` written into `/etc/udev/rules.d/` by `bind_airbot_device` on `purge`. This mirrors `third_party/airbot-play-rust/scripts/install-system-setup.sh` so operators don't need a separate `airbot-play-rust` install.

Operators can override service environment via `/etc/default/rollio-collect`. For example, set `ROLLIO_LOG_DIR=/data/rollio/logs` to move child-process logs off `/var/log/rollio`.

The Nero wheel installs into the operator's venv (`<venv>/lib/python3.12/site-packages/rollio_device_nero/`) and exposes `<venv>/bin/rollio-device-agx-nero`.

## Environment variables

| Variable | Meaning |
|----------|---------|
| `ROLLIO_SHARE_DIR` | Directory that **contains** `ui/web/dist/index.html` (same shape as the repo or `/usr/share/rollio`). Overrides auto-detection. |
| `ROLLIO_BFBS_DIR` | Directory containing `.bfbs` schema files for the MCAP assembler. Overrides the installed `/usr/share/rollio/bfbs` path. Set automatically by `eval "$(./build.py env)"` for in-tree development. |
| `ROLLIO_STATE_DIR` | Writable directory for child process cwd, `rollio-setup-logs`, staging directories, and related state. |
| `ROLLIO_LOG_DIR` | Directory where `rollio collect` writes per-child log files (`device-*.log`, `encoder-*.log`, …). Defaults to `<invocation cwd>/rollio-logs`. |

If neither `ROLLIO_STATE_DIR` nor `XDG_STATE_HOME` / `$HOME` is set, the controller falls back to `<workspace>/target/rollio-state` (compile-time workspace), which suits in-tree development.

`rollio collect` log files default to `${PWD}/rollio-logs/` (the directory you ran the command from), so that `device-camera.log`, `encoder-*.log`, etc. live next to your `config.toml` and recorded dataset. Set `ROLLIO_LOG_DIR` if you would rather collect them elsewhere (e.g. a writable scratch volume).

## Controller share-root resolution order (web UI)

1. `ROLLIO_SHARE_DIR` if valid
2. Compile-time workspace root if `ui/web/dist` exists there (developer checkout)
3. `/usr/share/rollio` if packaged assets are present
