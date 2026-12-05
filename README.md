> PiPER 单臂／双臂 + 三相机：[中文使用指南](docs/piper-usage-zh.md) · [Linux 部署说明](docs/piper-linux-deployment.md)。
> 本仓库包含第三方源码；新主机需要重新构建并生成本机配置。编译缓存、虚拟环境、采集数据和现场日志不随源码提交。

# Rollio

[![pipeline status](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/rollio/badges/main/pipeline.svg)](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/rollio/-/pipelines)
[![Latest Release](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/rollio/-/badges/release.svg)](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/rollio/-/releases)

[[_TOC_]]

## What is this?

Rollio aims to become a **generic robotic data collection pipeline**: a local
CLI framework where you wire arbitrary sensors, actuators, and teleop policies
into one config-driven runtime, record time-aligned episodes, and emit datasets
in standard formats — without bespoke glue per robot or lab setup.

Today the stack is built around teleoperation capture: you describe cameras,
robots, and pairings in TOML; **`rollio collect`** spawns device drivers,
encoders, preview, episode assembly, and storage as separate processes on
**iceoryx2** shared-memory IPC; operators drive recording through a web or
terminal UI.

Typical workflow:

1. **`rollio setup`** — discover hardware, configure channels, save config.
2. **`rollio collect`** — run the pipeline and record episodes.
3. Output lands under your configured storage backend and dataset format.

Example deployments (ready-made configs under [`config/`](config/)):

- **UMI devices** — handheld / mobile manipulation rigs with Cora stereo
  cameras, IMU, tactile, and grippers; records MCAP in intervention mode.
  See [`config/umi-collect.toml`](config/umi-collect.toml).
- **Automated data-collecting station** — fixed station with Cora head cameras,
  a policy **`cmd`** leader, and an AIRBOT Play follower for scripted or
  policy-driven episode capture (LeRobot v2.1).
  See [`config/cmd-cora-airbot-g2t.toml`](config/cmd-cora-airbot-g2t.toml).

Supported platforms, devices, codecs, formats, and storage backends:
**[docs/design/support.md](docs/design/support.md)**.

Architecture and behavior: **[docs/design/](docs/design/)** ([documentation index](docs/README.md)).

---

## Setup

### Devcontainer

1. Open the repo in **VS Code** or **Cursor**.
2. Press **F1** (or **Ctrl+Shift+P** / **Cmd+Shift+P**).
3. Type **Reopen in Container** and select **Dev Containers: Reopen in Container**.

   ![Reopen in Container](docs/assets/setup/devcontainer-reopen.png)

Wait for the container to finish starting — then jump to [Build](#build).

More detail: [`.devcontainer/README.md`](.devcontainer/README.md).

### Local environment

On **Ubuntu 24.04 amd64**:

```bash
git submodule update --init --recursive
./build.py deps
```

Rust, Node, and other language toolchains are expected on your PATH (e.g. via
rustup / nvm); `./build.py deps` installs the apt-side native dependencies only.

**Optional — Horizon X5 (arm64) cross-toolchain** (one-time, on amd64 host):

```bash
./build.py deps --arch arm64
./build.py sysroot --arch arm64
export ROLLIO_ARM64_SYSROOT="$PWD/.sysroot/aarch64-linux-gnu"
```

See [docs/design/develop.md](docs/design/develop.md) for the full arm64 build flow.

---

## Build

All compile, test, lint, and package tasks go through **`./build.py`**. Full
surface: `./build.py --help` and [`AGENTS.md`](AGENTS.md).

### Compile

```bash
./build.py build                  # debug, host amd64
./build.py build --release        # release profile
./build.py build --lang rust      # scope: rust | cpp | ui | python | all
./build.py build --arch arm64     # cross-compile for linux/arm64 (Ubuntu 22.04)
```

Initialize submodules before the first build on a **local** checkout (the
devcontainer does this automatically).

### Run from the build tree (for debug)

> After installing the **`rollio`** `.deb`, binaries and UI assets are on
> `PATH` and under `/usr/share/rollio/` — you can run `rollio` directly with no
> extra setup. The step below is only for **in-tree development and debugging**,
> when you want to execute freshly built artifacts from `target/` instead of the
> installed package. `./build.py env` prints shell exports (`PATH`,
> `ROLLIO_SHARE_DIR`, `ROLLIO_BFBS_DIR`, …) so those build-tree binaries find
> their shared assets.

Point `PATH` at freshly built binaries and shared assets:

```bash
eval "$(./build.py env)"              # debug profile → target/debug/
eval "$(./build.py env --release)"    # release profile → target/release/
rollio --version
rollio collect --config config/config.minimal-demo.toml
```

`./build.py env` exports `PATH`, `ROLLIO_SHARE_DIR`, `ROLLIO_BFBS_DIR`, and
(arm64) `LD_LIBRARY_PATH` for the sysroot.

### Package

Packaging does **not** recompile — build first with the same flags:

```bash
./build.py build --release
./build.py package --release                    # dist/rollio_*_amd64.deb + wheels
./build.py package --release --arch arm64       # dist/rollio_*_arm64.deb
./build.py package --release --targets core     # core deb only
```

### Deliverables

`./build.py package` writes artifacts under **`dist/`**:

| Artifact | What it contains |
| --- | --- |
| **`rollio_<version>_<arch>.deb`** | Core runtime: `rollio` CLI, device drivers (pseudo, v4l2, realsense, airbot-play, airbot-replay), encoders, assembler, storage, UI bundles (`/usr/share/rollio/`), systemd unit, CAN/udev helpers. Template: [`debian/`](debian/). |
| **`rollio-cora_<version>_<arch>.deb`** | Optional Cora bridge binaries (`rollio-device-*-cora`). Depends on upstream **`cora-sdk`** deb (not vendored). Template: [`debian-cora/`](debian-cora/). |
| **`rollio_device_nero-<version>-py3-none-any.whl`** | Python driver for AgiBot Nero arms (`rollio-device-nero` entry point). |
| **`iceoryx2-*.whl`** | Python bindings for iceoryx2 (optional integration). |
| **`rollio_policy_client-*.whl`** | Policy-client helper package. |

Package targets: `./build.py package --targets core,cora,nero,iceoryx2-python,policy-client`
(default: all). Skip Cora with `./build.py build --no-coracam`.

See [releases](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/rollio/-/releases) built by Gitlab CI.

### Test and lint

```bash
./build.py test
./build.py lint
./build.py fmt          # write-mode formatters
```

---

## Minimal demo (no hardware)

Smallest reproducible end-to-end run: **two pseudo cameras** and **two pseudo
arms** — the leader moves in a sine pattern (free-drive); the follower tracks
via the teleop router.

**Prerequisite:** [Build](#build) completed and `eval "$(./build.py env)"` run.

Config: [`config/config.minimal-demo.toml`](config/config.minimal-demo.toml)

### Step 1 — Start collect

```bash
rollio collect --config config/config.minimal-demo.toml
```

Open the web UI URL printed in the terminal. You should see two camera previews
and oscillating joint bars on leader and follower.

![Collect preview](docs/assets/demo/02-collect-preview.png)

### Step 2 — Episode keys

| Key | Action |
| --- | --- |
| **`s`**  | **Trigger** — advance episode: start recording → stop → keep |
| **`x`**  | **Abort** — discard the current episode |

Example sequence to record one episode: press **`s`** (recording starts) → **`s`**
(recording stops, pending finalize) → **`s`** (keep and write to disk).

### Step 3 — Output

Episodes are written under `./output/` as **MCAP** files (one per episode; default
format when `[episode] format` is omitted).

```bash
ls -R output/
# e.g. output/episode_000000/episode.mcap
```

### Modular frontend

Collect and setup UIs talk to Rollio over a small **HTTP + WebSocket**
surface — not iceoryx2. Any client that implements the protocol can drive
preview and control:

- `GET /api/runtime-config` — bootstrap (WebSocket paths, app mode, key bindings)
- `WS /ws/preview` — camera frames, robot/sensor telemetry, preview commands
- `WS /ws/control` — episode and setup-wizard commands and status

The in-tree browser UI ([`ui/web/`](ui/web/)) is one such client, served by
[`rollio-web-gateway`](web-gateway/README.md) together with static assets.
Native or cross-platform apps can connect to the same endpoints directly
(when reachable) or through the gateway proxy.

Wire format: [`docs/design/websocket-protocol.md`](docs/design/websocket-protocol.md).

Example: **[umi-ui](https://jihulab.com/discoverrobotics/s2-restricted/data-factory/umi-ui)**
— a separate Dart project for cross-platform UMI devices. It uses the same
HTTP and WebSocket interfaces for live preview and episode/setup control.

![UMI collect UI (umi-ui)](docs/assets/demo/umi-ui-collect.png)

---

## Setup (`rollio setup`)

**`rollio setup`** is the configuration step: discover connected hardware, add
cameras and robots, tune channels, define teleop pairings, and preview live
streams before you record anything. It does **not** write episodes — it produces
a **project config file** (TOML) that **`rollio collect`** reads on later runs.

Default output path when installed: `/etc/rollio/config.toml`. Pass `--output`
for a project-local file (as below).

**Prerequisite (in-tree debug):** `eval "$(./build.py env)"` — not needed after
installing the `.deb`.

### Step 1 — Launch setup

```bash
rollio setup --sim-pseudo 4 --output config.toml
```

> `--sim-pseudo 4` injects synthetic camera/arm IDs for hardware-free testing.
> Omit on machines with real devices. The command prints a URL to open the setup
> UI in your browser.

### Step 2 — Add devices

Discover hardware, add cameras and robots, tune channel profiles and modes.
Live preview uses the same encoder/visualizer stack as collect.

![Device configuration](docs/assets/setup/02-devices.png)

### Step 3 — Configure pairings

In **teleop** mode, connect a **leader** channel (what the operator moves) to a
**follower** channel (what tracks it) and pick a **mapping** — how leader motion
becomes follower commands via [`rollio-teleop-router`](teleop-router/README.md):

| Mapping | When to use | What it does |
| --- | --- | --- |
| **direct-joint** | Matched multi-DoF arms (same joint count) | Copies leader **joint positions** to the follower, with optional per-joint index remap and scale. Both drivers must advertise mutual `direct_joint_compatibility`. |
| **cartesian** | Arms that publish **end-effector pose** | Forwards leader **Cartesian pose** to the follower; each driver runs its own FK/IK. Optional per-axis x/y/z scaling adapts non-isomorphic workspaces while leaving rotation unchanged. |
| **parallel** | Single-DoF grippers or parallel jaws (`dof = 1`) | Maps leader **parallel position** to follower with a linear ratio (e.g. scale open/close range). |

![Teleop pairings](docs/assets/setup/03-pairings.png)

### Step 4 — Preview

The wizard’s last step runs a **full live preview** with your assembled config:
camera tiles, robot state panels, and storage settings on one screen. Confirm
streams look correct and keybindings/storage paths are what you want — then
proceed to save.

![Preview](docs/assets/setup/04-preview.gif)

### Step 5 — Save config and collect

Click **Save config** in the preview step. That writes **`config.toml`** (or
`/etc/rollio/config.toml` when run with sudo and no `--output`). The config
file is the deliverable — use it with collect:

```bash
rollio collect --config config.toml
```

---

## Modules

Start from [docs/design/frameworks.md](docs/design/frameworks.md) for the full process
graph. Most directories have a README with an intro and example config; category
overviews live under [`cameras/`](cameras/) and [`robots/`](robots/).

### Orchestration and UI

| Path | Executable / role |
| --- | --- |
| [`controller/`](controller/) | `rollio` — setup + collect orchestrator |
| [`control-server/`](control-server/) | `rollio-control-server` — UI ↔ iceoryx2 control plane |
| [`web-gateway/`](web-gateway/) | `rollio-web-gateway` — static UI + WebSocket proxy |
| [`ui/web/`](ui/web/) | Browser SPA (default setup/collect UI) |
| [`ui/terminal/`](ui/terminal/) | Ink terminal UI (legacy; packaged, not the default wizard) |

### Shared libraries

| Path | Role |
| --- | --- |
| [`rollio-types/`](rollio-types/) | Config schema and message types |
| [`rollio-bus/`](rollio-bus/) | iceoryx2 topic naming helpers |
| [`cora-relay-client/`](cora-relay-client/) | Cora bridge RPC + relay subscriber (used by `*-cora` devices) |
| [`robots/cmd-core/`](robots/cmd-core/) | Shared core for `rollio-device-cmd` / `-cmd-native` |

### Recording pipeline

| Path | Executable / role |
| --- | --- |
| [`encoder/`](encoder/) | `rollio-encoder` — per-stream record + preview |
| [`encoder-x5/`](encoder-x5/) | `rollio-encoder-x5` — Horizon X5 VPU encoder (arm64 only) |
| [`visualizer/`](visualizer/) | `rollio-visualizer` — preview WebSocket bridge |
| [`teleop-router/`](teleop-router/) | `rollio-teleop-router` — leader→follower forwarding |
| [`episode-lerobot/`](episode-lerobot/) | `rollio-episode-lerobot` |
| [`episode-mcap/`](episode-mcap/) | `rollio-episode-mcap` |
| [`storage/local/`](storage/local/) | `rollio-storage-local` |
| [`storage/local-lerobot/`](storage/local-lerobot/) | `rollio-storage-local-lerobot` |
| [`storage/dataloop/`](storage/dataloop/) | `rollio-storage-dataloop` |

### Camera drivers

See [`cameras/README.md`](cameras/README.md).

| Path | Executable / role |
| --- | --- |
| [`cameras/v4l2/`](cameras/v4l2/) | `rollio-device-v4l2` — Linux webcams |
| [`cameras/realsense/`](cameras/realsense/) | `rollio-device-realsense` (C++) — Intel RealSense |
| [`cameras/camera_cora/`](cameras/camera_cora/) | `rollio-device-camera-cora` (`rollio-cora` package) |

### Robot drivers

See [`robots/README.md`](robots/README.md).

| Path | Executable / role |
| --- | --- |
| [`robots/pseudo/`](robots/pseudo/) | `rollio-device-pseudo` — simulated cameras/arms |
| [`robots/airbot_play_rust/`](robots/airbot_play_rust/) | `rollio-device-airbot-play` — AIRBOT Play (CAN) |
| [`robots/airbot_replay_rust/`](robots/airbot_replay_rust/) | `rollio-device-airbot-replay` — read-only AIRBOT Replay encoders (CAN) |
| [`robots/cmd/`](robots/cmd/) | `rollio-device-cmd` — policy/CMD leader |
| [`robots/cmd-native/`](robots/cmd-native/) | `rollio-device-cmd-native` — CMD leader (native bindings) |
| [`robots/gripper_cora/`](robots/gripper_cora/) | `rollio-device-gripper-cora` (`rollio-cora`) |
| [`robots/nero/`](robots/nero/) | `rollio-device-agx-nero` (Python wheel) |

### Sensor drivers (Cora)

Shipped in the optional [`rollio-cora`](debian-cora/README.md) package (requires
`cora-sdk`). [`cora-bridge/`](cora-bridge/) runs `rollio-cora-bridge` — the
single DDS participant all Cora devices share.

| Path | Executable / role |
| --- | --- |
| [`sensors/imu_cora/`](sensors/imu_cora/) | `rollio-device-imu-cora` |
| [`sensors/tactile_cora/`](sensors/tactile_cora/) | `rollio-device-tactile-cora` |
| [`sensors/button_cora/`](sensors/button_cora/) | `rollio-device-button-cora` — episode trigger/abort |
| [`sensors/metadata_cora/`](sensors/metadata_cora/) | `rollio-device-metadata-cora` |

### Utilities

| Path | Executable / role |
| --- | --- |
| [`monitor/`](monitor/) | `rollio-monitor` (stub) |
| [`utils/episode-cli/`](utils/episode-cli/) | `rollio-episode-cli` |
| [`utils/mcap-validate/`](utils/mcap-validate/) | `mcap-validate`, `rollio-episode-evaluate` |
| [`test/bus-tap/`](test/bus-tap/) | `rollio-bus-tap` — debug bus tap |
| [`test/test-publisher/`](test/test-publisher/) | `rollio-test-publisher` — synthetic traffic |

Fully annotated config: [`config/config.example.toml`](config/config.example.toml).
Platform and format matrix: [`docs/design/support.md`](docs/design/support.md).
