# Cora integration

Rollio connects to **Cora robots** (Fast-DDS / ROS 2 Humble stack) through an
optional **`rollio-cora`** package. Cora hardware publishes sensor, camera,
gripper, button, and metadata topics on a shared DDS domain; Rollio mirrors
those streams onto its iceoryx2 bus for recording, preview, and teleop.

The integration is deliberately split:

| Layer | Role |
| --- | --- |
| **Upstream `cora-sdk`** | Fast-DDS runtime, generated message types, participant bootstrap |
| **`rollio-cora-bridge`** | Single DDS participant; discovery + raw-CDR relay |
| **`cora-relay-client`** | Shared library used by every `*-cora` device |
| **`rollio-device-*-cora`** | Per-topic (or per-mount) drivers that decode relay bytes locally |

For the full compatibility matrix entry, see [support.md](support.md). For build
and packaging flags (`--no-coracam`, prebuilt debs), see [develop.md](develop.md).

---

## Architecture

Before the bridge redesign, each Cora device process created its own DDS
participant — expensive on busy robots and fragile during setup discovery.
Today **one bridge owns DDS**; every other Cora binary talks to it over
iceoryx2 only.

```
  Cora robot (Fast-DDS domain N)
           │
           ▼
  ┌─────────────────────────────────────┐
  │  rollio-cora-bridge                 │
  │  • sole DDS participant (cora SDK)  │
  │  • continuous topic discovery       │
  │  • RPC: list / relay / IDR          │
  │  • relay: raw CDR → iceoryx2        │
  └──────────┬──────────────────────────┘
             │  iceoryx2
   ┌─────────┼─────────┬──────────────┐
   ▼         ▼         ▼              ▼
 imu-cora  button   metadata      camera-cora
 tactile   -cora    -cora         (H.264 + raw)
 gripper
   │         │         │              │
   └─────────┴─────────┴──────────────┴──▶ rollio iceoryx2 bus
                                            (encoders, assembler, UI)
```

### iceoryx2 services

| Service | Type | Purpose |
| --- | --- | --- |
| `cora/bridge/list` | request-response | Discovery snapshot (JSON array of topics) |
| `cora/bridge/relay` | request-response | Reference-counted subscribe / unsubscribe for a ROS topic |
| `cora/bridge/idr` | request-response | Force H.264 IDR keyframe before episode start |
| `cora/relay/<topic>` | pub-sub | Raw CDR bytes + `RelayHeader` timestamp per subscribed topic |

Constants and buffer profiles live in [`rollio-bus`](../../rollio-bus/src/lib.rs)
(`CORA_BRIDGE_*`, `CORA_RELAY_*`, `relay_profile_for`).

The bridge **must** create its participant through the Cora SDK
(`framework::dds::DDSParticipant`); a bare Fast-DDS participant does not
interop with the robot stack on real hardware.

---

## Upstream Cora SDK

Rollio does **not** vendor the Cora SDK inside the main `rollio` deb. The SDK
is a separate upstream **`cora-sdk`** package that installs to **`/opt/cora`**
(libraries, headers, CMake config at `lib/cmake/cora/coraConfig.cmake`).

### Build-time (developer / CI)

1. **Prebuilt debs** live under [`prebuilt/`](../../prebuilt/) (git-lfs), named
   `cora-sdk_<version>_<arch>.deb`. A pointer file
   `prebuilt/cora-sdk-{amd64,arm64}.deb-ref` records the pinned filename.

2. **`./build.py build`** (when Cora is enabled — default) runs
   [`buildlib/cora.py`](../../buildlib/cora.py) **`prepare-cora-sdk`**:
   - Extracts the arch-matched deb into
     `prebuilt/cora-sdk-{amd64|arm64}/opt/cora/`
   - Re-extracts when the deb changes (and purges stale `cora_bridge_shim`
     cmake caches under `target/`)
   - Skipped with `--no-coracam` or `ROLLIO_BUILD_CORACAM=OFF`

3. Cargo and CMake builds receive **`CORA_SDK_ROOT`**
   (`prebuilt/cora-sdk-<arch>/opt/cora`) from [`buildlib/config.py`](../../buildlib/config.py).
   Individual crates (`cora-bridge`, `imu-cora`, `metadata-cora`, …) resolve the
   SDK in `build.rs` via, in order:
   - `CORA_SDK_ROOT`
   - `CORA_SDK_X86_64_ROOT` / `CORA_SDK_AARCH64_ROOT`
   - `prebuilt/cora-sdk-<deb-arch>/opt/cora`
   - system install (`find_package(cora)`)

4. **Arm64 cross-compile:** [`buildlib/sysroot.py`](../../buildlib/sysroot.py)
   assembles `.sysroot/aarch64-linux-gnu/` from `prebuilt/` debs (including
   `cora-sdk_*_arm64.deb`) and optional `cora_*.tar.gz` bundles. The sysroot
   supplies link-time libraries and headers when
   `ROLLIO_ARM64_SYSROOT` is set. See [develop.md](develop.md#cross-compilation-arm64--horizon-x5).

### Runtime (robot / workstation)

Install both packages:

```bash
# Use the matching SDK deb named by prebuilt/cora-sdk-arm64.deb-ref.
sudo apt install ./prebuilt/cora-sdk_<version>_arm64.deb \
  ./dist/rollio_<ver>_arm64.deb ./dist/rollio-cora_<ver>_arm64.deb
```

[`debian-cora/`](../../debian-cora/) stages **`rollio-cora`** only:

- Binaries: `rollio-cora-bridge`, `rollio-device-{camera,imu,tactile,gripper,button,metadata}-cora`
- Wrapper scripts on `$PATH` set
  `LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib` and preload
  `libcora_framework`, `libfastrtps`, and `libfastcdr` from the SDK so Cora
  Fast-DDS libraries win over any inherited ROS environment
- Real ELFs live under `/usr/libexec/rollio/`
- **`Depends:`** on the exact upstream `cora-sdk (= …)` selected from the
  prebuilt deb at package time (`CORA_SDK_DEPENDS` env override available)

`/opt/cora` is **never** copied into `rollio-cora`; the robot image owns it.

---

## `cora-relay-client` and device drivers

[`cora-relay-client/`](../../cora-relay-client/) is the shared client every
Cora device links. It wraps the bridge RPCs and relay subscribers so drivers
never touch DDS directly.

### Client API

- **`CoraBridgeClient::connect()`** — opens iceoryx2 node + list / relay / IDR clients
- **`list_topics(timeout)`** — used by `probe --json` (degrades to `[]` when bridge is down)
- **`relay_subscribe(topic)` / `relay_unsubscribe(topic)`** — reference-counted on the bridge side
- **`request_idr(target)`** — episode-start keyframe hint (controller calls this)
- **`RelaySubscriber::open(node, topic)`** — reads raw CDR from `cora/relay/<topic>`

Device lifecycle: **connect → relay_subscribe → poll + decode → relay_unsubscribe**.

### Driver binaries (`rollio-cora` package)

| Executable | DDS types consumed | Rollio output | SDK at decode |
| --- | --- | --- | --- |
| `rollio-device-imu-cora` | `sensor_msgs/Imu` | `ImuAccelGyro` sensor samples | C++ shim (`ImuPubSubType`) |
| `rollio-device-tactile-cora` | `sensor_msgs/PointCloud2` | `TactilePointCloud2` samples | C++ shim |
| `rollio-device-gripper-cora` | `sensor_msgs/JointState` | single-DOF robot channel | C++ shim |
| `rollio-device-button-cora` | `std_msgs/Bool` | `EpisodeCommand` (double-click FSM) | pure Rust (fixed CDR layout) |
| `rollio-device-metadata-cora` | `CameraInfo`, `TFMessage` | latched `RecordingMetadata` | C++ shim |
| `rollio-device-camera-cora` | `sensor_msgs/Image`, `foxglove_msgs/CompressedVideo` | `CameraFrameHeader` (H.264 default) | C++ shim |

Each driver implements the standard device contract (`probe`, `query`, `validate`,
`run`). **`probe --json`** RPCs the bridge list service and filters topics the
driver understands — it does **not** spawn a temporary DDS participant.

**Process granularity:** setup typically creates **one device entry per topic**
(one IMU wrist, one tactile finger, …). `metadata-cora` is the exception: one
process aggregates many `camera_info` / `tf_static` channels. `camera-cora`
groups four channels per physical mount (raw + H.264 × left/right or similar).

Example reference config with real robot topic names:
[`config/cmd-cora-airbot-g2t.toml`](../../config/cmd-cora-airbot-g2t.toml).

Per-crate READMEs under `sensors/*_cora/`, `robots/gripper_cora/`, and
`cameras/camera_cora/` document CLI and channel `extra` keys.

---

## Controller lifecycle

[`controller/src/cora_bridge.rs`](../../controller/src/cora_bridge.rs) owns a
**lazy, per-process** `CoraBridgeHandle`:

| Phase | Bridge behavior |
| --- | --- |
| **`rollio setup`** | Started **before** device discovery so Cora probes can RPC the bridge. Failure is **non-fatal** — probes return empty lists and non-Cora setup continues. |
| **`rollio collect`** | Started **before** spawning Cora device children when the config contains any relay-based `*-cora` driver. Failure is **fatal**. |
| **Episode start** | Best-effort **`request_idr`** so H.264 recordings begin on a decodable keyframe. |
| **Exit** | `Drop` SIGTERMs the bridge (same process only — setup and collect are separate invocations). |

Bridge logs: `{log_dir}/cora-bridge.log`.

Only **one** bridge participant runs at a time within a given `rollio` process;
`ensure_started` is idempotent.

---

## Setup wizard: the Cora step

Standard setup flow (see [README](../../README.md)) adds a dedicated step
**after Devices**:

```
Devices → Cora → (Pairing) → States → Storage → Preview
```

Implementation:

- [`controller/src/setup/state.rs`](../../controller/src/setup/state.rs) —
  `SetupStep::Cora` in `visible_steps()`
- [`ui/web/src/SetupApp.tsx`](../../ui/web/src/SetupApp.tsx) — `CoraStep` UI

During discovery the controller:

1. Brings up `rollio-cora-bridge` (see above).
2. Runs each `rollio-device-*-cora probe --json`.
3. Aggregates discovered topics into **available devices** for the Cora step.

The operator selects topics to record. The UI shows:

- **Relay sensors** (IMU, tactile, gripper) — one row per topic
- **Buttons** — episode trigger (`EpisodeCommand`)
- **Metadata** — `camera_info` / `tf_static` (merged into one metadata writer)
- **Cameras** — grouped cards per mount; H.264 on by default, raw opt-in

Selected entries become `[[devices]]` blocks in `config.toml` with
`[devices.channels.extra] cora_topic = "…"`. Relay-based drivers no longer
receive per-device `dds_domain_id` — domain configuration is bridge-only.

If the Cora step stays empty, check that `cora-sdk` is installed, the robot
stack is publishing, and the bridge could start (see [Configuration](#configuration)).

---

## Configuration

### DDS domain ID

The bridge joins **one** DDS domain. Resolution
([`rollio_bus::cora_discovery::resolve_dds_domain_id`](../../rollio-bus/src/cora_discovery.rs)):

| Priority | Source |
| --- | --- |
| 1 | `ROLLIO_DDS_DOMAIN_ID` — explicit operator override |
| 2 | `/opt/robot_app/configs/framework_config.json` → `dds.domain_id` (or top-level `domain_id`) |
| 3 | `ROS_DOMAIN_ID` |
| 4 | `0` |

The controller passes the resolved value to the bridge as
`rollio-cora-bridge run --domain-id <N>`. On a factory robot image, priority 2
usually matches the rest of the Cora stack without extra env vars.

Override the framework config path with **`ROLLIO_CORA_FRAMEWORK_CONFIG`**.

### Runtime environment

| Variable | When to set |
| --- | --- |
| `ROLLIO_DDS_DOMAIN_ID` | Robot uses a non-default domain and framework config is missing or wrong |
| `ROLLIO_CORA_FRAMEWORK_CONFIG` | Framework config not at the default path |
| `ROLLIO_CORA_BRIDGE_LD_LIBRARY_PATH` | Dev host: prepend extra dirs to bridge `LD_LIBRARY_PATH` (production wrappers already set `/opt/cora/lib`) |
| `ROLLIO_CORA_PROBE_DEBUG` | Log every topic returned by bridge list during `probe` |

Installed **`rollio-cora`** wrappers always set
`LD_LIBRARY_PATH=/opt/cora/lib:/opt/robot_app/lib` and preload the three Cora
SDK/Fast-DDS stable symlinks — required on robot images where the operator
shell may have sourced ROS. No post-install command is required.

For a deployed-machine participant-start failure, run
[`scripts/verify-cora-bridge.sh`](../../scripts/verify-cora-bridge.sh). It
captures the bridge selftest with both the normal loader environment and an
`LD_PRELOAD` set containing the SDK's Cora/Fast-DDS libraries, then stores the
logs and loader evidence under `/tmp`.

For an older deployment that predates these wrappers, the one-time migration
helper [`scripts/fix-cora-sdk-runtime.sh`](../../scripts/fix-cora-sdk-runtime.sh)
is still available. New OTA installs do not need it.

### Device / channel config

Minimal IMU example (after setup or hand-edited):

```toml
[[devices]]
name = "imu_head"
executable = "rollio-device-imu-cora"
driver = "imu-cora"
id = "robot__imu__head__data"
bus_root = "imu_head"

[[devices.channels]]
channel_type = "imu"
kind = "sensor"
enabled = true
publish_sensors = ["imu_accel_gyro"]

[devices.channels.extra]
cora_topic = "/robot/imu/head/data"
```

Common **`[devices.channels.extra]`** keys:

| Key | Drivers | Meaning |
| --- | --- | --- |
| `cora_topic` | all | ROS topic name (leading `/`; bridge normalizes `rt/` wire names) |
| `role` | button, metadata | `"episode"` or `"metadata"` |
| `channel_kind` | metadata | `"camera_info"` or `"tf_static"` |
| `pointcloud_field_map`, `tactile_point_count` | tactile | PointCloud2 field layout (often prefilled from probe) |
| `joint_name` | gripper | Which joint from `JointState` to expose |
| `kind` | camera | `"h264"` (default record) or `"raw_image"` |

Per-device `dds_domain_id`, `cora_qos`, and `cora_participant_name` from older
configs are **obsolete** — QoS is taken from the publisher at bridge discovery
time; the bridge owns the participant.

More commented examples: [`config/config.example.toml`](../../config/config.example.toml).

---

## Building without Cora

Skip Cora crates entirely when the SDK deb is unavailable:

```bash
./build.py build --no-coracam
./build.py package --targets core   # omit rollio-cora deb
```

This excludes `cora-bridge`, `cora-relay-client`, and all `*-cora` device
crates from the Cargo workspace build.

---

## Further reading

| Document | Contents |
| --- | --- |
| [legacy/2026-06-10-cora-bridge-redesign.md](legacy/2026-06-10-cora-bridge-redesign.md) | Original bridge redesign (motivation, RawCdr relay, setup model) |
| [legacy/2026-06-10-cora-deploy-reference.md](legacy/2026-06-10-cora-deploy-reference.md) | Real-robot topic inventory and on-machine validation notes |
| [debian-cora/README.md](../../debian-cora/README.md) | Package layout and wrapper behavior |
