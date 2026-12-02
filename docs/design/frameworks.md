# Framework architecture

Rollio is a **multi-process CLI framework**. The operator runs a single command
(`rollio collect` or `rollio setup`); the **controller** spawns every other
module as a child process. All high-bandwidth data moves over **iceoryx2**
(zero-copy shared memory). The UI talks to preview/control bridges over
**WebSocket** only.

## Architecture overview

```mermaid
flowchart TB
    subgraph operator["Operator"]
        CLI["Terminal / Browser UI"]
    end

    subgraph orchestration["Orchestration"]
        CTRL["rollio (controller)"]
        CS["rollio-control-server"]
        GW["rollio-web-gateway"]
    end

    subgraph devices["Devices (rollio-device-*)"]
        CAM["Cameras"]
        ROB["Robots"]
        SNS["Sensors"]
    end

    subgraph pipeline["Recording pipeline"]
        ENC["rollio-encoder (×N streams)"]
        VIS["rollio-visualizer"]
        TR["rollio-teleop-router (×pairs)"]
        ASM["rollio-episode-lerobot / mcap"]
        STO["rollio-storage-local / dataloop"]
    end

    subgraph ipc["iceoryx2 bus"]
        BUS(("shared-memory topics"))
    end

    CLI <-->|WebSocket| GW
    GW <-->|proxy| CS
    GW <-->|proxy| VIS
    CS <-->|episode + setup cmds| CTRL

    CTRL -->|spawn + config-inline| devices
    CTRL -->|spawn| ENC
    CTRL -->|spawn| VIS
    CTRL -->|spawn| TR
    CTRL -->|spawn| ASM
    CTRL -->|spawn| STO
    CTRL -->|spawn| CS
    CTRL -->|spawn| GW

    CAM & ROB & SNS -->|frames / states| BUS
    BUS --> ENC
    BUS --> VIS
    BUS --> TR
    BUS --> ASM
    ENC -->|preview| BUS
    ENC -->|video-ready| BUS
    TR -->|commands| BUS
    ASM -->|episode-ready| BUS
    STO -->|episode-stored| BUS
    CTRL <-->|control/events| BUS
```

## Executables and roles

| Executable | Role | Config slice |
| --- | --- | --- |
| `rollio` | Orchestrator: setup wizard, collect supervisor, episode FSM | Full `ProjectConfig` |
| `rollio-device-{driver}` | Hardware/simulated source | `BinaryDeviceConfig` per device |
| `rollio-encoder` | Per-stream record + preview | `EncoderRuntimeConfigV2` |
| `rollio-visualizer` | Preview WebSocket bridge | `VisualizerRuntimeConfigV2` |
| `rollio-teleop-router` | Leader→follower command forwarding | `TeleopRuntimeConfigV2` per pairing |
| `rollio-episode-lerobot` / `rollio-episode-mcap` | Episode assembly | `AssemblerRuntimeConfigV2` |
| `rollio-storage-local` / `rollio-storage-dataloop` | Persistence | `StorageRuntimeConfig` |
| `rollio-control-server` | UI ↔ iceoryx2 control plane | `port`, `role` (derived at spawn) |
| `rollio-web-gateway` | Static UI + WS proxy | `UiRuntimeConfig` |
| `rollio-monitor` | Metrics/thresholds (stub) | `[monitor]` |

Each module README under the repo root documents that executable in more detail,
including an example config block with defaults.

## Device executable contract

Every `rollio-device-*` binary implements the same subcommand surface:

| Subcommand | Purpose | Typical flags |
| --- | --- | --- |
| `probe` | List connected device IDs | `--json` for machine output; ≤200 ms |
| `validate <id>` | Confirm ID + channel types still available | `--channel-type` (repeatable), `--json` |
| `query <id>` | Capabilities, profiles, limits, teleop metadata | `--json` (used by setup wizard) |
| `run` | Long-lived publisher/subscriber | `--config` or `--config-inline` (TOML) |

Runtime configuration is always passed as **TOML** (file or inline string) so the
controller can slice the master project config without fragile CLI flag lists.

Discovery is hybrid:

1. **In-tree registry** — known drivers compiled with the workspace.
2. **`PATH` scan** — any `rollio-device-*` on `$PATH` (pip/cargo installs).
3. **`--sim-pseudo N`** — injects synthetic IDs for `rollio-device-pseudo` only.

See [device-as-binaries.md](device-as-binaries.md) for the full contract.

## Non-device executables

| Binary | Subcommands | Notes |
| --- | --- | --- |
| `rollio-encoder` | `probe`, `run` | `probe` reports FFmpeg/NVENC/VAAPI availability |
| `rollio-teleop-router` | `run` | One process per `[[pairings]]` entry |
| `rollio-episode-*` | `run` | Subscribes control + encoder + robot topics |
| `rollio-storage-*` | `run` | Moves or merges staged episodes |
| `rollio-visualizer` | (flags only) | `--config` / `--config-inline`, port overrides |
| `rollio-control-server` | (flags only) | `--config-inline` with `{ port, role }` |
| `rollio-web-gateway` | (flags only) | `--config-inline` with `UiRuntimeConfig` |

## Control plane vs data plane

**Control plane** (controller + UI bridges):

- `control/episode-command` — trigger/abort from UI or hardware buttons
- `control/events` — recording boundaries, shutdown
- `control/episode-status` — FSM state for UI
- `setup/command`, `setup/state` — wizard during `rollio setup`
- `{bus_root}/{channel}/control/mode` — per-channel robot/camera mode

**Data plane** (everything else):

- `{bus_root}/{channel}/frames`, `.../preview`
- `{bus_root}/{channel}/states/{kind}`, `.../commands/{kind}`
- `encoder/video-ready`, `assembler/episode-ready`, `storage/episode-stored`
- `encoder/backpressure`

The controller **never** subscribes to camera frames or joint streams.

## Setup vs collect

| Mode | Command | Spawns | Purpose |
| --- | --- | --- | --- |
| Setup | `rollio setup` | Preview stack + web wizard | Discover hardware, pair teleop, write config |
| Collect | `rollio collect` | Full pipeline | Record episodes to storage backend |

Both modes share devices, encoders, and visualizer for live preview; only
collect adds assembler, storage, teleop routers (in teleop mode), and episode
recording.
