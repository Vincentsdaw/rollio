# Conceptual models

Rollio organizes teleoperation data collection around four cooperating concepts.
Each maps to one or more **standalone executables** the controller spawns at
runtime; they never link against each other at build time.

## Device

A **device** is a physical or simulated data source exposed as a separate
process (`rollio-device-*`). One device process may host **multiple channels**:

| Channel kind | Examples | Publishes |
| --- | --- | --- |
| Camera | `color`, `depth`, `infrared` | Raw or compressed frames on `{bus_root}/{channel}/frames` |
| Robot | `arm`, `g2`, `e2` | Joint/end-effector states on `{bus_root}/{channel}/states/{kind}`; accepts commands on `.../commands/{kind}` |
| Sensor | `imu`, `tactile`, `button` | Typed sensor samples |

Devices are discovered via **`probe`**, validated with **`validate`**, described
with **`query --json`**, and run with **`run --config-inline`**. The controller
never embeds driver-specific logic — capabilities flow from the driver's query
response.

Robot channels have a **mode** (free-drive, command-following, disabled) changed
at runtime on `{bus_root}/{channel}/control/mode`.

## Encoder

An **encoder** is one process **per recorded camera stream**. It subscribes to
device frames, optionally transcodes pixel formats, writes video/depth artifacts
during an episode, and always maintains a **preview tap** (downscaled RGB or
encoded thumbnail) for the UI.

Encoders react to global **`ControlEvent`** messages (recording start/stop,
shutdown) and signal **`VideoReady`** when an episode's media files are flushed.

## Assembler

The **assembler** turns episode-scoped observations into a **dataset layout**:

1. Buffers robot state and action samples from configured iceoryx2 topics during
   recording.
2. Waits for all encoders to finish (`VideoReady` / end-of-stream).
3. Resamples tabular data to the nominal FPS, writes Parquet (or MCAP), and
   stages a complete episode directory.

Format backends: **LeRobot v2.1/v3.0** (`rollio-episode-lerobot`) or **MCAP**
(`rollio-episode-mcap`). The assembler publishes **`EpisodeReady`** when staging
is complete.

## Storage

**Storage** receives a staged episode and **persists** it to the configured
backend. Today:

- **Local filesystem** — move or merge into `output_path`.
- **Dataloop** — cloud upload with spill/retry queue.

Storage publishes **`EpisodeStored`** so the controller can advance episode
counters and release staging backpressure.

---

## How they connect

```
Devices ──frames──► Encoders ──files──► Assembler ──EpisodeReady──► Storage
   │                      │                  ▲
   └──states/commands─────┴──(buffered)──────┘
```

The **controller** (`rollio`) does not sit on the data plane. It supervises
child processes, translates UI **episode commands** into **`ControlEvent`**
broadcasts, and owns the episode FSM.

See [frameworks.md](frameworks.md) for the full process graph and [episode.md](episode.md)
for lifecycle details.
