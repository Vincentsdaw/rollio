# Episode lifecycle

Episodes are the atomic unit of collected data. The **controller FSM** is the
single authority for episode state; every input source (terminal UI, web UI,
hardware button via `clapper`) sends the same two commands.

## Commands

| Command | UI input | FSM action |
| --- | --- | --- |
| `Trigger` | Single press of `trigger_key` (default **`s`**) | Advance: Idle→Recording, Recording→Pending, Pending→Idle (keep) |
| `Abort` | Double press of `abort_key` (default **`x`**, 1 s window) | Cancel: Recording→discard, Pending→discard, Idle→no-op |

Legacy four-step Start/Stop/Keep/Discard was collapsed into this two-key model
so physical buttons and keyboard shortcuts share one protocol. See
[legacy/episode-trigger-abort.md](legacy/episode-trigger-abort.md) for the full spec and
clapper integration.

## States

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Recording: Trigger
    Recording --> Pending: Trigger
    Pending --> Idle: Trigger (keep)
    Recording --> Idle: Abort (discard)
    Pending --> Idle: Abort (discard)
```

| State | Operator sees | Pipeline behavior |
| --- | --- | --- |
| **Idle** | Live preview, no episode timer | Devices stream; encoders idle; assembler buffers empty |
| **Recording** | Timer running | Encoders write media; assembler buffers states/actions |
| **Pending** | "Finalize?" prompt (implicit — next Trigger keeps) | Encoders flush; assembler waits for `VideoReady` |

## Recording phase

When the FSM enters **Recording**:

1. Controller publishes **`RecordingStart`** on `control/events`.
2. Each **encoder** begins muxing for the current episode index.
3. **Assembler** subscribes and buffers timestamped robot observations and
   follower commands.
4. **Teleop router** (teleop mode) continues forwarding leader→follower commands;
   those commands are what the assembler records as **actions**.

Preview keeps running throughout — operators always see live video and joint
bars.

## Finalization (keep)

On Trigger from **Pending** (or Trigger from Recording then Trigger again):

1. Controller publishes **`RecordingStop`**.
2. Encoders flush files and emit **`VideoReady`** per stream.
3. Assembler resamples buffers, writes Parquet/metadata, stages under
   `[assembler] staging_dir`.
4. Assembler publishes **`EpisodeReady`**.
5. **Storage** moves/merges into `[storage] output_path` and publishes
   **`EpisodeStored`**.
6. FSM returns to **Idle**; episode counter increments.

The operator can start the next episode as soon as the FSM is Idle; staging and
storage may still be finishing the previous episode in the background.

## Discard

**Abort** during Recording or Pending:

1. Controller publishes **`RecordingDiscard`** (or equivalent discard event).
2. Encoders delete partial files.
3. Assembler drops in-memory buffers.
4. FSM returns to **Idle** without storage write.

## Backpressure

If encoder or storage queues saturate:

- **Between episodes:** controller blocks new Trigger until queues drain; UI
  shows a warning.
- **During recording:** controller may abort the current episode automatically
  (rare with properly sized `[storage] queue_size` and encoder queues).

## Output layout

Format is selected by `[episode] format`:

| Format | Assembler | Storage worker | Layout |
| --- | --- | --- | --- |
| `lerobot-v2.1` | `rollio-episode-lerobot` | `rollio-storage-local-lerobot` | `data/`, `videos/`, `meta/info.json` |
| `lerobot-v3.0` | `rollio-episode-lerobot` | `rollio-storage-local-lerobot` | LeRobot v3 sharded layout |
| `mcap` | `rollio-episode-mcap` | `rollio-storage-local` | Single MCAP file per episode |

Nominal FPS (`[episode] fps`) is metadata for indexing; raw recordings are
variable frame rate with per-frame timestamps.

## Minimal demo behavior

With [`config/config.minimal-demo.toml`](../config/config.minimal-demo.toml):

- **Leader** pseudo arm in **free-drive** publishes sinusoidal joint motion.
- **Follower** in **command-following** tracks via teleop router.
- Two pseudo cameras stream color bars.
- Press **`s`** to start recording, **`s`** again to stop, **`s`** once more to
  keep; **`x`** (double-tap) aborts at any active stage.

See the main [README](../README.md) for step-by-step instructions with
screenshots.
