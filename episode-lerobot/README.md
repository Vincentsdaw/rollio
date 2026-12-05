# rollio-episode-lerobot

## Aligned LeRobot v2.1 export

PiPER single/dual configs enable `[episode.lerobot]`. Other configurations retain
legacy export unless they opt in. The normal Stop → Keep → all-camera EOS → stage
worker → local storage path performs the export; no separate conversion command
is required.

```toml
[episode.lerobot]
state_fields = [
  "piper_left/arm/joint_position", "piper_left/gripper/parallel_position",
  "piper_right/arm/joint_position", "piper_right/gripper/parallel_position",
]
camera_max_age_ms = 80
state_max_age_ms = 100
```

`state_fields` lists recorded observation keys in training order. It generates
`observation.state` as float32 (14 values for dual PiPER, 7 for single PiPER).
`action` is float32 in pairing/record_actions order and excludes `training=false`
streams. Auxiliary observation columns and high-frequency raw values remain
available. Feature names, dimensions and normalization statistics follow the
actual exported vectors. State and action units remain the driver's units
(joint radians, gripper metres for PiPER).

`src/alignment.rs` finds a common valid interval using source camera timestamps
and first available robot samples. Each row selects the latest sample at or
before its target time. Observations must be finite, correctly sized and no
older than `state_max_age_ms`; training actions use their own `max_age_ms`.
Images must be no older than `camera_max_age_ms`. Camera coverage missing at
recording start/end for more than that limit is also rejected, so large losses
cannot be hidden by cropping. These are acceptance limits, not hardware
synchronization guarantees. Interior over-limit gaps reject the episode.

Source MP4 muxing requests a 1,000,000 Hz movie and video-track timescale.
Older FFmpeg versions round the first edit to milliseconds. The exporter
accepts that fixed offset when all frame intervals agree and uses the original
capture timestamps for alignment. The source manifest retains both muxed and
original packet PTS. Tests exercise the source muxer and aligned export path.
Missing packet durations (libx264 can return zero) are filled from adjacent
positive DTS intervals; the last sample uses its preceding interval. A lone
sample gets one encoder tick. This prevents MP4 from excluding the last frame
at its edit-list endpoint. Existing positive durations and all PTS/DTS/source
timestamps remain unchanged; frame-count and timestamp checks stay strict.

`src/aligned_video.rs` decodes the selected frames and encodes H.264 MP4 (libx264,
CRF 18, veryfast, two encoder threads) with exactly one frame per row, PTS `i/fps`.
Repeated image selections are allowed and counted. Source frames are never
independently shifted to make their capture times appear equal. Final videos
are decoded again to check frame count and PTS within 0.1 ms of the grid.
This costs extra encoding time and storage compared with packet-only muxing.

Each saved `raw/chunk-XXX/episode_YYYYYY/` contains:

- original per-stream Parquet with timestamps relative to **controller** start;
- `videos/`: original encoded video, before training resampling;
- `camera_sources.json`: decoded PTS, source timestamps and source frame IDs;
  video paths are relative to this episode's raw directory and survive renumbering;
- `alignment.json`: each target time, selected source index/time/age, repeated
  rows, crop durations and configured thresholds. Its controller episode ID
  refers to the recording attempt, not the final saved ID.

Training Parquet/video timestamps start at zero relative to `training_start_us`
in `meta/episodes.jsonl`. `controller_start_us` and `controller_stop_us` keep their
original meanings. Rejected exports keep source data and diagnostics in the
staging `recovery/` directory; `/dev/shm` recovery is volatile. Local storage
rejects changes to a unified-state dataset's feature schema before moving files.
The PiPER configs use new `*-v21-home-aligned` output directories to avoid mixing with
historical exports. Historical datasets are not rewritten.

Validation includes causal/stale/invalid-sample rejection, three-camera phase
shifts, image selection through dropped/repeated frames, float32 state/action
layout, metadata/statistics, and storage schema rejection. The ignored
`alignment::tests::replay_recorded_episode` test can run an externally supplied
fixture through the same exporter without hardware. It is a development test,
not the normal collection path.

`python scripts/check_episode_alignment.py DATASET --episode N` verifies raw
selection against the training origin and checks source-camera audit records.
Its default 10 ms cross-arm skew threshold is a separate diagnostic; satisfying
export age limits does not imply this stricter check passes.


**Episode assembler (“staging”)**: during **`rollio collect`**, this process turns **raw encoded media files + time-aligned robot samples** captured over iceoryx2 into the **LeRobot-ish dataset layout** your `ProjectConfig` describes, then hands off a **`EpisodeReady`** envelope to storage.

---

## Concepts & behaviors

### Where it sits in the pipeline

1. Devices stream **sensor** data; encoders write **video/depth** artifacts when recording.
2. **`rollio` (controller)** publishes **`ControlEvent`** boundaries (start/stop/keep/discard).
3. Encoders publish encoded recording packets and signal **EndOfStream** after flushing each camera.
4. **This assembler** buffers recording packets and the observation/action topics in **`AssemblerRuntimeConfigV2`**, builds videos, Parquet and sidecars in its stage worker.
5. It publishes **`EpisodeReady`** so **`rollio-storage-local-lerobot`** can atomically bless the episode into your dataset folder.

### Multi-channel robots (mental model)

A single physical robot may contribute **many** ICE streams (arm joints, gripper parallel position, …). Assembler config explicitly lists **which** `{bus_root}/{channel}/states/{kind}` and **`.../commands/{kind}`** rows to log. Missing config → data never hits the dataset even if it is on the bus.

**Channel modes** (free-drive vs following) are **not** inferred here; the assembler **records** what appears on the configured topics. Policy belongs to operators + drivers.

### Subcommands

Only **`run`**:

- **`--config`** / **`--config-inline`** — accept **`AssemblerRuntimeConfigV2`** (the controller embeds the full project TOML inside that struct for traceability).

Heavy CPU / disk work runs on a **worker thread** so iceoryx2 subscribers can still drain high-rate rings.

---

## iceoryx2

**Subscribe:** `control/events`; per-camera `recording-packets`; each configured observation `.../states/...`; each configured action `.../commands/...`.

**Publish:** `assembler/episode-ready`.

---

## Lifecycle

**Spawned by:** `rollio collect` as child **`assembler`**.

**Children:** internal worker only.

---

## Built product & dependencies

**Binary:** `rollio-episode-lerobot`. Rust + **Parquet/Arrow** + iceoryx2.

**APT / system:** standard workspace toolchain; no extra daemons.

## Configuration

Episode format and assembler staging:

```toml
[episode]
format = "lerobot-v2.1"        # default — or "lerobot-v3.0"
fps = 30                         # default — nominal dataset FPS (1..=1000)
chunk_size = 1000                # default — episodes per chunk directory

[assembler]
missing_eos_timeout_ms = 30000   # default — wait for encoder EOS after stop
staging_dir = "/dev/shm/rollio"  # default on Linux
staging_slots = 4                # default — max in-flight staged episodes (1..=64)
```

Observation/action topic lists are built from `[[devices.channels]]`
`recorded_states` and pairing follower commands at collect startup.

## See also

- [`rollio-storage-local-lerobot`](../storage/local-lerobot/README.md), [`rollio-encoder`](../encoder/README.md).

## Explicit recording selection

A pairing can set `record_actions` to select generic streams instead of legacy
per-driver defaults. Entries have `source = "command" | "action"`, `kind`
(the wire message kind), `name` (topic suffix), `training` (default true), and
`retain_previous_sample` (default false). The list order defines training action
order. `training=false` preserves the raw stream but excludes it from `action`.
The publisher must already support the selected topic: selecting a stream does
not enable a driver publisher. PiPER still enables `motion.record_sent_actions`;
Nero still enables the existing `record_ik_joint_action` route tap.

For example, PiPER's Cartesian request and sent joint target are distinct:

```toml
record_actions = [
  { source = "command", kind = "end_pose", name = "end_pose", training = false },
  { source = "action", kind = "joint_position", name = "joint_position_sent", retain_previous_sample = true },
]
```

If any selected action requests previous-sample retention, the assembler keeps
bounded pre-start history for robot streams, allowing the first row to use the
last real sample at/before RecordingStart. Original project configs without
`record_actions` retain their legacy selection semantics. All cameras share the
same controller episode boundary and must supply EOS before a kept episode is
staged. Shutdown preserves unconfirmed captures in `staging_dir/recovery/`,
marked invalid and separate from the finalized dataset; this is best effort,
not crash-safe recording. `scripts/check_episode_alignment.py` checks robot rows
and video timing for the Rollio v2.1 layout.
