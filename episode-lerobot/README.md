# rollio-episode-lerobot

**Episode assembler (“staging”)**: during **`rollio collect`**, this process turns **raw encoded media files + time-aligned robot samples** captured over iceoryx2 into the **LeRobot-ish dataset layout** your `ProjectConfig` describes, then hands off a **`EpisodeReady`** envelope to storage.

---

## Concepts & behaviors

### Where it sits in the pipeline

1. Devices stream **sensor** data; encoders write **video/depth** artifacts when recording.
2. **`rollio` (controller)** publishes **`ControlEvent`** boundaries (start/stop/keep/discard).
3. Encoders signal **`VideoReady`** when their files for an episode are flushed and named predictably.
4. **This assembler** subscribes those signals, drains the observation/action ICE topics referenced in **`AssemblerRuntimeConfigV2`**, builds Parquet / sidecars, stages them under a temp directory tree.
5. It publishes **`EpisodeReady`** so **`rollio-storage-local`** can atomically bless the episode into your dataset folder.

### Multi-channel robots (mental model)

A single physical robot may contribute **many** ICE streams (arm joints, gripper parallel position, …). Assembler config explicitly lists **which** `{bus_root}/{channel}/states/{kind}` and **`.../commands/{kind}`** rows to log. Missing config → data never hits the dataset even if it is on the bus.

**Channel modes** (free-drive vs following) are **not** inferred here; the assembler **records** what appears on the configured topics. Policy belongs to operators + drivers.

### Subcommands

Only **`run`**:

- **`--config`** / **`--config-inline`** — accept **`AssemblerRuntimeConfigV2`** (the controller embeds the full project TOML inside that struct for traceability).

Heavy CPU / disk work runs on a **worker thread** so iceoryx2 subscribers can still drain high-rate rings.

---

## iceoryx2

**Subscribe:** `control/events`; `encoder/video-ready`; each configured observation `.../states/...`; each configured action `.../commands/...`.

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
