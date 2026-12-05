# rollio-storage-local-lerobot

**Persists finished LeRobot v2.1 episodes to disk** by merging each staged
episode into a shared data/tb5z035i/workspaceset root. It is the LeRobot-aware downstream consumer
of **`EpisodeReady`**: verify staging tree, merge `data/tb5z035i/workspace/`, `videos/`, `raw/`,
append `meta/*.jsonl`, union `meta/info.json` features, then publish
**`EpisodeStored`**.

---

## Concepts & behaviors

### Why this crate is LeRobot-specific

A LeRobot v2.1 data/tb5z035i/workspaceset is a *shared root* across episodes: Parquet rows
accumulate, `meta/episodes.jsonl` appends, `meta/info.json` carries the union
of every feature ever recorded. None of that applies to MCAP (one self-
contained file per episode) or future HTTP uploads, so the per-format merge
logic lives here instead of in the generic
[`rollio-storage-local`](../local/README.md) mover.

### Backpressure

`rollio-storage-local-lerobot` no longer emits `encoder/backpressure`. The
assembler's staging-slot semaphore (`staging_slots` in the `[assembler]`
section) is the single source of backpressure for the local pipeline.

### Saved episode numbering

The serial storage worker allocates a dataset episode index only when an
assembled, kept episode reaches storage. The first saved index is 0; later
indices are one greater than the maximum in `meta/episodes.jsonl` and
`data/chunk-*/episode_*.parquet`. Discarded or assembly-rejected attempts do not
consume saved numbers. Allocation reads disk again after restart. Existing
sparse datasets are continued after their maximum index, not rewritten.

This allocation updates data/video/raw paths (including chunk directories),
Parquet `episode_index`, episode metadata and statistics together. Global
`index`/`global_index` remain continuous across saved rows. Robot samples, video
bytes and timestamps are preserved. Existing destination files are rejected
before staging is changed, rather than overwritten.

IPC recording-attempt IDs remain unique within the collection session so late
camera packets/EOS cannot be mistaken for a new recording after discard.
`EpisodeStored.episode_index` still acknowledges that original attempt, and
`meta/episodes.jsonl.controller_episode_index` records it for log correlation.
Storage logs show `recording_attempt=... dataset_episode=...`; on-disk filenames
and training rows use the latter. This change targets local LeRobot storage;
the MCAP mover and other backends are unchanged. It does not repair preexisting
holes or change video timing/observation feature definitions.

### Subcommands

Only **`run`** with **`StorageRuntimeConfig`** via **`--config`** or
**`--config-inline`**. Worker thread drains an unbounded queue; main thread
stays responsive to **`control/events`**.

---

## iceoryx2

**Subscribe:** `control/events`; `assembler/episode-ready`.

**Publish:** `storage/episode-stored`.

---

## Lifecycle

**Spawned by:** `rollio collect` child **`storage`** when
`[episode] format` is `lerobot-v2.1` (or `lerobot-v3.0`) and
`[storage] backend = "local"`.

**Children:** worker thread(s) only.

---

## Built product & dependencies

**Binary:** `rollio-storage-local-lerobot`. Filesystem permissions must
allow writes to **`output_path`**.

## Configuration

Same `[storage]` section as generic local storage:

```toml
[storage]
backend = "local"                # default
output_path = "./output"         # required — LeRobot dataset root
queue_size = 32                  # default
```

Spawned when `[episode] format` is `lerobot-v2.1` or `lerobot-v3.0`.

## See also

- [`rollio-storage-local`](../local/README.md) — generic per-episode mover used for non-LeRobot formats (e.g. MCAP).
- [`rollio-episode-lerobot`](../../episode-lerobot/README.md), [`rollio` controller](../../controller/README.md).
