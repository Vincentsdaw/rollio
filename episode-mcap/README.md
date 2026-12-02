# rollio-episode-mcap

**Episode assembler for MCAP format.** During `rollio collect`, merges encoded
media and buffered robot samples into a **single time-ordered MCAP file** per
episode, then hands off to [`rollio-storage-local`](../storage/local/README.md).

See [docs/design/concept.md](../docs/design/concept.md) for the assembler role in the
pipeline.

Messages from all channels are merged into global log_time order before write,
so a correct episode file is strictly ordered with no overlapping chunks.

## Configuration

```toml
[episode]
format = "mcap"                  # selects this assembler + storage-local
fps = 30                         # default — nominal indexing FPS
chunk_size = 1000                # default (unused for single-file MCAP layout)

[assembler]
missing_eos_timeout_ms = 30000   # default
staging_dir = "/dev/shm/rollio"  # default on Linux
staging_slots = 4                # default
```

## Acceptance gate: `scripts/mcap-check.py`

Every episode MCAP must pass the ordering/overlap regression checker before it
is considered well-formed:

```sh
python3 scripts/mcap-check.py path/to/episode.mcap
```

The script reports three things and exits non-zero if the hard invariants are
violated (so it works as a CI regression gate):

1. **File-order out-of-order count + max backward jump** — messages are scanned
   in *physical file order* (not log_time-sorted). Any adjacent pair where
   `log_time` decreases is a backward jump.
2. **Chunk max-concurrent-overlap** — a sweep-line over the chunk index
   `[message_start_time, message_end_time]` ranges. Counts the most chunk
   ranges overlapping at any instant.
3. **Per-channel stats** — message count, median interval, p99 interval, and
   gap count (intervals exceeding 3× the channel median, i.e. a likely missing
   sample) for every topic.

### Pass criteria

A correct episode satisfies all of:

- **0 backward jumps** in file order.
- **chunk overlap max-concurrent == 1** (no overlapping chunks). `n/a` for an
  unchunked/unindexed file is also acceptable.
- **per-channel rates within a few % of the source** stream rate. Inspect the
  per-channel median/p99 and `gaps` column.

Only the first two (ordering + overlap) are **hard-fail** and decide the exit
code. Per-channel gaps are reported but never fail the gate, because some gaps
are load-dependent and acceptable — review them, don't block on them.

### Exit code

- `0` — passes the ordering + overlap gate.
- non-zero — backward jumps present, or overlap max-concurrent > 1.

### Flags

- `--json` — machine-readable output instead of the human-readable report.

### Cross-checking overlap

The computed `max concurrent` should match the `overlaps:` line from the MCAP
CLI:

```sh
mcap info path/to/episode.mcap   # look at "overlaps: [max concurrent: N]"
```

## What a bad file looks like

The old channel-grouped writer produced files with interleaved, overlapping
chunks. On such a file the checker reports many backward jumps and
`max concurrent` well above 1, and exits non-zero — exactly the regression this
gate is meant to catch.

## Tests

```sh
python3 -m pytest scripts/test_mcap_check.py -q   # if pytest is installed
python3 scripts/test_mcap_check.py                # plain-assert fallback
```
