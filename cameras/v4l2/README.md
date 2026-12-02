# rollio-device-v4l2

**Linux V4L2** capture driver: reads `/dev/video*` via mmap and publishes frames on Rollio’s **hierarchical** camera topics so **`rollio-encoder`** and the rest of the pipeline can treat a webcam like any other camera channel.

---

## Concepts & behaviors

### One V4L device ≈ one logical Rollio device (today)

The current driver expects **exactly one enabled camera channel** per config (typically `channel_type = "color"`). That channel becomes the only streaming surface for that process.

### Cameras vs robots (terminology)

This driver only implements **camera** semantics:

- There is **no per-channel joint “mode”** IPC loop like on arms (no `.../control/mode` subscription in this binary).
- **Enabled** in practice means “**`run` is alive** and publishing frames”; discovery still advertises enabled/disabled **modes** in **`query`** for wizard consistency.

### Pixel formats (mental model)

- The **bus** `pixel_format` in config (rgb24, bgr24, yuyv, mjpeg) tells consumers what’s in the iceoryx payload.
- **Heavy** conversion (YUYV→RGB, JPEG decode) is intentionally pushed to **`rollio-encoder`** when you ship raw YUYV/MJPEG from the device. This driver only does **cheap** fixes (RGB↔BGR swap, grey→RGB expand). If you pick an impossible combo, **`run`** fails fast at startup with an actionable error.

### Subcommands

#### `probe`

Scans `/dev/video*`, skips non-capture nodes and likely **RealSense** V4L nodes (those use a dedicated driver). **`--json`** returns ID list.

#### `validate <id>`

Ensures the path opens as capture and (if **`--channel-type`** is given) that it’s compatible with **`color`**.

#### `capabilities <path>`

JSON dump of modes (native fourcc, resolution, fps). Older workflows; **`query`** is preferred for setup.

#### `query <id>`

Builds **`DeviceQueryResponse`** with realistic **`CameraChannelProfile`** rows (each profile states which **bus** `pixel_format` matches which V4L native format — important so MJPEG-only webcams don’t get mis-labeled as rgb24).

#### `run`

Single-threaded loop: mmap capture → optional cheap convert → publish on **`{bus_root}/{channel_type}/frames`**.

- **`--config`** xor **`--config-inline`** (TOML `BinaryDeviceConfig`).
- **`--dry-run`** parses and exits.
- Stops when it sees **`ControlEvent::Shutdown`** on **`control/events`**.

---

## iceoryx2

- **Publish:** `{bus_root}/{channel_type}/frames` (`[u8]` + `CameraFrameHeader`).
- **Subscribe:** `control/events`.

**Preview:** produced by **`rollio-encoder`** on `{bus_root}/{channel_type}/preview`, not here.

---

## Lifecycle

**Launched by:** `rollio` for `driver = "v4l2"`.

**Children:** none.

---

## Built product & dependencies

- **Binary:** `rollio-device-v4l2`.
- **System:** V4L2 device nodes + kernel drivers.
- **APT:** `v4l-utils` optional for manual debugging.

## Configuration

```toml
[[devices]]
name = "webcam"
driver = "v4l2"
id = "/dev/video0"               # from probe — bus path or stable id
bus_root = "webcam"

[[devices.channels]]
channel_type = "color"           # only "color" supported today
kind = "camera"
enabled = true                   # default
preview_enabled = true           # default
profile = { width = 640, height = 480, fps = 30, pixel_format = "mjpeg" }
# native_pixel_format = "MJPG"   # optional V4L fourcc pin
```

Recording/preview encoder blocks: see [`encoder/README.md`](../../encoder/README.md).

## See also

- [`rollio-encoder`](../../encoder/README.md), [`docs/design/legacy/device-as-binaries.md`](../../docs/design/legacy/device-as-binaries.md).

## Timing diagnostics (opt in)

Set `ROLLIO_CAMERA_TIMING_LOG_DIR` before `rollio collect` to write a buffered
CSV for each camera process. The same switch enables the RealSense CSVs.
`ROLLIO_REALSENSE_TIMING_LOG_DIR` is retained as a legacy alias for both drivers;
a present common variable takes precedence, including an empty value to disable.
No timestamp conversion, buffer policy, or publication cadence is intentionally
changed. CSV creation failure aborts camera startup. Runtime write failures report
an error and disable diagnostics while publication continues.

Files are created exclusively with a driver/bus/channel/PID/session suffix.
The CSV header is flushed at creation, rows are buffered (64 KiB) and flushed
roughly once per second of activity, with a final flush on orderly exit. A forced
kill can lose the buffered tail; flush is not fsync.

V4L2 schema (microseconds except raw timeval seconds and flags/counts):

- `v4l2_sequence`, `v4l2_timestamp_sec`, `v4l2_timestamp_usec`, `v4l2_flags`,
  `bytes_used`: unmodified kernel buffer metadata. Sequence gaps indicate gaps in
  delivered buffers, not proof of sensor or USB failure; the counter may wrap/reset.
- `delivery_monotonic_us`, `delivery_system_us`, `clock_read_span_us`,
  `dequeue_wait_us`: host clocks immediately after `stream.next()` returns,
  their sampling bracket and stream-wait duration. This observes userspace
  delivery, not exposure or USB arrival.
- `disposition`: `published`, `empty`, `malformed_size`, or `conversion_error`.
  Rejected buffers still get rows, with mapping/publication fields blank.
- `offset_refreshed`, `offset_before_us`, `offset_after_us`, `anchor_system_us`,
  `anchor_monotonic_us`: actual mapping offset and clock samples used. The
  existing once-per-second refresh remains intact.
- `mapped_unix_us`, `wallclock_fallback`, `published_us`, `published_index`:
  converted time, whether conversion failed and the existing wall-clock fallback
  was used, and successful IPC publication identity. A fallback leaves mapped
  time blank. The driver does not add a monotonicity clamp.
- `dropped_malformed`, `dropped_empty`: cumulative driver rejection counts.
- `processing_end_monotonic_us`, `previous_log_write_us`: processing end before
  this CSV write, and preceding CSV formatting/write/flush cost (first row zero).

Check `v4l2_flags & 0xe000`: `0x2000` declares `CLOCK_MONOTONIC`, while zero
is an unspecified/legacy domain and must not automatically be treated as verified
monotonic time. `v4l2_flags & 0x70000` describes the driver-declared timestamp
source (`0` end-of-frame, `0x10000` start-of-exposure). The current conversion
assumes monotonic timestamps; diagnostics expose flags to verify that assumption
on a new camera, rather than silently changing it. They cannot establish physical
exposure alignment across camera models.

For LRCP IMX586 USB `1c45:6200`, the operator verified YUYV 640×480 at 30 fps
on `/dev/video14`. `config/xrobot-piper-dual.toml` uses that capture node for
`third_person`; prefer its actual `/dev/v4l/by-id/…` symlink once identified,
because numeric device nodes may change after reconnecting. Do not use another
camera's node or a UVC metadata-only node.
