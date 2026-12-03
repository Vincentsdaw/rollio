# Cameras

In-repo camera drivers live under `cameras/`. Cameras are just *device drivers*
that happen to expose `kind: camera` channels in their `query --json` response;
the framework no longer special-cases them vs robot drivers.

## Layout

- `pseudo/`: synthetic reference camera (`rollio-device-pseudo-camera`) used
  by C++ integration tests.
- `realsense/`: hardware-backed RealSense driver (`rollio-device-realsense`)
  with no-hardware fallback coverage.
- `v4l2/`: Rust V4L2 webcam driver (`rollio-device-v4l2`) that converts native
  frames to `rgb24`/`bgr24`.
- `build/`: generated CMake build directory.

## Add A New Camera Driver

Same convention as any other device driver — see
[`robots/README.md`](../robots/README.md) for the full contract. Briefly:

1. Create a folder under `cameras/<driver_name>/` (or `robots/`, doesn't
   matter to the framework).
2. Expose a binary named `rollio-device-<driver_name>`.
3. Implement the device CLI contract (`probe`, `validate`, `query`, `run`).
4. Publish frames to `{bus_root}/{channel_type}/frames`.
5. Listen for `control/events` and exit cleanly on shutdown.
6. Add `add_subdirectory(<driver_name>)` to `cameras/CMakeLists.txt` if it
   is a C++ driver.

## V4L2 Webcam Driver

The in-repo `v4l2` driver is a Rust binary exposed as `rollio-device-v4l2`.

- Use `driver = "v4l2"` and set `id` to the Linux device node, for example `/dev/video0`.
- The driver supports a single `color` channel.
- Configure `pixel_format` to match native `yuyv` / `mjpeg` for passthrough, or use `rgb24` / `bgr24` with a supported cheap RGB/GREY conversion. The encoder handles JPEG decoding and YUYV conversion.
- RealSense V4L2 nodes are intentionally rejected so users do not accidentally bypass the dedicated `realsense` driver.

## Controller Resolution

`rollio collect` resolves camera drivers exactly the same way it resolves any
other device driver. Looks for `rollio-device-<driver>`:

1. In the workspace `target/debug/`
2. In the controller's own directory or `cameras/build/<driver>/`
3. Anywhere on `$PATH`

External camera drivers can be added without changing the controller as long
as they follow the unified `rollio-device-*` naming convention and the
iceoryx2 bus contract.

## Configuration

Camera devices use the same `[[devices]]` / `[[devices.channels]]` shape as
robots. Example (V4L2 — see [`v4l2/README.md`](v4l2/README.md)):

```toml
[[devices]]
name = "webcam"
driver = "v4l2"
id = "/dev/video0"
bus_root = "webcam"

[[devices.channels]]
channel_type = "color"
kind = "camera"
enabled = true                   # default
preview_enabled = true           # default
profile = { width = 640, height = 480, fps = 30, pixel_format = "mjpeg" }
```

RealSense: `driver = "realsense"`, `id = "<serial>"`, channels `color` /
`depth` / `infrared`. Pseudo: `driver = "pseudo"` — see
[`robots/pseudo/README.md`](../robots/pseudo/README.md).

Per-channel encoder settings: [`encoder/README.md`](../encoder/README.md).

## RealSense timing diagnostics

Set `ROLLIO_CAMERA_TIMING_LOG_DIR` to a disk directory before launching
`rollio collect` (or the camera driver directly). Child drivers inherit it.
Unset or empty disables CSV logging (legacy `ROLLIO_REALSENSE_TIMING_LOG_DIR` is used only when the common variable is unset). The common switch also enables V4L2 logging; see its README for that schema. RealSense now uses a stable device-to-steady-clock mapping with a fixed UNIX-epoch
bridge; it no longer replaces the offset every 5 seconds. CSV logging is optional
and does not change the estimator or its input clock samples.

The first enabled channel calibrates the shared device clock for at least 1 second
and 8 accepted samples before frames are published. The lowest decile of a rolling
5-second delivery window supplies the target offset. Clock reads spanning >1 ms
and, after calibration, delivery offsets >20 ms above the current target are
excluded from calibration (the image itself is still published). A ~1-second
low-pass response gradually moves toward that target, with correction bounded by
5% of elapsed device time and at most 5 ms per update after long gaps. Normal
crystal drift is tracked continuously; startup queue changes can temporarily leave
a larger residual, reported in the device log and CSV at >20 ms. Wait for that
residual to settle before recording. “Mapping ready” only means initial
calibration finished, not that exposure alignment has been proven.

The UNIX bridge is fixed for a driver session so wall-clock corrections cannot
silently jump camera PTS. A well-sampled wall/steady offset change >10 ms raises an
error because other streams still use UNIX time; restart capture after correcting
the host clock. A regressing mapped timestamp also raises an error instead of
manufacturing `previous + 1 us`. Without raw metadata, only the SDK hardware-clock
domain is accepted; global/system SDK timestamps are rejected rather than mapped
a second time. Fixed transport delay and inter-camera exposure synchronization
cannot be measured from delivery-time fitting alone.

```bash
cd /home/www/Rollio
source config/local/rollio-runtime-env.sh
camera_test_dir="$PWD/rollio-logs/camera-timing-$(date +%Y%m%d-%H%M%S)-$$"
ROLLIO_CAMERA_TIMING_LOG_DIR="$camera_test_dir/timing" \
ROLLIO_LOG_DIR="$camera_test_dir/runtime" \
rollio collect --config config/local/xrobot-piper-dual.toml
```

Each serial/bus/channel gets an exclusively created CSV with PID and a random
suffix; previous logs are never truncated. The driver reports `timing CSV enabled:`
and the path on stderr (normally in the controller's device log).
The directory is created automatically. Startup fails clearly if an explicitly
requested log cannot be opened. Runtime write failure emits an error and disables
that CSV without stopping publication. Files use a 64 KiB buffer, flush about
once per second while frames arrive, and close on normal shutdown. Forced process
termination can lose the buffered tail; flush is not an fsync durability guarantee.

CSV fields use microseconds unless stated otherwise:

| Fields | Meaning |
| --- | --- |
| `sdk_frame_number`, `sdk_timestamp_us`, `timestamp_domain` | SDK frame identity and timestamp; domain is SDK enum 0=hardware, 1=system, 2=global. This domain describes the SDK timestamp, not the raw metadata counter. |
| `timestamp_source`, `raw_device_us`, `device_us`, `device_delta_us` | Metadata counter or SDK fallback, unwrapped accepted time and delta from prior accepted time. Metadata drop rows leave unwrapped time/delta blank; first accepted delta is blank. Fallback deltas can be negative. |
| `disposition` | `published`, `clock_warmup`, `clock_error`, `unsupported_clock_domain`, `duplicate`, or `out_of_order`. Each selected SDK frame gets a row, including frames dropped before mapping. |
| `delivery_monotonic_us`, `delivery_system_us`, `clock_read_span_us` | Host clocks sampled immediately after `wait_for_frames` returns. Sampling bracket reports uncertainty. These are SDK frameset delivery times, not exposure or USB arrival times; channels in a frameset share them. |
| `wait_for_frames_us` | Time spent waiting for that frameset. A timeout is still reported by the existing device stderr log, not a fake frame row. |
| `clock_initialized`, `offset_refreshed`, `offset_before_us`, `offset_after_us` | Whether the epoch bridge initialized / estimator processed a new reference frame, and the exact device-to-UNIX offsets. `offset_refreshed` now marks a gradual update, not a periodic hard re-anchor. Initial offset-before is zero; the first ready offset is selected before publication. Channels of one device share the fit. |
| `anchor_system_us`, `anchor_device_us` | Low-decile sample selected by the window: its steady time converted through the fixed epoch bridge, and device timestamp. These describe the target; the applied offset approaches it gradually. Zero before enough samples are available. |
| `mapped_unix_us`, `published_us`, `previous_published_us`, `published_index` | Mapped time and local IPC frame index. Published time equals mapped time; no +1 us clamp. Warmup has estimator fields but no mapped/published time. Frames rejected before mapping leave mapping fields blank; previous published time is zero before the first publication. |
| `duplicate_drops`, `out_of_order_drops`, `wraps`, `clamps`, `clamp_adjustment_us` | Cumulative counts; `clamps` and `clamp_adjustment_us` remain for schema compatibility and are zero with the new mapper. |
| `mapping_ready`, `mapping_method` | Initial calibration complete; algorithm identifier `steady_window_slew_v1`. |
| `candidate_offset_us`, `target_offset_us`, `correction_us` | Current delivery-derived device-to-UNIX offset, window target, and actually applied offset change. Initialization/warmup changes precede publication. |
| `mapping_residual_us`, `delivery_excess_us` | Target minus applied offset; current delivery candidate minus target. These are estimator diagnostics, not measured exposure error. |
| `clock_sample_rejected`, `system_step_us`, `window_samples` | Excluded calibration sample, current wall/steady offset minus the initial bridge, and number of samples in the window. |
| `processing_end_monotonic_us`, `previous_log_write_us` | End of processing/publication, before this row's write; preceding row's formatting/write/flush duration, first row zero. Helps identify observer overhead. |

For a useful baseline, keep the same cameras, USB connections and 640×480@30
profiles. Start with 30 seconds of preview and 60 seconds of recording; note preview/recording start and stop times,
and keep the CSVs, runtime logs, config and resulting episode together. No driver
hardware test is performed by the diagnostic unit test. Use the existing
`./build.py test --lang cpp --no-coracam --jobs 4` entry for build and CTest.
Setting `ROLLIO_REALSENSE_TIMING_REPLAY` to an existing RealSense CSV also replays
that capture through the production mapper in the existing timing test target;
no separate test script is needed. This checks timestamp behavior, not fresh
camera acquisition or physical synchronization.

Interpretation: compare device and published intervals around `offset_refreshed`;
compare changes in `delivery_system_us - delivery_monotonic_us` with the clock
sampling span to investigate host clock adjustments. Normal device cadence with
irregular delivery suggests buffering/scheduling, while SDK frame-number gaps
plus device-time gaps suggest missing frames somewhere upstream of delivery.
The latter alone does not identify sensor failure or USB failure. Inspect processing
and log-write durations before attributing delays to the camera.
