# Supported platforms and capabilities

Current compatibility matrix for Rollio builds, hardware, encoders, dataset
formats, and storage. This document is updated as support expands; the project's
goal is a **generic** pipeline — new drivers, codecs, formats, and backends
plug in without changing the core orchestration model (see [frameworks.md](frameworks.md)).

## Platforms

| Target | OS | Role |
| --- | --- | --- |
| **linux/amd64** | **Ubuntu 24.04** | Native build host, CI/devcontainer, amd64 `.deb` runtime |
| **linux/arm64** | **Ubuntu 22.04** (jammy) | Cross-build runtime target (Horizon X5); links against an external jammy/X5 sysroot |

CI and the devcontainer run on amd64/Ubuntu 24.04. The arm64 `.deb` is produced
by cross-compiling on amd64 and is intended to install on Ubuntu 22.04 arm64
devices. Build details: [develop.md](develop.md).

**Not supported yet:** `aarch64-unknown-linux-musl`, static-ffmpeg on arm64,
bit-for-bit reproducible builds.

## Devices

In-tree drivers (each is a `rollio-device-*` executable):

| Driver | Hardware / use |
| --- | --- |
| `pseudo` | Simulated cameras and arms (CI, demos; opt-in via `--sim-pseudo`) |
| `v4l2` | Linux V4L2 webcams (`/dev/video*`) |
| `realsense` | Intel RealSense depth cameras |
| `airbot-play` | AIRBOT Play 6-DoF arms (SocketCAN) |
| `nero` | AgiBot Nero arms (Python wheel) |
| `camera-cora`, `imu-cora`, `tactile-cora`, `gripper-cora`, `button-cora`, `metadata-cora` | Cora SDK bridges (**`rollio-cora` package**) |

Third-party drivers installed on `$PATH` as `rollio-device-*` are discovered
automatically. Device executable contract: [device-as-binaries.md](device-as-binaries.md).

## Codecs

Recording and preview encoders (`rollio-encoder`):

| Codec | Typical use |
| --- | --- |
| **H.264** | Color video (default); NVENC / VAAPI / CPU via `backend = auto` |
| **H.265** | Color video, smaller files |
| **AV1** | Color video |
| **MJPEG** | Low-CPU recording or camera-native MJPEG passthrough |
| **RVL** | Lossless depth frames |

Camera **pixel formats** (rgb24, bgr24, yuyv, mjpeg, h264-annex-b, depth16, …)
are negotiated per channel. Reference:
[`config/config.example.toml`](../config/config.example.toml).

## Dataset formats

| `[episode] format` | Assembler | Output |
| --- | --- | --- |
| `lerobot-v2.1` | `rollio-episode-lerobot` | LeRobot v2.1 tree (`data/`, `videos/`, `meta/`) |
| `lerobot-v3.0` | `rollio-episode-lerobot` | LeRobot v3 sharded layout |
| `mcap` | `rollio-episode-mcap` | Single MCAP file per episode |

Episode lifecycle: [episode.md](episode.md).

## Storage backends

| `[storage] backend` | Status | Notes |
| --- | --- | --- |
| `local` | **Supported** | Filesystem path (`output_path`) |
| `dataloop` | **Supported** | Cloud upload via `rollio-storage-dataloop`; optional spill queue |
| `http` | Reserved | Parsed in config; not implemented yet |
