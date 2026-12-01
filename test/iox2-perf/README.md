# iox2-perf

Performance benchmark for iceoryx2 same-host (shared memory) vs cross-host (zenoh tunnel) communication.

Simulates a 640x480 MJPEG camera stream at 30fps to measure latency and throughput under realistic data pressure.

## Usage

### Same-host test

Run publisher and subscriber on the same machine:

```bash
# Terminal 1
cargo run --release --bin iox2-perf-publisher -- --duration 15

# Terminal 2
cargo run --release --bin iox2-perf-subscriber -- --duration 15 --warmup 3
```

### Cross-host test (via zenoh tunnel)

Run on two hosts connected via network. Both hosts need `iox2-tunnel-zenoh` on PATH.

```bash
# Host A: start tunnel + publisher
iox2-tunnel-zenoh &
cargo run --release --bin iox2-perf-publisher -- --duration 15

# Host B: start tunnel + subscriber
iox2-tunnel-zenoh &
cargo run --release --bin iox2-perf-subscriber -- --duration 15 --warmup 5
```

For custom zenoh config (e.g. explicit peer endpoints instead of multicast discovery):

```bash
iox2-tunnel-zenoh --zenoh-config ./zenoh-peer.json5
```

## Options

### Publisher

| Flag | Default | Description |
|------|---------|-------------|
| `--fps` | 30 | Target frames per second |
| `--width` | 640 | Frame width (metadata only) |
| `--height` | 480 | Frame height (metadata only) |
| `--payload-size` | 40000 | Payload bytes per frame |
| `--duration` | 10 | Seconds to run (0 = infinite) |
| `--service` | `perf/camera/frames` | iceoryx2 service name |

### Subscriber

| Flag | Default | Description |
|------|---------|-------------|
| `--duration` | 10 | Seconds to measure (after warmup) |
| `--warmup` | 2 | Warmup seconds (stats discarded) |
| `--payload-size` | 40000 | Expected payload size |
| `--service` | `perf/camera/frames` | iceoryx2 service name |
