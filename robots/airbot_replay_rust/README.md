# rollio-device-airbot-replay

Read-only Rollio driver for the **AIRBOT Replay** encoder appliance. It scans
live SocketCAN interfaces, identifies Replay hardware by its full `PB...`
product serial, and publishes one coherent encoder snapshot per poll cycle.

The device exposes two independently switchable robot channels:

- `arm`: encoders 1–6 as `joint_position` plus AIRBOT Play E2 forward
  kinematics as `end_effector_pose`
- `e2`: encoder 7 as `parallel_position`, using
  `parallel_position_m = -encoder_7_rad * 0.027`

Both channels are read-only and support `free-drive`, `identifying`, and
`disabled`. Identifying preserves its logical mode for setup feedback while
using the same encoder polling and state publication behavior as free-drive.
When both channels are enabled they must use the same `control_frequency_hz`;
the default is 250 Hz. A missing complete active snapshot for 500 ms terminates
the process so the controller can stop teleoperation and require startup
realignment.

## CLI

```bash
rollio-device-airbot-replay probe --json
rollio-device-airbot-replay validate PB11C02532000180 --channel-type arm --channel-type e2
rollio-device-airbot-replay query PB11C02532000180 --json
rollio-device-airbot-replay run --config replay-device.toml
```

The configured `id` is always the full `PB...` product serial. Do not persist
a CAN interface: the driver resolves the unique live interface from the
serial each time it starts.

## Teleoperation examples

Complete project examples live under [`config/`](../../config/):

- [`airbot-replay-to-play.toml`](../../config/airbot-replay-to-play.toml):
  six-joint identity mapping to AIRBOT Play, with continuous Ruckig smoothing
  disabled after safe startup alignment
- [`airbot-replay-to-nero.toml`](../../config/airbot-replay-to-nero.toml):
  Replay `end_effector_pose` to Nero `end_pose`, with continuous Cartesian
  smoothing enabled
- [`airbot-replay-e2-to-nero-gripper.toml`](../../config/airbot-replay-e2-to-nero-gripper.toml):
  Replay E2 `parallel_position` to a Nero gripper with scale `[1.0]`

An AIRBOT G2 follower uses the same parallel pairing. Replace the Nero device
with an `airbot-play` device exposing `channel_type = "g2"`, then set the
pairing follower to that `g2` channel.

## Build and test

```bash
./build.py build --lang rust
./build.py test --lang rust
./build.py lint --lang rust
```

The low-level Replay CAN protocol, discovery, coherent poller, shared AIRBOT
joint limits, and E2 model integration live in
[`third_party/airbot-play-rust/`](../../third_party/airbot-play-rust/).
