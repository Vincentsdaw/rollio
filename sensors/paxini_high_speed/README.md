# PaXini high-speed tactile driver

`rollio-device-paxini-high-speed` reads PaXini GEN3 S1610 arrays through one
high-speed communication board (`921600`, 8N1) and publishes every configured
module on its own Rollio sample topic:

```text
<bus_root>/<channel_type>/samples/tactile_point_cloud2
```

The driver uses the vendor V1.0.6 request/response register protocol. At
startup it disables automatic return, reads the connection bitmap
(`0x0010-0x0013`), and verifies that every configured module reports exactly
25 distribution-force points. It then blocks for a 10-second no-load warmup,
sends the vendor hardware calibration command, and requires a successful
response before publishing any samples. Keep every connected tactile surface
unloaded during startup; calibration failure aborts the driver.

Each sample is a fixed `[25, 6]` little-endian `f32` array:

```text
[x, y, z, fx, fy, fz]
```

Coordinates come directly from the vendor S1610 table in the sensor-local
frame, in millimetres. No transform or sensor ID is added. `Fx`/`Fy` are signed
int8 and `Fz` is unsigned uint8, all scaled by `0.1 N`.

## Configuration

See [`config.example.toml`](config.example.toml). `module_id` is the zero-based
module index represented by the high-speed board connection bitmap, not a
Rollio sensor ID. Use `probe`, then `query --config ...`, to preserve the actual
hardware mapping. On the hardware tested during development, the two connected
S1610 modules are `5` and `9`; both report 25 points.

The sample-rate limit is 83.3 Hz, matching the S1610 sensor specification.
Because both modules share one serial port, the process polls due channels
sequentially.

## CLI

```bash
rollio-device-paxini-high-speed probe --json
rollio-device-paxini-high-speed query /dev/ttyACM0 --json \
  --config sensors/paxini_high_speed/config.example.toml
rollio-device-paxini-high-speed validate /dev/ttyACM0 \
  --config sensors/paxini_high_speed/config.example.toml
rollio-device-paxini-high-speed run \
  --config sensors/paxini_high_speed/config.example.toml
```
