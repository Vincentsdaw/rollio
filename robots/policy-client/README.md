# rollio-policy-client

Algorithm-side client for `rollio-device-cmd` (WebSocket transport) and
`rollio-device-cmd-native` (iceoryx2 transport).

The two transports share a single API: connect with the transport name,
receive a `Manifest`, iterate observations, publish actions. The
manifest's JSON schema is byte-identical across transports.

For always-on online inference, configure camera observations with
`stream = "preview"`; the backward-compatible default, `recording`, only emits
while an episode is recording. When preview frames are model inputs, set each
camera's `preview_config` resolution and FPS to the policy contract.

## Install

```bash
# Build the iceoryx2 wheel from the vendored submodule.
make python-iceoryx2-wheel

# Build this wheel.
make python-policy-client-wheel

# Install both into your algorithm's venv.
uv pip install dist/iceoryx2-*.whl dist/rollio_policy_client-*.whl

# Pure WebSocket use doesn't need the iceoryx2 wheel.
uv pip install dist/rollio_policy_client-*.whl
```

## Use

```python
from rollio_policy_client import Client, ImageInput, RobotInput, SensorInput

# WebSocket
client = await Client.connect(transport="websocket", url="ws://host:9100")

# iceoryx2
client = await Client.connect(transport="iceoryx2", bus_root="policy")

manifest = client.manifest  # channels + observation topics

# On WebSocket connect the cmd driver sends the manifest as the first text
# frame ("hello"). Each channel lists `channel_type`, `name`, `dof`, and
# `publish_states[]`; the `state_kind` on each publish state encodes the
# inference space (`joint_position` = joint, `end_effector_pose` = cartesian,
# 7 values: x, y, z, qx, qy, qz, qw with w-last quaternion). Use
# `client.action_targets` to discover what to publish.

async for obs in client.obs():
    if isinstance(obs, ImageInput):
        rgb = obs.rgb_frame
    elif isinstance(obs, RobotInput):
        joints = obs.values
    elif isinstance(obs, SensorInput):
        tensor = obs.values
    for target in client.action_targets:
        await client.publish_action(
            target,
            values=[0.0] * target.value_len,
            source=obs,
            observation_recv_ts_us=obs.recv_ts_us,
        )
```

For aligned inference snapshots:

```python
async for snapshot in client.snapshot(hz=4.0):
    left_arm = snapshot.robots["left_arm/arm/joint_position"]
    image = snapshot.images["front_cam/color"]
    tactile = snapshot.sensors["paxini/tactile_left"].values
```

For users who do not want to manage `asyncio`:

```python
client = Client.connect_sync(transport="iceoryx2", bus_root="policy")
for snapshot in client.get_snapshot(hz=4.0, timeout=0.01):
    ...
```

Latency reporting is an SDK option and is disabled by default:

```python
client = await Client.connect(
    transport="iceoryx2",
    bus_root="policy",
    report_latency=True,
    latency_report_period_s=2.0,
)
```

When enabled, the SDK prints transmission latency and overall latency window
stats (`min`, `max`, `p50`, `p95`) every report period. Transmission latency is
measured from observation creation to SDK receive. Overall latency is measured
from the source observation timestamp to `publish_action`; for snapshots this
uses the oldest included observation. Pass `source=obs` or `source=snapshot`
when publishing actions to include it.

## Examples

`examples/policy_client_obs.py`, `examples/policy_client_snapshot.py`,
`examples/policy_client_get_snapshot.py`, and `examples/perf_client.py` are
uv-runnable. The first three implement the same toy policy through the three
client interfaces. See their `--help` for full options.

## Notes

* Camera observations use the configured `stream`: `recording` (the default)
  reads `{bus_root}/{channel}/recording-packets` and is gated by episode
  recording; `preview` reads `{bus_root}/{channel}/preview-packets` continuously
  and does not depend on an active episode. Robot observations use normal state
  topics.
* Sensor observations preserve `sensor_kind`, dtype, shape, sample index,
  timestamp, and payload across both transports. `Client.obs()` decodes the
  payload into a little-endian NumPy tensor; snapshots expose it through
  `snapshot.sensors`.
* H.264 camera frames are decoded by PyAV by default in `Client.obs()`,
  `Client.snapshot()`, and `SyncClient.get_snapshot()`. Pass
  `decode_images=False` to keep only encoded frame metadata.
* `rollio_policy_client.types` contains `ctypes.Structure` mirrors of the
  `rollio-types` Rust message structs used over iceoryx2.
* Cartesian actions use `state_kind="end_effector_pose"` with seven values
  `[x, y, z, qx, qy, qz, qw]` (w-last quaternion). Joint actions use
  `state_kind="joint_position"` with one value per DoF. See
  `config/cmd-cora-airbot-g2t-cartesian.toml` for a cartesian collect config.
