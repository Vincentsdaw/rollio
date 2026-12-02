"""High-level policy client API tests."""

from __future__ import annotations

import asyncio
import time

import numpy as np
from rollio_policy_client import (
    CameraObservation,
    Client,
    ImageInput,
    ObservationSnapshot,
    RobotInput,
    RobotStateObservation,
    SensorInput,
    SensorObservation,
    SyncClient,
    TypedStateInput,
    TypedStateObservation,
)
from rollio_policy_client.manifest import Manifest, ManifestChannel, ManifestPublishState
from rollio_policy_client.transports import Transport


class FakeTransport(Transport):
    def __init__(self, observations):
        self.manifest = Manifest(
            device_name="policy",
            bus_root="policy",
            channels=(
                ManifestChannel(
                    channel_type="left_arm",
                    name="left_arm",
                    dof=1,
                    publish_states=(
                        ManifestPublishState(
                            state_kind="joint_position",
                            topic="policy/left_arm/states/joint_position",
                            value_len=1,
                        ),
                    ),
                ),
            ),
            observations=(),
        )
        self._observations = list(observations)
        self.published = []
        self.closed = False

    async def observations(self):
        for obs in self._observations:
            await asyncio.sleep(0)
            yield obs

    async def publish_action(
        self,
        channel: str,
        state_kind: str,
        values: list[float],
        *,
        observation_recv_ts_us: int | None = None,
    ) -> None:
        self.published.append((channel, state_kind, values, observation_recv_ts_us))

    async def close(self) -> None:
        self.closed = True


class FakeFrame:
    shape = (2, 3, 3)


def now_us() -> int:
    return int(time.time() * 1_000_000)


async def first_item(async_iter):
    agen = async_iter
    try:
        return await agen.__anext__()
    finally:
        await agen.aclose()


def test_obs_converts_robot_state_to_robot_input():
    raw = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=123,
        values=[1, 2.5],
    )
    client = Client(FakeTransport([raw]))

    obs = asyncio.run(first_item(client.obs()))

    assert isinstance(obs, RobotInput)
    assert obs.name == "left_arm/arm"
    assert obs.state_kind == "joint_position"
    assert obs.values == [1.0, 2.5]
    assert obs.recv_ts_us == 123
    assert obs.sdk_recv_ts_us >= obs.obs_ts_us


def test_obs_decodes_image_by_default():
    raw = CameraObservation(
        name="front_cam/color",
        pixel_format=1,
        is_keyframe=True,
        width=640,
        height=480,
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=456,
        payload=b"packet",
    )
    client = Client(FakeTransport([raw]))
    client.decode_h264 = (  # type: ignore[method-assign]
        lambda name, packet: [FakeFrame()]
    )

    obs = asyncio.run(first_item(client.obs()))

    assert isinstance(obs, ImageInput)
    assert obs.encoded_width == 640
    assert obs.encoded_height == 480
    assert obs.payload_bytes == len(b"packet")
    assert obs.rgb_shape == FakeFrame.shape
    assert obs.recv_ts_us == 456


def test_obs_can_skip_image_decode():
    raw = CameraObservation(
        name="front_cam/color",
        pixel_format=1,
        is_keyframe=True,
        width=640,
        height=480,
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=456,
        payload=b"packet",
    )
    client = Client(FakeTransport([raw]))
    client.decode_h264 = (  # type: ignore[method-assign]
        lambda name, packet: (_ for _ in ()).throw(AssertionError("decode should not be called"))
    )

    obs = asyncio.run(first_item(client.obs(decode_images=False)))

    assert isinstance(obs, ImageInput)
    assert obs.rgb_frame is None
    assert obs.rgb_shape is None
    assert obs.decode_error is None


def test_snapshot_caches_latest_inputs():
    raw1 = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 2_000,
        recv_ts_us=100,
        values=[1.0],
    )
    raw2 = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=200,
        values=[2.0],
    )
    client = Client(FakeTransport([raw1, raw2]))

    async def get_snapshot():
        agen = client.snapshot(hz=100.0, decode_images=False)
        try:
            return await asyncio.wait_for(agen.__anext__(), timeout=0.5)
        finally:
            await agen.aclose()

    snap = asyncio.run(get_snapshot())

    assert isinstance(snap, ObservationSnapshot)
    assert snap.robots["left_arm/arm/joint_position"].values == [2.0]
    assert snap.recv_ts_us == 200


def test_obs_converts_typed_state_to_dict_input():
    raw = TypedStateObservation(
        name="door",
        payload_type="vector",
        values=[45.5, 0.25],
        fields=("angle_deg", "lock_position"),
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=777,
    )
    client = Client(FakeTransport([raw]))

    obs = asyncio.run(first_item(client.obs()))

    assert isinstance(obs, TypedStateInput)
    assert obs.name == "door"
    assert obs.data == {"angle_deg": 45.5, "lock_position": 0.25}
    assert obs.values == [45.5, 0.25]
    assert obs.recv_ts_us == 777


def test_obs_preserves_nonnumeric_typed_state_data():
    raw = TypedStateObservation(
        name="door_handle_lock",
        payload_type="fixed_string64",
        values=[],
        fields=(),
        data={"value": "lock-7"},
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=778,
    )
    client = Client(FakeTransport([raw]))

    obs = asyncio.run(first_item(client.obs()))

    assert isinstance(obs, TypedStateInput)
    assert obs.name == "door_handle_lock"
    assert obs.payload_type == "fixed_string64"
    assert obs.values == []
    assert obs.data == {"value": "lock-7"}
    assert obs.recv_ts_us == 778


def test_snapshot_caches_latest_typed_states():
    raw = TypedStateObservation(
        name="door",
        payload_type="vector",
        values=[12.0],
        fields=("angle_deg",),
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=555,
    )
    client = Client(FakeTransport([raw]))

    async def get_snapshot():
        agen = client.snapshot(hz=100.0, decode_images=False)
        try:
            return await asyncio.wait_for(agen.__anext__(), timeout=0.5)
        finally:
            await agen.aclose()

    snap = asyncio.run(get_snapshot())

    assert isinstance(snap, ObservationSnapshot)
    assert snap.states["door"].data == {"angle_deg": 12.0}
    assert snap.recv_ts_us == 555


def test_obs_decodes_sensor_payload_without_changing_layout():
    values = np.arange(25 * 6, dtype="<f4").reshape(25, 6)
    raw = SensorObservation(
        name="paxini/tactile_left",
        sensor_kind="tactile_point_cloud2",
        dtype="float32",
        shape=(25, 6),
        sample_index=9,
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=888,
        payload=values.tobytes(),
    )
    client = Client(FakeTransport([raw]))

    obs = asyncio.run(first_item(client.obs()))

    assert isinstance(obs, SensorInput)
    assert obs.sensor_kind == "tactile_point_cloud2"
    assert obs.dtype == "float32"
    assert obs.sample_index == 9
    assert obs.recv_ts_us == 888
    assert obs.values.dtype == np.dtype("<f4")
    np.testing.assert_array_equal(obs.values, values)


def test_sync_get_snapshot_yields_normal_iterator():
    raw = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=321,
        values=[3.0],
    )
    loop = asyncio.new_event_loop()
    sync_client = SyncClient(Client(FakeTransport([raw])), loop)
    snapshots = sync_client.get_snapshot(hz=100.0, timeout=0.01, decode_images=False)
    try:
        snap = next(snapshots)
    finally:
        snapshots.close()
        sync_client.close()

    assert snap.robots["left_arm/arm/joint_position"].values == [3.0]


def test_publish_action_accepts_flat_target():
    transport = FakeTransport([])
    client = Client(transport)
    target = client.action_targets[0]

    asyncio.run(client.publish_action(target, values=[0.5]))

    assert transport.published == [("left_arm", "joint_position", [0.5], None)]


def test_latency_reporting_is_opt_in(capsys):
    raw = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=123,
        values=[1.0],
    )
    default_client = Client(FakeTransport([raw]))

    asyncio.run(first_item(default_client.obs()))

    assert capsys.readouterr().out == ""


def test_latency_reporting_prints_window_stats(capsys):
    raw = RobotStateObservation(
        name="left_arm/arm",
        state_kind="joint_position",
        obs_ts_us=now_us() - 1_000,
        recv_ts_us=123,
        values=[1.0],
    )
    client = Client(
        FakeTransport([raw]),
        report_latency=True,
        latency_report_period_s=60.0,
    )

    client._latency_reporter.next_report_s = 0.0  # type: ignore[union-attr]
    obs = asyncio.run(first_item(client.obs()))
    output = capsys.readouterr().out
    assert "transmission=n=1" in output
    assert "overall=n=0" in output
    assert all(label in output for label in ("min=", "p50=", "p95=", "max="))

    client._latency_reporter.next_report_s = 0.0  # type: ignore[union-attr]
    asyncio.run(client.publish_action(client.action_targets[0], values=[0.0], source=obs))
    output = capsys.readouterr().out
    assert "overall=n=1" in output
    assert all(label in output for label in ("min=", "p50=", "p95=", "max="))
