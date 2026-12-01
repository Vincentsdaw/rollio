"""Observation event and policy input types."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class CameraObservation:
    """One encoded camera packet (H.264 by default).

    Use :meth:`Client.decode_h264` to convert ``payload`` to an RGB ndarray
    (decoders are cached per camera ``name``).
    """

    name: str  # "{src_device}/{channel_type}"
    pixel_format: int  # rollio_types::messages::PixelFormat discriminant
    is_keyframe: bool
    width: int
    height: int
    obs_ts_us: int  # source timestamp (camera-driver clock)
    recv_ts_us: int  # cmd recv (WebSocket) or local poll time (iceoryx2); echoed in actions
    payload: bytes  # encoded access unit (H.264 in Annex-B framing)
    local_recv_ts_us: int = 0  # client wall clock when this transport delivered the sample


@dataclass(frozen=True)
class RobotStateObservation:
    """One robot-state sample (joint vector, parallel vector, or pose)."""

    name: str  # "{src_device}/{channel_type}"
    state_kind: str  # "joint_position", "end_effector_pose", ...
    obs_ts_us: int
    recv_ts_us: int
    values: list
    local_recv_ts_us: int = 0


@dataclass(frozen=True)
class TypedStateObservation:
    """One generic state sample configured by name/topic."""

    name: str
    payload_type: str
    values: list[float]
    fields: tuple[str, ...]
    obs_ts_us: int
    recv_ts_us: int
    local_recv_ts_us: int = 0
    data: dict[str, Any] | None = None


@dataclass(frozen=True)
class SensorObservation:
    """One tensor-valued sensor sample with its original wire contract."""

    name: str
    sensor_kind: str
    dtype: str
    shape: tuple[int, ...]
    sample_index: int
    obs_ts_us: int
    recv_ts_us: int
    payload: bytes
    local_recv_ts_us: int = 0


Observation = CameraObservation | RobotStateObservation | TypedStateObservation | SensorObservation


@dataclass(frozen=True)
class RobotInput:
    """Decoded robot input ready for policy code."""

    name: str
    state_kind: str
    values: list[float]
    obs_ts_us: int
    transport_recv_ts_us: int
    local_recv_ts_us: int
    sdk_recv_ts_us: int

    @property
    def recv_ts_us(self) -> int:
        """Timestamp to echo when publishing an action based on this input."""
        return self.transport_recv_ts_us


@dataclass(frozen=True)
class ImageInput:
    """Decoded camera input ready for policy code."""

    name: str
    pixel_format: int
    encoded_width: int
    encoded_height: int
    is_keyframe: bool
    payload_bytes: int
    rgb_frame: Any | None
    rgb_shape: tuple[int, ...] | None
    obs_ts_us: int
    transport_recv_ts_us: int
    local_recv_ts_us: int
    sdk_recv_ts_us: int
    decode_error: str | None = None

    @property
    def recv_ts_us(self) -> int:
        """Timestamp to echo when publishing an action based on this input."""
        return self.transport_recv_ts_us


@dataclass(frozen=True)
class TypedStateInput:
    """Decoded generic state ready for policy code.

    ``data`` is a dict because field names are supplied by cmd config. If the
    field list is absent or does not match the payload length, ``data`` falls
    back to ``{"values": [...]}``.
    """

    name: str
    payload_type: str
    values: list[float]
    data: dict[str, Any]
    obs_ts_us: int
    transport_recv_ts_us: int
    local_recv_ts_us: int
    sdk_recv_ts_us: int

    @property
    def recv_ts_us(self) -> int:
        """Timestamp to echo when publishing an action based on this input."""
        return self.transport_recv_ts_us


@dataclass(frozen=True)
class SensorInput:
    """Decoded tensor-valued sensor input ready for policy code."""

    name: str
    sensor_kind: str
    dtype: str
    values: Any
    sample_index: int
    obs_ts_us: int
    transport_recv_ts_us: int
    local_recv_ts_us: int
    sdk_recv_ts_us: int

    @property
    def recv_ts_us(self) -> int:
        return self.transport_recv_ts_us


ObservationInput = ImageInput | RobotInput | TypedStateInput | SensorInput


@dataclass(frozen=True)
class ObservationSnapshot:
    """Latest policy inputs aligned to one policy tick."""

    robots: dict[str, RobotInput]
    images: dict[str, ImageInput]
    states: dict[str, TypedStateInput]
    sensors: dict[str, SensorInput]
    tick_ts_us: int
    oldest_obs_ts_us: int | None
    newest_transport_recv_ts_us: int | None
    newest_sdk_recv_ts_us: int | None

    @classmethod
    def from_latest(
        cls,
        robots: dict[str, RobotInput],
        images: dict[str, ImageInput],
        states: dict[str, TypedStateInput] | None = None,
        sensors: dict[str, SensorInput] | None = None,
        *,
        tick_ts_us: int,
    ) -> ObservationSnapshot:
        states = states or {}
        sensors = sensors or {}
        robot_copy = {
            name: RobotInput(
                name=obs.name,
                state_kind=obs.state_kind,
                values=list(obs.values),
                obs_ts_us=obs.obs_ts_us,
                transport_recv_ts_us=obs.transport_recv_ts_us,
                local_recv_ts_us=obs.local_recv_ts_us,
                sdk_recv_ts_us=obs.sdk_recv_ts_us,
            )
            for name, obs in robots.items()
        }
        image_copy = dict(images)
        state_copy = {
            name: TypedStateInput(
                name=obs.name,
                payload_type=obs.payload_type,
                values=list(obs.values),
                data=dict(obs.data),
                obs_ts_us=obs.obs_ts_us,
                transport_recv_ts_us=obs.transport_recv_ts_us,
                local_recv_ts_us=obs.local_recv_ts_us,
                sdk_recv_ts_us=obs.sdk_recv_ts_us,
            )
            for name, obs in states.items()
        }
        sensor_copy = {
            name: SensorInput(
                name=obs.name,
                sensor_kind=obs.sensor_kind,
                dtype=obs.dtype,
                values=obs.values.copy(),
                sample_index=obs.sample_index,
                obs_ts_us=obs.obs_ts_us,
                transport_recv_ts_us=obs.transport_recv_ts_us,
                local_recv_ts_us=obs.local_recv_ts_us,
                sdk_recv_ts_us=obs.sdk_recv_ts_us,
            )
            for name, obs in sensors.items()
        }
        inputs = (
            list(robot_copy.values())
            + list(image_copy.values())
            + list(state_copy.values())
            + list(sensor_copy.values())
        )
        return cls(
            robots=robot_copy,
            images=image_copy,
            states=state_copy,
            sensors=sensor_copy,
            tick_ts_us=tick_ts_us,
            oldest_obs_ts_us=min((obs.obs_ts_us for obs in inputs), default=None),
            newest_transport_recv_ts_us=max(
                (obs.transport_recv_ts_us for obs in inputs),
                default=None,
            ),
            newest_sdk_recv_ts_us=max(
                (obs.sdk_recv_ts_us for obs in inputs),
                default=None,
            ),
        )

    @property
    def has_observations(self) -> bool:
        return bool(self.robots or self.images or self.states or self.sensors)

    @property
    def inputs(self) -> tuple[ObservationInput, ...]:
        return (
            tuple(self.robots.values())
            + tuple(self.images.values())
            + tuple(self.states.values())
            + tuple(self.sensors.values())
        )

    @property
    def recv_ts_us(self) -> int | None:
        """Timestamp to echo when publishing an action based on this snapshot."""
        return self.newest_transport_recv_ts_us
