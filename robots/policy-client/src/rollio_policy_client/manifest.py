"""Manifest schema mirrors of ``rollio_device_cmd_core::manifest`` (Rust).

The cmd driver emits this JSON as the WebSocket "hello" frame; the
cmd-native daemon publishes the same JSON once on
``{bus_root}/manifest``. The two transports parse the same payload here.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True)
class ManifestPublishState:
    state_kind: str
    topic: str
    value_len: int

    @classmethod
    def from_json(cls, raw: dict[str, Any]) -> ManifestPublishState:
        return cls(
            state_kind=str(raw["state_kind"]),
            topic=str(raw["topic"]),
            value_len=int(raw["value_len"]),
        )


@dataclass(frozen=True)
class ManifestActionTarget:
    name: str
    channel: str
    state_kind: str
    topic: str
    value_len: int


@dataclass(frozen=True)
class ManifestChannel:
    channel_type: str
    name: str
    dof: int
    publish_states: tuple

    @classmethod
    def from_json(cls, raw: dict[str, Any]) -> ManifestChannel:
        return cls(
            channel_type=str(raw["channel_type"]),
            name=str(raw["name"]),
            dof=int(raw["dof"]),
            publish_states=tuple(
                ManifestPublishState.from_json(s) for s in raw.get("publish_states", [])
            ),
        )


@dataclass(frozen=True)
class ManifestObservation:
    """Tagged union of camera, robot, sensor, and generic state sources."""

    kind: str  # "camera", "robot_state", "sensor", or "typed_state"
    topic: str
    device: str = ""
    channel_type: str = ""
    name: str | None = None
    payload_type: str | None = None
    fields: tuple[str, ...] = ()
    state_kind: str | None = None
    sensor_kind: str | None = None
    value_len: int | None = None

    @classmethod
    def from_json(cls, raw: dict[str, Any]) -> ManifestObservation:
        kind = str(raw["kind"])
        if kind == "camera":
            return cls(
                kind="camera",
                device=str(raw["device"]),
                channel_type=str(raw["channel_type"]),
                topic=str(raw["topic"]),
            )
        if kind == "robot_state":
            return cls(
                kind="robot_state",
                device=str(raw["device"]),
                channel_type=str(raw["channel_type"]),
                topic=str(raw["topic"]),
                state_kind=str(raw["state_kind"]),
                value_len=int(raw["value_len"]),
            )
        if kind == "sensor":
            return cls(
                kind="sensor",
                device=str(raw["device"]),
                channel_type=str(raw["channel_type"]),
                topic=str(raw["topic"]),
                sensor_kind=str(raw["sensor_kind"]),
            )
        if kind == "typed_state":
            return cls(
                kind="typed_state",
                name=str(raw["name"]),
                topic=str(raw["topic"]),
                payload_type=str(raw["payload_type"]),
                fields=tuple(str(field) for field in raw.get("fields", [])),
            )
        raise ValueError(f"unknown manifest observation kind: {kind!r}")


@dataclass(frozen=True)
class Manifest:
    device_name: str
    bus_root: str
    channels: tuple
    observations: tuple

    @property
    def action_targets(self) -> tuple[ManifestActionTarget, ...]:
        return tuple(
            ManifestActionTarget(
                name=f"{channel.channel_type}/{state.state_kind}",
                channel=channel.channel_type,
                state_kind=state.state_kind,
                topic=state.topic,
                value_len=state.value_len,
            )
            for channel in self.channels
            for state in channel.publish_states
        )

    @classmethod
    def from_json(cls, payload):
        if isinstance(payload, (bytes, bytearray)):
            payload = bytes(payload).decode("utf-8")
        raw = json.loads(payload)
        return cls(
            device_name=str(raw["device_name"]),
            bus_root=str(raw["bus_root"]),
            channels=tuple(ManifestChannel.from_json(c) for c in raw.get("channels", [])),
            observations=tuple(
                ManifestObservation.from_json(o) for o in raw.get("observations", [])
            ),
        )

    def to_json(self) -> str:
        return json.dumps(
            {
                "device_name": self.device_name,
                "bus_root": self.bus_root,
                "channels": [
                    {
                        "channel_type": c.channel_type,
                        "name": c.name,
                        "dof": c.dof,
                        "publish_states": [
                            {
                                "state_kind": s.state_kind,
                                "topic": s.topic,
                                "value_len": s.value_len,
                            }
                            for s in c.publish_states
                        ],
                    }
                    for c in self.channels
                ],
                "observations": [_observation_to_json(o) for o in self.observations],
            }
        )


def _observation_to_json(o: ManifestObservation) -> dict:
    if o.kind == "camera":
        return {
            "kind": "camera",
            "device": o.device,
            "channel_type": o.channel_type,
            "topic": o.topic,
        }
    if o.kind == "robot_state":
        return {
            "kind": "robot_state",
            "device": o.device,
            "channel_type": o.channel_type,
            "state_kind": o.state_kind,
            "topic": o.topic,
            "value_len": o.value_len,
        }
    if o.kind == "sensor":
        return {
            "kind": "sensor",
            "device": o.device,
            "channel_type": o.channel_type,
            "sensor_kind": o.sensor_kind,
            "topic": o.topic,
        }
    if o.kind == "typed_state":
        return {
            "kind": "typed_state",
            "name": o.name,
            "topic": o.topic,
            "payload_type": o.payload_type,
            "fields": list(o.fields),
        }
    raise ValueError(f"unknown manifest observation kind: {o.kind!r}")
