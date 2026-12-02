"""Round-trip the Manifest schema through JSON."""

import json

from rollio_policy_client import Manifest
from rollio_policy_client.manifest import (
    ManifestChannel,
    ManifestObservation,
    ManifestPublishState,
)

SAMPLE_JSON = {
    "device_name": "policy",
    "bus_root": "policy",
    "channels": [
        {
            "channel_type": "left_arm",
            "name": "policy_left",
            "dof": 6,
            "publish_states": [
                {
                    "state_kind": "joint_position",
                    "topic": "policy/left_arm/states/joint_position",
                    "value_len": 6,
                }
            ],
        }
    ],
    "observations": [
        {
            "kind": "camera",
            "device": "front_cam",
            "channel_type": "color",
            "topic": "front_cam/color/recording-packets",
        },
        {
            "kind": "robot_state",
            "device": "left_arm",
            "channel_type": "arm",
            "state_kind": "joint_position",
            "topic": "left_arm/arm/states/joint_position",
            "value_len": 6,
        },
        {
            "kind": "typed_state",
            "name": "door",
            "topic": "station/devices/door/state",
            "payload_type": "vector",
            "fields": ["angle_deg", "lock_position"],
        },
    ],
}


def test_from_json_parses_all_fields():
    manifest = Manifest.from_json(json.dumps(SAMPLE_JSON))
    assert manifest.device_name == "policy"
    assert manifest.bus_root == "policy"
    assert len(manifest.channels) == 1
    ch = manifest.channels[0]
    assert isinstance(ch, ManifestChannel)
    assert ch.channel_type == "left_arm"
    assert ch.dof == 6
    assert len(ch.publish_states) == 1
    assert isinstance(ch.publish_states[0], ManifestPublishState)
    assert ch.publish_states[0].state_kind == "joint_position"
    assert ch.publish_states[0].topic == "policy/left_arm/states/joint_position"
    assert ch.publish_states[0].value_len == 6
    assert manifest.action_targets[0].name == "left_arm/joint_position"
    assert manifest.action_targets[0].channel == "left_arm"
    assert manifest.action_targets[0].state_kind == "joint_position"

    assert len(manifest.observations) == 3
    cam = manifest.observations[0]
    assert isinstance(cam, ManifestObservation)
    assert cam.kind == "camera"
    assert cam.topic == "front_cam/color/recording-packets"

    robot = manifest.observations[1]
    assert robot.kind == "robot_state"
    assert robot.state_kind == "joint_position"
    assert robot.value_len == 6

    typed = manifest.observations[2]
    assert typed.kind == "typed_state"
    assert typed.name == "door"
    assert typed.topic == "station/devices/door/state"
    assert typed.payload_type == "vector"
    assert typed.fields == ("angle_deg", "lock_position")


CARTESIAN_JSON = {
    "device_name": "policy_cmd",
    "bus_root": "policy_cmd",
    "channels": [
        {
            "channel_type": "joint",
            "name": "policy_cmd",
            "dof": 6,
            "publish_states": [
                {
                    "state_kind": "end_effector_pose",
                    "topic": "policy_cmd/joint/states/end_effector_pose",
                    "value_len": 7,
                }
            ],
        }
    ],
    "observations": [
        {
            "kind": "robot_state",
            "device": "airbot_play",
            "channel_type": "arm",
            "state_kind": "end_effector_pose",
            "topic": "airbot_play/arm/states/end_effector_pose",
            "value_len": 7,
        }
    ],
}


def test_cartesian_manifest_action_targets():
    manifest = Manifest.from_json(json.dumps(CARTESIAN_JSON))
    assert len(manifest.channels) == 1
    assert manifest.channels[0].publish_states[0].state_kind == "end_effector_pose"
    assert manifest.channels[0].publish_states[0].value_len == 7

    assert len(manifest.action_targets) == 1
    target = manifest.action_targets[0]
    assert target.name == "joint/end_effector_pose"
    assert target.channel == "joint"
    assert target.state_kind == "end_effector_pose"
    assert target.value_len == 7
    assert target.topic == "policy_cmd/joint/states/end_effector_pose"


def test_sensor_manifest_round_trip():
    payload = {
        "device_name": "policy",
        "bus_root": "policy",
        "channels": [],
        "observations": [
            {
                "kind": "sensor",
                "device": "paxini",
                "channel_type": "tactile_left",
                "sensor_kind": "tactile_point_cloud2",
                "topic": "paxini/tactile_left/samples/tactile_point_cloud2",
            }
        ],
    }

    manifest = Manifest.from_json(json.dumps(payload))

    sensor = manifest.observations[0]
    assert sensor.kind == "sensor"
    assert sensor.device == "paxini"
    assert sensor.channel_type == "tactile_left"
    assert sensor.sensor_kind == "tactile_point_cloud2"
    assert json.loads(manifest.to_json()) == payload


def test_round_trip_preserves_schema():
    manifest = Manifest.from_json(json.dumps(SAMPLE_JSON))
    encoded = manifest.to_json()
    decoded = json.loads(encoded)
    assert decoded == SAMPLE_JSON
