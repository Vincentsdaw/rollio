"""CLI contract tests that do not open a CAN interface."""

from __future__ import annotations

import json

from rollio_device_nero.cli import main


def test_query_accepts_controller_inline_config_after_json_flag(capsys) -> None:
    inline = """\
name = "nero"
driver = "agx-nero"
id = "can0"
bus_root = "nero"
interface = "can0"
"""

    result = main(["query", "--json", "--config-inline", inline, "can0"])

    assert result == 0
    response = json.loads(capsys.readouterr().out)
    assert response["driver"] == "agx-nero"
    assert response["devices"][0]["id"] == "can0"
    gripper = next(
        channel
        for channel in response["devices"][0]["channels"]
        if channel["channel_type"] == "gripper"
    )
    assert gripper["supported_states"] == ["parallel_position", "parallel_effort"]
    position_limits = next(
        limits for limits in gripper["value_limits"] if limits["state_kind"] == "parallel_position"
    )
    assert position_limits == {
        "state_kind": "parallel_position",
        "min": [0.0],
        "max": [0.1],
    }
    arm = next(
        channel
        for channel in response["devices"][0]["channels"]
        if channel["channel_type"] == "arm"
    )
    assert {"driver": "cmd", "channel_type": "joint"} in arm["direct_joint_compatibility"][
        "can_follow"
    ]
