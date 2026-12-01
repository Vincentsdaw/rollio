"""iceoryx2 service helper tests without creating real IPC resources."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rollio_device_nero.ipc import services


class FakeOpenOrCreateError(Exception):
    pass


class FakeBuilder:
    def __init__(self, failures: list[str]) -> None:
        self.failures = failures
        self.open_calls = 0

    def publish_subscribe(self, _payload_type):
        return self

    def max_publishers(self, _value):
        return self

    def max_subscribers(self, _value):
        return self

    def max_nodes(self, _value):
        return self

    def subscriber_max_buffer_size(self, _value):
        return self

    def history_size(self, _value):
        return self

    def open_or_create(self):
        self.open_calls += 1
        if self.failures:
            raise FakeOpenOrCreateError(self.failures.pop(0))
        return "service"


class FakeNode:
    def __init__(self, builder: FakeBuilder) -> None:
        self.builder = builder

    def service_builder(self, _name):
        return self.builder


def fake_iox2():
    return SimpleNamespace(
        ServiceName=SimpleNamespace(new=lambda value: value),
        PublishSubscribeOpenOrCreateError=FakeOpenOrCreateError,
    )


def test_open_or_create_retries_transient_system_in_flux(monkeypatch) -> None:
    builder = FakeBuilder(["SystemInFlux", "SystemInFlux"])
    monkeypatch.setattr(services, "_iox2", fake_iox2)
    monkeypatch.setattr(services.time, "sleep", lambda _seconds: None)

    result = services.open_or_create_pubsub(FakeNode(builder), "nero/arm/state", object)

    assert result == "service"
    assert builder.open_calls == 3


def test_open_or_create_does_not_retry_permanent_error(monkeypatch) -> None:
    builder = FakeBuilder(["IncompatibleTypes"])
    monkeypatch.setattr(services, "_iox2", fake_iox2)
    monkeypatch.setattr(services.time, "sleep", lambda _seconds: None)

    with pytest.raises(FakeOpenOrCreateError, match="IncompatibleTypes"):
        services.open_or_create_pubsub(FakeNode(builder), "nero/arm/state", object)

    assert builder.open_calls == 1


def test_control_event_caps_match_rollio_bus_contract() -> None:
    assert services.CONTROL_EVENTS_MAX_PUBLISHERS == 4
    assert services.CONTROL_EVENTS_MAX_SUBSCRIBERS == 32
    assert services.CONTROL_EVENTS_MAX_NODES == 32


def test_derived_ik_action_uses_actions_topic() -> None:
    assert (
        services.channel_action_service_name("nero", "arm", services.ACTION_JOINT_POSITION_IK)
        == "nero/arm/actions/joint_position_ik"
    )
