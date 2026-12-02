"""Topic names and service capacities matching rollio-bus/src/lib.rs."""

import time

STATE_BUFFER = 1024
STATE_MAX_PUBLISHERS = 16
STATE_MAX_SUBSCRIBERS = 16
STATE_MAX_NODES = 16


def state_topic(bus_root: str, channel_type: str, state_kind: str) -> str:
    return f"{bus_root}/{channel_type}/states/{state_kind}"


def command_topic(bus_root: str, command_kind: str) -> str:
    return f"{bus_root}/arm/commands/{command_kind}"


def create_node():
    try:
        import iceoryx2 as iox
    except ImportError as exc:
        raise RuntimeError(
            "iceoryx2==0.9.1 is required for run; install the PiPER package"
        ) from exc
    return (
        iox.NodeBuilder.new()
        .signal_handling_mode(iox.SignalHandlingMode.Disabled)
        .create(iox.ServiceType.Ipc)
    )


def open_service(node, topic, payload_type, *, kind="state"):
    import iceoryx2 as iox

    builder = node.service_builder(iox.ServiceName.new(topic)).publish_subscribe(payload_type)
    if kind == "state":
        builder = (
            builder.max_publishers(STATE_MAX_PUBLISHERS)
            .max_subscribers(STATE_MAX_SUBSCRIBERS)
            .max_nodes(STATE_MAX_NODES)
            .subscriber_max_buffer_size(STATE_BUFFER)
            .history_size(STATE_BUFFER)
        )
    elif kind == "control":
        builder = builder.max_publishers(4).max_subscribers(32).max_nodes(32)
    elif kind == "mode":
        builder = builder.max_publishers(16).max_subscribers(16).max_nodes(16)
    else:
        raise ValueError(f"unknown service kind: {kind}")
    for attempt in range(101):
        try:
            return builder.open_or_create()
        except iox.PublishSubscribeOpenOrCreateError as exc:
            if str(exc) != "SystemInFlux" or attempt == 100:
                raise RuntimeError(f"cannot open IPC service {topic!r}: {exc}") from exc
            time.sleep(0.01)
    raise AssertionError("unreachable")


def send(publisher, payload):
    sample = publisher.loan_uninit()
    sample = sample.write_payload(payload)
    # This is delivery to subscriber queues, not application/firmware ACK.
    return sample.send()
