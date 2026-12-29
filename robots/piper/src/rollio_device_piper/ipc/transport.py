"""State IPC plus explicit motion subscriptions using Rollio/Nero wire layouts."""

from ..config import RuntimeConfig
from .services import STATE_BUFFER, command_topic, create_node, open_service, send, state_topic
from .types import ControlEvent, DeviceChannelMode, JointVector15, ParallelVector2, Pose7


class ReadOnlyIpc:
    def __init__(self, config: RuntimeConfig):
        self.node = None
        self.services = []
        self.publishers = {}
        self.mode_publishers = []
        self.mode_subscribers = []
        self.fault_shutdown = False
        self.control = None
        self.channel_order = []
        self.node = create_node()
        for channel in (config.arm, config.gripper):
            if channel is None:
                continue
            self.channel_order.append(channel.channel_type)
            for state in channel.publish_states:
                payload = {
                    "joint_position": JointVector15,
                    "parallel_position": ParallelVector2,
                    "end_effector_pose": Pose7,
                }[state]
                topic = state_topic(config.bus_root, channel.channel_type, state)
                service = self._open(topic, payload)
                self.publishers[channel.channel_type, state] = service.publisher_builder().create()
            prefix = f"{config.bus_root}/{channel.channel_type}"
            mode = self._open(f"{prefix}/info/mode", DeviceChannelMode, kind="mode")
            self.mode_publishers.append(mode.publisher_builder().create())
            commands = self._open(f"{prefix}/control/mode", DeviceChannelMode, kind="mode")
            self.mode_subscribers.append(commands.subscriber_builder().create())
        service = self._open("control/events", ControlEvent, kind="control")
        self.control = service.subscriber_builder().create()

    def _open(self, topic, payload_type, **kwargs):
        service = open_service(self.node, topic, payload_type, **kwargs)
        self.services.append(service)
        return service

    def publish(self, channel_type: str, timestamp_us: int, values: list[float]):
        payload_type = JointVector15 if channel_type == "arm" else ParallelVector2
        state = "joint_position" if channel_type == "arm" else "parallel_position"
        send(self.publishers[channel_type, state], payload_type.from_values(timestamp_us, values))

    def publish_pose(self, timestamp_us: int, values: list[float]):
        send(self.publishers["arm", "end_effector_pose"], Pose7.from_values(timestamp_us, values))

    def publish_mode(self):
        # Disabled is the only implemented mode. No hardware mode command is sent.
        for publisher in self.mode_publishers:
            send(publisher, DeviceChannelMode(0))

    def shutdown_requested(self) -> bool:
        shutdown = self._poll_shutdown()
        # Drain requests without changing hardware; current mode stays Disabled.
        for subscriber in self.mode_subscribers:
            for _ in range(STATE_BUFFER):
                if subscriber.receive() is None:
                    break
        return shutdown

    def _poll_shutdown(self) -> bool:
        shutdown = False
        for _ in range(STATE_BUFFER):
            sample = self.control.receive()
            if sample is None:
                break
            tag = sample.payload().contents.tag
            if tag == 6:  # ControlEvent::FaultShutdown, followed by regular Shutdown.
                self.fault_shutdown = True
                shutdown = True
            elif tag == 4:
                shutdown = True
        return shutdown

    def close(self):
        self.publishers.clear()
        self.mode_publishers.clear()
        self.mode_subscribers.clear()
        self.control = None
        self.services.clear()
        self.node = None


def drain_latest(subscriber, payload_type):
    """Bounded drain; copy bytes before the loaned receive sample is released."""
    latest = None
    for _ in range(STATE_BUFFER):
        sample = subscriber.receive()
        if sample is None:
            break
        latest = payload_type.from_buffer_copy(sample.payload().contents)
    return latest


class MotionIpc(ReadOnlyIpc):
    """Opt-in motion endpoints. Both channels share the same device node."""

    def __init__(self, config):
        self.command_subscribers = {}
        self.arm_mode = 0
        self.gripper_mode = 0
        try:
            super().__init__(config)
            if config.motion.record_sent_actions:
                for channel, kind, payload in (
                    ("arm", "joint_position_sent", JointVector15),
                    ("gripper", "parallel_position_sent", ParallelVector2),
                ):
                    if channel in self.channel_order:
                        service = self._open(f"{config.bus_root}/{channel}/actions/{kind}", payload)
                        self.publishers[channel, kind] = service.publisher_builder().create()
            if config.motion.record_home_training_actions:
                for channel, kind, payload in (
                    ("arm", "joint_position_target", JointVector15),
                    ("gripper", "parallel_width_and_enable", ParallelVector2),
                ):
                    service = self._open(f"{config.bus_root}/{channel}/actions/{kind}", payload)
                    self.publishers[channel, kind] = service.publisher_builder().create()
            for kind, payload in (("joint_position", JointVector15), ("end_pose", Pose7)):
                service = self._open(command_topic(config.bus_root, kind), payload)
                self.command_subscribers[kind] = service.subscriber_builder().create()
            if config.motion.gripper_effort_nm is not None:
                kind = "parallel_width_and_enable" if config.motion.gripper_width_and_enable else "parallel_position"
                service = self._open(
                    f"{config.bus_root}/gripper/commands/{kind}", ParallelVector2
                )
                self.command_subscribers["parallel_position"] = (
                    service.subscriber_builder().create()
                )
        except BaseException:
            self.close()
            raise

    def poll_mode_change(self, channel="arm"):
        subscriber = self.mode_subscribers[self.channel_order.index(channel)]
        msg = drain_latest(subscriber, DeviceChannelMode)
        return int(msg.value) if msg is not None else None

    def publish_mode(self):
        for name, publisher in zip(self.channel_order, self.mode_publishers, strict=True):
            send(
                publisher, DeviceChannelMode(self.arm_mode if name == "arm" else self.gripper_mode)
            )

    def shutdown_requested(self):
        return self._poll_shutdown()

    def publish_sent_joints(self, timestamp_us, positions):
        send(
            self.publishers["arm", "joint_position_sent"],
            JointVector15.from_values(timestamp_us, positions),
        )

    def publish_sent_width(self, timestamp_us, width):
        send(
            self.publishers["gripper", "parallel_position_sent"],
            ParallelVector2.from_values(timestamp_us, [width]),
        )

    def publish_training_actions(self, timestamp_us, joints, width, gripper_active):
        send(
            self.publishers["arm", "joint_position_target"],
            JointVector15.from_values(timestamp_us, joints),
        )
        self.publish_training_gripper(timestamp_us, width, gripper_active)

    def publish_training_gripper(self, timestamp_us, width, gripper_active):
        send(
            self.publishers["gripper", "parallel_width_and_enable"],
            ParallelVector2.from_values(timestamp_us, [width, float(gripper_active)]),
        )

    def poll_gripper_target(self):
        return drain_latest(self.command_subscribers["parallel_position"], ParallelVector2)

    def poll_targets(self):
        return (
            drain_latest(self.command_subscribers["joint_position"], JointVector15),
            drain_latest(self.command_subscribers["end_pose"], Pose7),
        )

    def close(self):
        self.command_subscribers.clear()
        super().close()
