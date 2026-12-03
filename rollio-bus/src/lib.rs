pub mod clock;
pub mod cora_discovery;

pub use clock::DeviceClockOffset;

pub const CONTROL_EVENTS_SERVICE: &str = "control/events";
pub const EPISODE_COMMAND_SERVICE: &str = "control/episode-command";
/// Capacity caps for the `control/episode-command` pub/sub service. MUST match
/// `controller/src/collect.rs`'s `open_or_create()` settings (4/8/8) — iceoryx2
/// rejects mismatched caps as IncompatibleAttributes, silently splitting the
/// service so commands never reach the controller.
pub const EPISODE_COMMAND_MAX_PUBLISHERS: usize = 4;
pub const EPISODE_COMMAND_MAX_SUBSCRIBERS: usize = 8;
pub const EPISODE_COMMAND_MAX_NODES: usize = 8;
pub const EPISODE_STATUS_SERVICE: &str = "control/episode-status";
/// Capacity caps for the `control/episode-status` pub/sub service. The
/// controller (typical publisher) always wins the race to create this service
/// in `ControllerIpc::new()` with these values; every other opener
/// (control-server, episode-cli, bus-tap, cora-bridge) must request caps that
/// the created service satisfies, or iceoryx2 rejects the `open_or_create`.
pub const EPISODE_STATUS_MAX_PUBLISHERS: usize = 4;
pub const EPISODE_STATUS_MAX_SUBSCRIBERS: usize = 8;
pub const EPISODE_STATUS_MAX_NODES: usize = 8;
pub const EPISODE_EXTRA_PARAMS_SERVICE: &str = "control/episode-extra-params";
pub const SETUP_COMMAND_SERVICE: &str = "setup/command";
/// Read-only control-group mode/permit snapshots (5 Hz).
pub const TELEOP_STATUS_SERVICE: &str = "teleop/status";

pub const SETUP_STATE_SERVICE: &str = "setup/state";
pub const EPISODE_READY_SERVICE: &str = "assembler/episode-ready";
pub const EPISODE_STORED_SERVICE: &str = "storage/episode-stored";
pub const DATALOOP_CONFIG_SERVICE: &str = "storage/dataloop/config";
pub const EPISODE_DROPPED_SERVICE: &str = "assembler/episode-dropped";
pub const EPISODE_EXTRA_PARAMS_PREPARE_SERVICE: &str = "assembler/episode-extra-params-prepare";
pub const BACKPRESSURE_SERVICE: &str = "encoder/backpressure";

/// Latched pub/sub bus carrying the recording-time metadata snapshot
/// (`camera_info` + `tf_static`) from `metadata-cora` to the episode
/// assembler. Opened with `history_size(1)` so a late-joining assembler still
/// receives the current snapshot. See [`RecordingMetadata`](rollio_types).
pub const RECORDING_METADATA_SERVICE: &str = "assembler/recording-metadata";
pub const RECORDING_METADATA_MAX_PUBLISHERS: usize = 4;
pub const RECORDING_METADATA_MAX_SUBSCRIBERS: usize = 8;
pub const RECORDING_METADATA_MAX_NODES: usize = 16;

/// Default ring buffer depth for every state and command publish_subscribe
/// service.
///
/// Robot drivers publish states / commands at their `control_frequency_hz`
/// (250 Hz on AIRBOT and Nero by default — one sample every 4 ms). The
/// iceoryx2 default `subscriber_max_buffer_size` is `2`, which gives the
/// consumer just ~8 ms of headroom before silent overwrites — far less
/// than the worst-case work that consumers (notably `rollio-episode-lerobot`
/// during `stage_episode`) can take. With a 1024-slot ring the consumer
/// can be unresponsive for ~4 s at 250 Hz before any sample is lost.
///
/// Both the producer side (`robots/*`) and the consumer side
/// (`rollio-episode-lerobot`, `teleop-router`, `visualizer`) must request at
/// least this depth — `open_or_create` rejects mismatches.
pub const STATE_BUFFER: usize = 1024;

/// Default `max_publishers` cap for state / command services.
///
/// Each state/command topic typically has one publisher (the device driver
/// owning the channel) and a small number of subscribers. Lifting the
/// default of 2 to 16 keeps the topology composable for multi-device
/// setups (e.g. teleop-router fanning multiple followers off one leader)
/// without any practical memory cost.
pub const STATE_MAX_PUBLISHERS: usize = 16;

/// Default `max_subscribers` cap for state / command services.
pub const STATE_MAX_SUBSCRIBERS: usize = 16;

/// Default `max_nodes` cap for state / command services.
pub const STATE_MAX_NODES: usize = 16;

/// `max_publishers` cap for the global `CONTROL_EVENTS_SERVICE` fan-out bus.
///
/// `CONTROL_EVENTS_SERVICE` is opened with `open_or_create()` by every rollio
/// process (controller, visualizer, assemblers, storage, encoders, every
/// device/sensor bridge). iceoryx2 rejects `open_or_create` calls whose
/// attributes do not match the existing service, so every caller must agree
/// on these three caps. The controller is the typical publisher; everything
/// else subscribes. Values match the historical hard-coded controller config.
pub const CONTROL_EVENTS_MAX_PUBLISHERS: usize = 4;

/// `max_subscribers` cap for the global `CONTROL_EVENTS_SERVICE` fan-out bus.
pub const CONTROL_EVENTS_MAX_SUBSCRIBERS: usize = 32;

/// `max_nodes` cap for the global `CONTROL_EVENTS_SERVICE` fan-out bus.
pub const CONTROL_EVENTS_MAX_NODES: usize = 32;

/// `max_publishers` cap for `BACKPRESSURE_SERVICE`. Opened by encoder
/// (per-camera, one publisher each), assembler, controller, and
/// control-server. Like `CONTROL_EVENTS_*` every opener must agree on
/// attributes or `open_or_create` returns `ServiceInCorruptedState`.
pub const BACKPRESSURE_MAX_PUBLISHERS: usize = 16;

/// `max_subscribers` cap for `BACKPRESSURE_SERVICE`.
pub const BACKPRESSURE_MAX_SUBSCRIBERS: usize = 8;

/// `max_nodes` cap for `BACKPRESSURE_SERVICE`.
pub const BACKPRESSURE_MAX_NODES: usize = 16;

/// `max_publishers` cap for the episode-lifecycle services
/// (`EPISODE_READY_SERVICE`, `EPISODE_STORED_SERVICE`,
/// `EPISODE_DROPPED_SERVICE`). The assembler publishes ready/dropped,
/// storage publishes stored, controller subscribes to all three. Every
/// opener must agree on attributes.
pub const EPISODE_LIFECYCLE_MAX_PUBLISHERS: usize = 8;

/// `max_subscribers` cap for the episode-lifecycle services.
pub const EPISODE_LIFECYCLE_MAX_SUBSCRIBERS: usize = 8;

/// `max_nodes` cap for the episode-lifecycle services.
pub const EPISODE_LIFECYCLE_MAX_NODES: usize = 16;

/// Request-response service: device → bridge "list currently discovered cora
/// topics". Carries `CoraListTopicsRequest`/`CoraListTopicsResponse`.
pub const CORA_BRIDGE_LIST_SERVICE: &str = "cora/bridge/list";
/// Request-response service: device → bridge relay subscribe/unsubscribe
/// (reference-counted). Carries `CoraRelayRequest`/`CoraRelayResponse`.
pub const CORA_BRIDGE_RELAY_SERVICE: &str = "cora/bridge/relay";
/// Request-response service: controller → bridge "request an IDR keyframe"
/// (forwarded to the cora `camera/idr/request` RPC). Carries
/// `CoraIdrRequest`/`CoraIdrResponse`.
pub const CORA_BRIDGE_IDR_SERVICE: &str = "cora/bridge/idr";

/// req-resp caps for the bridge control services. One bridge server; many
/// device clients (one per running cora device process).
pub const CORA_BRIDGE_MAX_CLIENTS: usize = 32;
pub const CORA_BRIDGE_MAX_SERVERS: usize = 1;
pub const CORA_BRIDGE_MAX_NODES: usize = 64;

/// pub/sub caps for each `cora/relay/<topic>` raw-CDR relay service.
pub const CORA_RELAY_MAX_PUBLISHERS: usize = 1;
pub const CORA_RELAY_MAX_SUBSCRIBERS: usize = 16;
pub const CORA_RELAY_MAX_NODES: usize = 64;
pub const CORA_RELAY_BUFFER: usize = 64;

/// Initial per-publisher slice length for sensor relay topics (small CDR
/// frames: Imu ≈ 332 B, PointCloud2 a few KB). Matches the bridge's historic
/// `INITIAL_MAX_SLICE_LEN`.
pub const CORA_RELAY_SENSOR_INITIAL_SLICE: usize = 4096;

/// iceoryx2 history/buffer depth for camera relay services. Camera frames are
/// ~461 KB (raw NV12); a deep buffer would cost hundreds of MB. The bridge
/// main loop drains every ~5 ms, so 16 frames (~640 ms at 25 fps) is ample
/// slack without dropping under normal load.
pub const CORA_RELAY_CAMERA_BUFFER: usize = 16;

/// Initial per-publisher slice length for camera relay topics. Sized to a
/// 640×480 NV12 frame (460 800 B) so the first frame does not trigger a
/// power-of-two realloc storm from 4 KB.
pub const CORA_RELAY_CAMERA_INITIAL_SLICE: usize = 512 * 1024;

/// Capacity knobs for one `cora/relay/<topic>` service, chosen by the relayed
/// message's DDS leaf type. `subscriber_buffer` is part of the iceoryx2
/// service config and MUST match on the bridge publisher and the device
/// subscriber; `initial_max_slice_len` is a publisher-only hint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RelayProfile {
    pub subscriber_buffer: usize,
    pub initial_max_slice_len: usize,
}

/// Pick the relay capacity profile for a DDS leaf type (as returned by
/// [`cora_discovery::dds_leaf_type`], e.g. `"Image"`, `"Imu"`). Camera image
/// streams get the big-frame profile; everything else the sensor default.
pub fn relay_profile_for(dds_leaf_type: &str) -> RelayProfile {
    match dds_leaf_type {
        "Image" | "CompressedVideo" => RelayProfile {
            subscriber_buffer: CORA_RELAY_CAMERA_BUFFER,
            initial_max_slice_len: CORA_RELAY_CAMERA_INITIAL_SLICE,
        },
        _ => RelayProfile {
            subscriber_buffer: CORA_RELAY_BUFFER,
            initial_max_slice_len: CORA_RELAY_SENSOR_INITIAL_SLICE,
        },
    }
}

/// Request-response service caps for low-rate metadata control services.
pub const EPISODE_EXTRA_PARAMS_MAX_CLIENTS: usize = 4;
pub const EPISODE_EXTRA_PARAMS_MAX_SERVERS: usize = 4;
pub const EPISODE_EXTRA_PARAMS_MAX_NODES: usize = 8;

/// Request-response service caps for Dataloop storage configuration.
pub const DATALOOP_CONFIG_MAX_CLIENTS: usize = 4;
pub const DATALOOP_CONFIG_MAX_SERVERS: usize = 2;
pub const DATALOOP_CONFIG_MAX_NODES: usize = 8;

/// Subscriber buffer for the strict per-camera recording packet topic.
/// Recording packets cannot be dropped without corrupting the resulting
/// video container, so producers configure these services with safe
/// overflow disabled and `BackpressureStrategy::RetryUntilDelivered`. The buffer
/// must therefore be deep enough that a brief assembler stall (parquet
/// flush, video file fsync) doesn't push back on the encoder hot path
/// long enough to drop camera frames upstream.
pub const RECORDING_PACKET_BUFFER: usize = STATE_BUFFER;

/// Subscriber buffer for the best-effort preview packet / preview JPEG
/// topics. Preview is intentionally loss-tolerant: the visualizer/UI
/// recovers at the next keyframe, so a small ring keeps memory bounded.
pub const PREVIEW_PACKET_BUFFER: usize = 8;

/// History size for the per-camera recording-config and preview-config
/// topics. Retained for backward-compat with any subscriber that still
/// opens the old config service name; new code does not use config topics.
pub const STREAM_CONFIG_HISTORY_SIZE: usize = 1;

/// Camera-frame topic max_subscribers. Bumped from the iceoryx2 default
/// of 2 to accommodate the new packet-mode topology where every camera
/// has both a recording-role encoder and a preview-role encoder
/// subscribing simultaneously, plus headroom for diagnostics
/// (`test/bus-tap`) and future tools.
pub const CAMERA_FRAMES_MAX_SUBSCRIBERS: usize = 4;

pub fn camera_frames_service_name(device_name: &str) -> String {
    format!("camera/{device_name}/frames")
}

pub fn robot_state_service_name(device_name: &str) -> String {
    format!("robot/{device_name}/state")
}

pub fn robot_command_service_name(device_name: &str) -> String {
    format!("robot/{device_name}/command")
}

pub fn device_info_service_name(bus_root: &str) -> String {
    format!("{bus_root}/info")
}

pub fn device_shutdown_service_name(bus_root: &str) -> String {
    format!("{bus_root}/shutdown")
}

pub fn channel_status_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/status")
}

pub fn channel_mode_info_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/info/mode")
}

pub fn channel_mode_control_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/control/mode")
}

pub fn channel_profile_info_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/info/profile")
}

pub fn channel_profile_control_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/control/profile")
}

pub fn channel_frames_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/frames")
}

pub fn channel_state_service_name(bus_root: &str, channel_type: &str, state_kind: &str) -> String {
    format!("{bus_root}/{channel_type}/states/{state_kind}")
}

pub fn channel_controller_input_service_name(bus_root: &str, channel_type: &str) -> String {
    channel_state_service_name(bus_root, channel_type, "input")
}

pub fn teleop_group_permit_service_name(group: &str) -> String {
    format!("teleop/{group}/permit")
}

pub fn teleop_route_gate_service_name(group: &str, route: &str) -> String {
    format!("teleop/{group}/routes/{route}/gate")
}

pub fn teleop_route_parallel_service_name(group: &str, route: &str) -> String {
    format!("teleop/{group}/routes/{route}/parallel_position")
}

pub fn teleop_route_health_service_name(group: &str, route: &str) -> String {
    format!("teleop/{group}/routes/{route}/health")
}

pub fn channel_command_service_name(
    bus_root: &str,
    channel_type: &str,
    command_kind: &str,
) -> String {
    format!("{bus_root}/{channel_type}/commands/{command_kind}")
}

/// Per-channel derived action tap. Unlike `commands/{kind}`, these topics are
/// recording outputs and must never be consumed as robot control inputs.
pub fn channel_action_service_name(
    bus_root: &str,
    channel_type: &str,
    action_kind: &str,
) -> String {
    format!("{bus_root}/{channel_type}/actions/{action_kind}")
}

/// Per-sensor sample topic. Dynamic-payload `publish_subscribe::<[u8]>()`
/// service carrying a `SensorFrameHeader` user header. Path is
/// deliberately `samples/{kind}` (not `states/{kind}`) so consumers
/// (visualizer, assembler) can route sensor and robot-state traffic
/// independently.
pub fn channel_sample_service_name(
    bus_root: &str,
    channel_type: &str,
    sensor_kind: &str,
) -> String {
    format!("{bus_root}/{channel_type}/samples/{sensor_kind}")
}

/// Ring depth for sensor sample services. Sensors run at lower rates
/// than robot state (≤ a few hundred Hz) but produce variable payload
/// sizes (tactile clouds), so a moderate ring is enough.
pub const SAMPLE_BUFFER: usize = 256;
pub const SAMPLE_MAX_PUBLISHERS: usize = 4;
pub const SAMPLE_MAX_SUBSCRIBERS: usize = 4;
pub const SAMPLE_MAX_NODES: usize = 8;

// ---------------------------------------------------------------------------
// Encoded packet topics
// ---------------------------------------------------------------------------

/// Per-channel encoded recording packets. Strict delivery (no overflow,
/// publisher blocks). One `Packet` per encoded access unit; one
/// `EndOfStream` at session finish.
pub fn recording_packet_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/recording-packets")
}

/// Per-channel encoded preview packets. Best-effort delivery; the UI
/// recovers at the next keyframe after a drop.
pub fn preview_packet_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/preview-packets")
}

/// Per-channel preview JPEG bytes. Used when the project's
/// `[encoder.preview] output_mode = "jpeg"`. The encoder publishes
/// `CameraFrameHeader` user header (so it reuses the existing
/// camera-frame plumbing on the visualizer side) with the JPEG
/// payload.
pub fn preview_jpeg_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/preview-jpeg")
}

/// Per-channel preview control topic. The visualizer publishes
/// `PreviewControl::SetSize` or `PreviewControl::RequestKeyframe` here;
/// the preview encoder restarts its session at the new dims or forces
/// an IDR on the next encode.
pub fn preview_control_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/preview-control")
}

/// Per-channel camera control topic. Downstream consumers (recording
/// runtime, preview runtime) publish `CameraControl::RequestKeyframe`
/// here to ask the upstream camera to flush an IDR. Best-effort
/// delivery (`history_size = 0`).
pub fn channel_camera_control_service_name(bus_root: &str, channel_type: &str) -> String {
    format!("{bus_root}/{channel_type}/control/camera")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recording_topic_names_use_purpose_suffix() {
        assert_eq!(
            recording_packet_service_name("cam1", "color"),
            "cam1/color/recording-packets"
        );
    }

    #[test]
    fn preview_topic_names_use_purpose_suffix() {
        assert_eq!(
            preview_packet_service_name("cam1", "color"),
            "cam1/color/preview-packets"
        );
        assert_eq!(
            preview_jpeg_service_name("cam1", "color"),
            "cam1/color/preview-jpeg"
        );
        assert_eq!(
            preview_control_service_name("cam1", "color"),
            "cam1/color/preview-control"
        );
    }

    #[test]
    fn camera_control_topic_name() {
        assert_eq!(
            channel_camera_control_service_name("cam1", "color"),
            "cam1/color/control/camera"
        );
    }

    #[test]
    fn relay_profile_camera_vs_sensor() {
        let cam = relay_profile_for("Image");
        assert_eq!(cam.subscriber_buffer, CORA_RELAY_CAMERA_BUFFER);
        assert_eq!(cam.initial_max_slice_len, CORA_RELAY_CAMERA_INITIAL_SLICE);
        assert_eq!(relay_profile_for("CompressedVideo"), cam);

        let imu = relay_profile_for("Imu");
        assert_eq!(imu.subscriber_buffer, CORA_RELAY_BUFFER);
        assert_eq!(imu.initial_max_slice_len, CORA_RELAY_SENSOR_INITIAL_SLICE);

        const {
            assert!(CORA_RELAY_CAMERA_BUFFER < CORA_RELAY_BUFFER);
            assert!(CORA_RELAY_CAMERA_INITIAL_SLICE > CORA_RELAY_SENSOR_INITIAL_SLICE);
        }
    }

    #[test]
    fn sensor_sample_topic_uses_samples_segment() {
        assert_eq!(
            channel_sample_service_name("imu1", "main", "imu_accel_gyro"),
            "imu1/main/samples/imu_accel_gyro"
        );
        assert_eq!(
            channel_sample_service_name("tac1", "left", "tactile_point_cloud2"),
            "tac1/left/samples/tactile_point_cloud2"
        );
    }

    #[test]
    fn derived_action_topic_uses_actions_segment() {
        assert_eq!(
            channel_action_service_name("nero", "arm", "joint_position_ik"),
            "nero/arm/actions/joint_position_ik"
        );
    }

    #[test]
    fn controller_input_and_private_teleop_topics_are_stable() {
        assert_eq!(
            channel_controller_input_service_name("xrobot", "right_controller"),
            "xrobot/right_controller/states/input"
        );
        assert_eq!(
            teleop_group_permit_service_name("dual_arms"),
            "teleop/dual_arms/permit"
        );
        assert_eq!(
            teleop_route_gate_service_name("dual_arms", "nero-arm"),
            "teleop/dual_arms/routes/nero-arm/gate"
        );
        assert_eq!(
            teleop_route_parallel_service_name("dual_arms", "nero-gripper"),
            "teleop/dual_arms/routes/nero-gripper/parallel_position"
        );
        assert_eq!(
            teleop_route_health_service_name("dual_arms", "nero-arm"),
            "teleop/dual_arms/routes/nero-arm/health"
        );
    }
}

#[cfg(test)]
mod episode_command_caps_tests {
    #[test]
    fn caps_match_controller_collect() {
        // collect.rs opens episode-command with max_publishers(4)/subscribers(8)/nodes(8).
        assert_eq!(super::EPISODE_COMMAND_MAX_PUBLISHERS, 4);
        assert_eq!(super::EPISODE_COMMAND_MAX_SUBSCRIBERS, 8);
        assert_eq!(super::EPISODE_COMMAND_MAX_NODES, 8);
    }
}
