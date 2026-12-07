const FRAME_TYPE_JPEG = 0x01;
const FRAME_TYPE_ENCODED_PACKET = 0x03;
const textDecoder = new TextDecoder("utf-8");

export const CODEC_NAMES: Record<number, string> = {
  0: "h264",
  1: "h265",
  2: "av1",
  3: "rvl",
  4: "mjpg",
};

export function codecName(codecId: number): string {
  return CODEC_NAMES[codecId] ?? `codec ${codecId}`;
}

export type EndEffectorStatus = "unknown" | "disabled" | "enabled";

/**
 * State-kind tag emitted by the visualizer on each `robot_state` message.
 *
 * The visualizer publishes one message per (channel, state_kind) pair so the
 * UI can group rows belonging to the same channel into a single panel
 * (joint position + velocity + effort + optional EE pose / parallel gripper
 * channels). Lists every kind the rollio backend currently emits.
 */
export type RobotStateKind =
  | "joint_position"
  | "joint_velocity"
  | "joint_effort"
  | "pose"
  | "input"
  | "end_effector_pose"
  | "end_effector_twist"
  | "end_effector_wrench"
  | "parallel_position"
  | "parallel_velocity"
  | "parallel_effort";

export interface CameraFrameMessage {
  type: "camera_frame";
  name: string;
  timestampNs: number;
  frameIndex: number;
  previewWidth: number;
  previewHeight: number;
  jpegData: Uint8Array;
}

/** One encoded preview packet (kind 0x03). Payload is the
 *  codec-specific access unit (Annex B AU for H.264, RVL frame for
 *  RVL, etc.). Keyframes carry inline SPS/PPS so the frontend's
 *  WebCodecs decoder auto-configures from the first key packet
 *  alone — there is no separate config message. */
export interface EncodedPacketMessage {
  type: "encoded_packet";
  name: string;
  codecId: number;
  isKeyframe: boolean;
  /** Codec PTS in µs, monotonic from recording start. Used by WebCodecs
   *  for decoder ordering. */
  ptsUs: number;
  sequence: number;
  /** Camera capture wall-clock µs since UNIX epoch — propagated by the
   *  encoder unchanged. Use this (not `ptsUs`) for end-to-end latency
   *  metrics that compare against `Date.now()`. */
  sourceTimestampUs: number;
  /** Coded width — needed to configure the WebCodecs decoder on the
   *  first keyframe per camera. */
  width: number;
  height: number;
  payload: Uint8Array;
}

export type BinaryWsMessage = CameraFrameMessage | EncodedPacketMessage;

export interface TeleopStatusMessage {
  type: "teleop_status";
  group_id: string;
  timestamp_us: number;
  phase: "initializing" | "stable" | "switching";
  target_mode: string | null;
  members: {id: string; mode: string | null}[];
  following_permitted: boolean;
  can_toggle: boolean;
  toggle_disabled_following: boolean;
  blockers: string[];
}

/**
 * Single-state-kind sample emitted by the visualizer. The UI aggregates
 * messages with the same `name` into one channel block keyed on
 * `state_kind` so joint position / velocity / effort rows for the same arm
 * collapse into a single visual panel.
 */
export interface RobotStateMessage {
  type: "robot_state";
  name: string;
  /** Backend timestamp in microseconds (visualizer wire format). */
  timestamp_us: number;
  num_joints: number;
  /** Element values for `state_kind`. Unit depends on the kind: rad / rad·s⁻¹
   *  / Nm for joint kinds, m / m·s⁻¹ / N for parallel kinds, mixed for poses.
   */
  values: number[];
  state_kind: RobotStateKind;
  /** Optional per-element envelope reported by the device driver.
   *  Empty / missing means "no driver-reported limits". */
  value_min?: number[];
  value_max?: number[];
  end_effector_status?: EndEffectorStatus;
  end_effector_feedback_valid?: boolean;
}

export interface StreamInfoCamera {
  name: string;
  source_width: number | null;
  source_height: number | null;
  preview_resizable?: boolean;
  preview_resize_policy?: "dynamic" | "fixed-source";
  latest_timestamp_ms: number | null;
  latest_frame_index: number | null;
  received_fps_estimate: number | null;
  bytes_per_sec: number | null;
  keyframe_age_ms: number | null;
  /**
   * True when the active encoder's output dims are pinned to source dims
   * (passthrough mode). UI must not send `set_preview_size` against the
   * preview stream while this is set; the encoder would reject any size
   * other than the source size and clutter the visualizer log.
   */
  scaling_locked?: boolean;
}

export type SensorKind = "imu" | "tactile" | "unknown";

export interface StreamInfoSensor {
  name: string;
  /** Picked by the UI to choose a panel (IMU sparkline vs tactile heatmap). */
  kind: SensorKind;
  sample_rate_hz?: number | null;
  tactile_rows?: number | null;
  tactile_cols?: number | null;
  latest_timestamp_us?: number | null;
  received_hz_estimate?: number | null;
}

export interface StreamInfoMessage {
  type: "stream_info";
  server_timestamp_ms: number;
  /** Visualizer's preview output mode. */
  preview_output_mode: "jpeg" | "encoded";
  active_preview_width: number;
  active_preview_height: number;
  cameras: StreamInfoCamera[];
  robots: string[];
  /** Optional for backwards compatibility with older visualizers that
   *  don't emit the field yet. */
  sensors?: StreamInfoSensor[];
}

/** IMU sample emitted by the visualizer. The visualizer splits each
 *  6-axis sample into two messages so the UI can subscribe to either
 *  half independently:
 *   - `kind: "imu_accel"` carries `[ax, ay, az]`
 *   - `kind: "imu_gyro"`  carries `[gx, gy, gz]`
 *  Both halves share the same `sample_index` / `timestamp_us` and
 *  arrive back-to-back. Sent as JSON text. */
export interface SensorImuMessage {
  type: "sensor_state";
  kind: "imu_accel" | "imu_gyro";
  name: string;
  timestamp_us: number;
  sample_index: number;
  values: number[];
}

/** Tactile sample (`kind: "tactile"`). `points` is the raw PointCloud2
 *  payload in sensor acquisition order, with `rows * cols * 6` floats;
 *  each point is `[x, y, z, fx, fy, fz]`. The UI uses XYZ to arrange the
 *  physical grid and collapses `(fx, fy, fz)` into a heatmap magnitude. */
export interface SensorTactileMessage {
  type: "sensor_state";
  kind: "tactile";
  name: string;
  timestamp_us: number;
  sample_index: number;
  rows: number;
  cols: number;
  points: number[];
}

export type SensorStateMessage = SensorImuMessage | SensorTactileMessage;

export interface EpisodeStatusMessage {
  type: "episode_status";
  state: "idle" | "recording" | "pending";
  episode_count: number;
  elapsed_ms: number;
}

export interface EpisodeReadyMessage {
  type: "episode_ready";
  episode_index: number;
}

export interface EpisodeStoredMessage {
  type: "episode_stored";
  episode_index: number;
  dataset_episode_index?: number;
  output_path: string;
}

export interface EpisodeOutcomeMessage {
  type: "episode_kept" | "episode_discarded";
  episode_index: number;
}

export interface EpisodeUndoneMessage {
  type: "episode_undone";
  dataset_episode_index: number;
}

export type EpisodeLifecycleMessage =
  | EpisodeReadyMessage
  | EpisodeStoredMessage
  | EpisodeOutcomeMessage
  | EpisodeUndoneMessage;

export type JsonScalar = string | number | boolean | null;
export type EpisodeExtraParams = Record<string, JsonScalar>;

export interface EpisodeExtraParamsStateMessage {
  ok: true;
  type: "episode_extra_params_state";
  revision: number;
  params: EpisodeExtraParams;
  persisted: boolean;
}

export interface EpisodeExtraParamsErrorMessage {
  ok: false;
  type: "episode_extra_params_error";
  message: string;
  revision?: number;
  params?: EpisodeExtraParams;
}

export interface DataloopConfigStateMessage {
  type: "dataloop_config_state";
  enabled: boolean;
  revision: number;
  host: string;
  project_id: string;
  access_key_present: boolean;
  access_key_hint: string | null;
  network_status: string;
  network_message?: string | null;
  auth_status: string;
  auth_message?: string | null;
  persisted: boolean;
}

export interface DataloopConfigErrorMessage {
  type: "dataloop_config_error";
  enabled: boolean;
  message: string;
  revision?: number;
  host?: string;
  project_id?: string;
  access_key_present?: boolean;
  access_key_hint?: string | null;
  network_status?: string;
  network_message?: string | null;
  auth_status?: string;
  auth_message?: string | null;
  persisted?: boolean;
}

export interface SetupCameraProfile {
  width: number;
  height: number;
  fps: number;
  pixel_format: string;
  native_pixel_format?: string | null;
  stream: string | null;
  channel: number | null;
}

export interface SetupDeviceChannelV2 {
  channel_type: string;
  kind: "camera" | "robot" | "sensor";
  enabled?: boolean;
  name?: string | null;
  channel_label?: string | null;
  mode?: "free-drive" | "command-following" | "identifying" | "disabled" | null;
  dof?: number | null;
  publish_states?: string[];
  recorded_states?: string[];
  control_frequency_hz?: number | null;
  preview_enabled?: boolean;
  record_enabled?: boolean;
  // Sensor sample kinds this channel publishes (kind === "sensor" only).
  publish_sensors?: string[];
  // Cora relay channels flatten their `extra` table into the channel object,
  // so these arrive as top-level keys rather than under a nested object.
  cora_topic?: string | null;
  role?: string | null;
  // camera-cora channels flatten these extra keys too. `kind` overlaps the
  // struct field above on the wire (the camera-cora decode role is
  // "raw_image" | "h264"); read it through `cameraCoraChannelKind`, which
  // falls back to the channel_type suffix. `record_default` is the C9 default
  // (h264 on, raw off); the controller seeds `record_enabled` from it.
  record_default?: boolean | null;
  pixel_format?: string | null;
  profile?: {
    width: number;
    height: number;
    fps: number;
    pixel_format: string;
    native_pixel_format?: string | null;
  } | null;
  record?: {
    video_codec?: string;
    depth_codec?: string;
    backend?: string;
    video_backend?: string;
    depth_backend?: string;
    chroma_subsampling?: string;
    crf?: number | null;
    preset?: string | null;
    tune?: string | null;
    bit_depth?: number;
    color_space?: string;
    queue_size?: number;
  } | null;
  preview_config?: {
    output_mode?: string;
    color_codec?: string;
    depth_codec?: string;
    backend?: string;
    width?: number;
    height?: number;
    fps?: number;
    gop_seconds?: number;
    crf?: number | null;
    jpeg_quality?: number;
  } | null;
}

export interface SetupBinaryDeviceConfig {
  name: string;
  executable?: string | null;
  driver: string;
  id: string;
  bus_root: string;
  channels: SetupDeviceChannelV2[];
  extra?: Record<string, unknown>;
}

export type MappingPolicy = "direct-joint" | "cartesian" | "parallel";

export interface SetupChannelPairing {
  leader_device: string;
  leader_channel_type: string;
  follower_device: string;
  follower_channel_type: string;
  mapping: MappingPolicy;
  leader_state: string;
  follower_command: string;
  joint_index_map: number[];
  joint_scales: number[];
  cartesian_base_transform?: [number, number, number, number, number, number, number];
  cartesian_position_scales?: [number, number, number];
  ruckig_smoothing_enabled?: boolean;
}

export interface SetupDirectJointPeer {
  driver: string;
  channel_type: string;
}

export interface SetupDirectJointCompatibility {
  can_lead?: SetupDirectJointPeer[];
  can_follow?: SetupDirectJointPeer[];
}

export interface SetupAvailableDevice {
  name: string;
  display_name: string;
  device_type: "camera" | "robot" | "sensor";
  driver: string;
  id: string;
  camera_profiles: SetupCameraProfile[];
  supported_modes: Array<
    "free-drive" | "command-following" | "identifying" | "disabled"
  >;
  supported_states?: string[];
  supported_commands?: string[];
  direct_joint_compatibility?: SetupDirectJointCompatibility;
  current: SetupBinaryDeviceConfig;
}

export interface SetupConfigSnapshot {
  project_name: string;
  mode: "teleop" | "intervention";
  episode: {
    format: "lerobot-v2.1" | "lerobot-v3.0" | "mcap";
    fps: number;
    chunk_size?: number;
  };
  devices: SetupBinaryDeviceConfig[];
  pairings: SetupChannelPairing[];
  controller?: {
    shutdown_timeout_ms: number;
    child_poll_interval_ms: number;
  };
  visualizer?: {
    port: number;
  };
  assembler?: {
    missing_eos_timeout_ms: number;
    staging_dir: string;
    staging_slots: number;
  };
  storage: {
    backend: "local" | "http" | "dataloop";
    output_path?: string | null;
    endpoint?: string | null;
    queue_size?: number;
    dataloop_project_id?: string | null;
    dataloop_token?: string | null;
  };
  monitor?: {
    metrics_frequency_hz: number;
  };
  ui?: {
    http_host: string;
    http_port: number;
    trigger_key?: string;
    abort_key?: string;
  };
  runtime?: {
    advanced_pipeline_logs?: boolean;
  };
  cora_bridge?: {
    "publish-episode-state"?: boolean;
  };
}

export interface SetupStateMessage {
  type: "setup_state";
  step: "devices" | "cora" | "states" | "pairing" | "storage" | "preview";
  step_index: number;
  step_name: string;
  total_steps: number;
  output_path: string;
  resume_mode: boolean;
  status: "editing" | "saved" | "cancelled";
  message?: string;
  identify_device?: string | null;
  warnings: string[];
  config: SetupConfigSnapshot;
  available_devices: SetupAvailableDevice[];
  subpanel_target?: string | null;
}

export type JsonWsMessage =
  | TeleopStatusMessage
  | RobotStateMessage
  | StreamInfoMessage
  | EpisodeStatusMessage
  | EpisodeReadyMessage
  | EpisodeStoredMessage
  | EpisodeOutcomeMessage
  | SensorStateMessage
  | EpisodeExtraParamsStateMessage
  | EpisodeExtraParamsErrorMessage
  | DataloopConfigStateMessage
  | DataloopConfigErrorMessage
  | SetupStateMessage;

export type CommandAction =
  | "get_stream_info"
  | "set_preview_size"
  | "episode_trigger"
  | "episode_abort"
  | "episode_extra_params_get"
  | "episode_extra_params_replace"
  | "dataloop_config_get"
  | "dataloop_config_check"
  | "dataloop_config_replace"
  | "setup_get_state"
  | "setup_prev_step"
  | "setup_next_step"
  | "setup_jump_step"
  | "setup_toggle_device"
  | "setup_set_device_identity"
  | "setup_set_device_name"
  | "setup_toggle_identify"
  | "setup_open_subpanel"
  | "setup_close_subpanel"
  | "setup_subpanel_toggle_enabled"
  | "setup_subpanel_toggle_preview_enabled"
  | "setup_subpanel_toggle_record_enabled"
  | "setup_subpanel_cycle_primary"
  | "setup_subpanel_cycle_record_field"
  | "setup_subpanel_set_record_field"
  | "setup_subpanel_cycle_preview_field"
  | "setup_subpanel_set_preview_field"
  | "setup_subpanel_set_control_frequency_hz"
  | "setup_open_add_picker"
  | "setup_add_pseudo_camera"
  | "setup_add_pseudo_robot"
  | "setup_add_command_device"
  | "setup_cycle_camera_profile"
  | "setup_cycle_robot_mode"
  | "setup_cycle_pair_mapping"
  | "setup_create_pairing"
  | "setup_remove_pairing"
  | "setup_set_pairing_leader"
  | "setup_set_pairing_follower"
  | "setup_set_pairing_ratio"
  | "setup_set_pairing_ruckig_smoothing"
  | "setup_set_cartesian_base_transform"
  | "setup_set_cartesian_position_scales"
  | "setup_toggle_publish_state"
  | "setup_toggle_recorded_state"
  | "setup_cycle_episode_format"
  | "setup_cycle_storage_backend"
  | "setup_cycle_collection_mode"
  | "setup_toggle_advanced_pipeline_logs"
  | "setup_toggle_cora_episode_state"
  | "setup_set_project_name"
  | "setup_set_output_path"
  | "setup_set_storage_output_path"
  | "setup_set_storage_endpoint"
  | "setup_set_dataloop_project_id"
  | "setup_set_dataloop_token"
  | "setup_set_ui_http_host"
  | "setup_set_ui_http_port"
  | "setup_set_ui_trigger_key"
  | "setup_set_ui_abort_key"
  | "setup_set_episode_fps"
  | "setup_set_episode_chunk_size"
  | "setup_set_controller_shutdown_timeout_ms"
  | "setup_set_controller_child_poll_interval_ms"
  | "setup_set_visualizer_port"
  | "setup_set_assembler_missing_eos_timeout_ms"
  | "setup_set_assembler_staging_dir"
  | "setup_set_assembler_staging_slots"
  | "setup_set_storage_queue_size"
  | "setup_set_monitor_metrics_frequency_hz"
  | "setup_save"
  | "setup_cancel";

export interface CommandMessage {
  type: "command";
  action: CommandAction;
  width?: number;
  height?: number;
  base_revision?: number;
  params?: EpisodeExtraParams;
  host?: string;
  project_id?: string;
  access_key?: string;
  clear_access_key?: boolean;
  name?: string;
  index?: number;
  delta?: number;
  value?: string;
  field?: string;
}

export function parseBinaryMessage(data: ArrayBuffer): BinaryWsMessage | null {
  if (data.byteLength < 3) {
    return null;
  }
  const view = new DataView(data);
  const typeTag = view.getUint8(0);
  const nameLen = view.getUint16(1, true);
  if (data.byteLength < 3 + nameLen) {
    return null;
  }
  const name = textDecoder.decode(new Uint8Array(data, 3, nameLen));
  const bodyStart = 3 + nameLen;

  switch (typeTag) {
    case FRAME_TYPE_JPEG: {
      const headerEnd = bodyStart + 8 + 8 + 4 + 4;
      if (data.byteLength < headerEnd) return null;
      const timestampNs = Number(view.getBigUint64(bodyStart, true));
      const frameIndex = Number(view.getBigUint64(bodyStart + 8, true));
      const width = view.getUint32(bodyStart + 16, true);
      const height = view.getUint32(bodyStart + 20, true);
      const jpegData = new Uint8Array(data.slice(headerEnd));
      return {
        type: "camera_frame",
        name,
        timestampNs,
        frameIndex,
        previewWidth: width,
        previewHeight: height,
        jpegData,
      };
    }
    case FRAME_TYPE_ENCODED_PACKET: {
      const headerEnd = bodyStart + 1 + 1 + 8 + 8 + 8 + 4 + 4 + 4;
      if (data.byteLength < headerEnd) return null;
      const codecId = view.getUint8(bodyStart);
      const flags = view.getUint8(bodyStart + 1);
      const ptsUs = Number(view.getBigUint64(bodyStart + 2, true));
      const sequence = Number(view.getBigUint64(bodyStart + 10, true));
      const sourceTimestampUs = Number(view.getBigUint64(bodyStart + 18, true));
      const width = view.getUint32(bodyStart + 26, true);
      const height = view.getUint32(bodyStart + 30, true);
      const payloadLen = view.getUint32(bodyStart + 34, true);
      if (data.byteLength < headerEnd + payloadLen) return null;
      const payload = new Uint8Array(
        data.slice(headerEnd, headerEnd + payloadLen),
      );
      return {
        type: "encoded_packet",
        name,
        codecId,
        isKeyframe: (flags & 0x01) !== 0,
        ptsUs,
        sequence,
        sourceTimestampUs,
        width,
        height,
        payload,
      };
    }
    default:
      return null;
  }
}

export function parseJsonMessage(text: string): JsonWsMessage | null {
  try {
    const obj = JSON.parse(text);
    if (obj && obj.type === "teleop_status") {
      const modes = [null, "disabled", "enabled", "free-drive", "command-following", "identifying", "park"];
      return typeof obj.group_id === "string" && obj.group_id.length > 0
        && Number.isSafeInteger(obj.timestamp_us) && obj.timestamp_us > 0
        && ["initializing", "stable", "switching"].includes(obj.phase)
        && modes.includes(obj.target_mode)
        && typeof obj.following_permitted === "boolean" && typeof obj.can_toggle === "boolean"
        && typeof obj.toggle_disabled_following === "boolean"
        && Array.isArray(obj.blockers) && obj.blockers.every((item: unknown) => typeof item === "string")
        && Array.isArray(obj.members) && obj.members.length > 0
        && obj.members.every((member: {id?: unknown; mode?: unknown} | null) => member && typeof member.id === "string" && (member.mode === null || typeof member.mode === "string" && modes.includes(member.mode)))
        ? obj as TeleopStatusMessage : null;
    }
    if (obj && obj.type === "robot_state") {
      return obj as RobotStateMessage;
    }
    if (obj && obj.type === "stream_info") {
      return obj as StreamInfoMessage;
    }
    if (obj && obj.type === "episode_status") {
      return obj as EpisodeStatusMessage;
    }
    if (obj && obj.type === "episode_ready") {
      return obj as EpisodeReadyMessage;
    }
    if (obj && obj.type === "episode_stored") {
      return Number.isSafeInteger(obj.episode_index) && obj.episode_index >= 0
        && (obj.dataset_episode_index === undefined
          || (Number.isSafeInteger(obj.dataset_episode_index) && obj.dataset_episode_index >= 0))
        && typeof obj.output_path === "string"
        ? obj as EpisodeStoredMessage : null;
    }
    if (obj && (obj.type === "episode_kept" || obj.type === "episode_discarded")) {
      return Number.isSafeInteger(obj.episode_index) && obj.episode_index >= 0
        ? obj as EpisodeOutcomeMessage : null;
    }
    if (obj && obj.type === "episode_extra_params_state") {
      return obj as EpisodeExtraParamsStateMessage;
    }
    if (obj && obj.type === "episode_extra_params_error") {
      return obj as EpisodeExtraParamsErrorMessage;
    }
    if (obj && obj.type === "dataloop_config_state") {
      return obj as DataloopConfigStateMessage;
    }
    if (obj && obj.type === "dataloop_config_error") {
      return obj as DataloopConfigErrorMessage;
    }
    if (obj && obj.type === "setup_state") {
      return obj as SetupStateMessage;
    }
    if (obj && obj.type === "sensor_state") {
      if (
        obj.kind === "imu_accel" ||
        obj.kind === "imu_gyro" ||
        obj.kind === "tactile"
      ) {
        return obj as SensorStateMessage;
      }
    }
    return null;
  } catch {
    return null;
  }
}

export function encodeCommand(
  action: CommandAction,
  fields: Partial<
    Pick<
      CommandMessage,
      | "width"
      | "height"
      | "base_revision"
      | "params"
      | "host"
      | "project_id"
      | "access_key"
      | "clear_access_key"
      | "name"
      | "index"
      | "delta"
      | "value"
      | "field"
    >
  > = {},
): string {
  return JSON.stringify({ type: "command", action, ...fields });
}

export function encodeSetPreviewSize(width: number, height: number): string {
  return encodeCommand("set_preview_size", { width, height });
}

export function encodeEpisodeCommand(
  action: Extract<CommandAction, "episode_trigger" | "episode_abort">,
): string {
  return encodeCommand(action);
}

export function encodeEpisodeExtraParamsGet(): string {
  return encodeCommand("episode_extra_params_get");
}

export function encodeEpisodeExtraParamsReplace(
  baseRevision: number,
  params: EpisodeExtraParams,
): string {
  return encodeCommand("episode_extra_params_replace", {
    base_revision: baseRevision,
    params,
  });
}

export function encodeDataloopConfigGet(): string {
  return encodeCommand("dataloop_config_get");
}

export function encodeDataloopConfigCheck(fields?: {
  host: string;
  projectId: string;
  accessKey?: string;
  clearAccessKey?: boolean;
}): string {
  return encodeCommand(
    "dataloop_config_check",
    fields == null
      ? {}
      : {
          host: fields.host,
          project_id: fields.projectId,
          ...(fields.clearAccessKey
            ? { clear_access_key: true }
            : fields.accessKey
              ? { access_key: fields.accessKey }
              : {}),
        },
  );
}

export function encodeDataloopConfigReplace(fields: {
  baseRevision: number;
  host: string;
  projectId: string;
  accessKey?: string;
  clearAccessKey?: boolean;
}): string {
  return encodeCommand("dataloop_config_replace", {
    base_revision: fields.baseRevision,
    host: fields.host,
    project_id: fields.projectId,
    ...(fields.clearAccessKey
      ? { clear_access_key: true }
      : fields.accessKey
        ? { access_key: fields.accessKey }
        : {}),
  });
}

export function encodeSetupCommand(
  action: Extract<CommandAction, `setup_${string}`>,
  fields: Partial<
    Pick<CommandMessage, "name" | "index" | "delta" | "value" | "field">
  > = {},
): string {
  return encodeCommand(action, fields);
}
