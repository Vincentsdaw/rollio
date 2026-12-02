import type {
  CommandAction,
  SetupAvailableDevice,
  SetupBinaryDeviceConfig,
  SetupConfigSnapshot,
  SetupDeviceChannelV2,
  SetupStateMessage,
} from "./protocol";

export type SetupStep = SetupStateMessage["step"];
export type SetupAction = Extract<CommandAction, `setup_${string}`>;
export type PairPolicy = "direct-joint" | "cartesian" | "parallel";

export const POLICY_OPTIONS: ReadonlyArray<{
  policy: PairPolicy;
  label: string;
}> = [
  { policy: "direct-joint", label: "Direct joint" },
  { policy: "cartesian", label: "Cartesian" },
  { policy: "parallel", label: "Parallel" },
];

export type FieldKind = "text" | "cycle" | "toggle" | "readonly";

export interface BaseField {
  id: string;
  label: string;
  value: string;
  kind: FieldKind;
  groupSubtitle?: string;
  action?: SetupAction;
  fieldKey?: string;
  checked?: boolean;
  help?: string;
  secret?: boolean;
}

export type SetupField = BaseField;

export interface StateRow {
  deviceName: string;
  channelLabel: string;
  stateKind: string;
  isPublished: boolean;
  isRecorded: boolean;
}

export interface PairChannelOption {
  deviceName: string;
  channelType: string;
  displayName: string;
  label: string;
}

interface ChannelSnapshot {
  device: SetupBinaryDeviceConfig;
  channel: SetupDeviceChannelV2;
  modes: SetupAvailableDevice["supported_modes"];
  supportedCommands: string[];
  whitelist: {
    canLead: { driver: string; channel_type: string }[];
    canFollow: { driver: string; channel_type: string }[];
  };
  option: PairChannelOption;
}

export function visibleSetupSteps(
  mode: SetupConfigSnapshot["mode"],
): SetupStep[] {
  return mode === "teleop"
    ? ["devices", "cora", "pairing", "states", "storage", "preview"]
    : ["devices", "cora", "states", "storage", "preview"];
}

/// A device that reaches its data through the cora bridge relay
/// (imu/tactile/gripper/button/metadata/camera). Every cora driver is now a
/// bridge-relay device, so all `*-cora` drivers belong on the Cora step.
export function isRelayCoraDevice(driver: string): boolean {
  return driver.endsWith("-cora");
}

/// camera-cora is a relay device too, but it carries 4 image channels per
/// physical mount (left/right × raw/h264) instead of a single sample topic, so
/// the Cora step renders it as a grouped camera card rather than a topic row.
export function isCameraCoraDevice(driver: string): boolean {
  return driver === "camera-cora";
}

/// Decode role a camera-cora channel relays, carried in the channel's flattened
/// `extra` as `kind` ("raw_image" | "h264"). Falls back to the `_raw`/`_h264`
/// channel_type suffix when the key is absent.
export function cameraCoraChannelKind(
  channel: SetupDeviceChannelV2 | undefined,
): "raw_image" | "h264" | undefined {
  const raw = (channel as { kind?: unknown } | undefined)?.kind;
  if (raw === "raw_image" || raw === "h264") {
    return raw;
  }
  if (channel?.channel_type?.endsWith("_h264")) {
    return "h264";
  }
  if (channel?.channel_type?.endsWith("_raw")) {
    return "raw_image";
  }
  return undefined;
}

/// Short human label for what a camera-cora channel decodes, for its Cora card.
export function cameraCoraChannelKindLabel(
  channel: SetupDeviceChannelV2 | undefined,
): string {
  switch (cameraCoraChannelKind(channel)) {
    case "h264":
      return "H.264 video";
    case "raw_image":
      return "Raw image";
    default:
      return "Camera stream";
  }
}

/// The cora ROS topic a channel relays. The driver flattens its `extra` table
/// into the channel object, so `cora_topic` arrives as a top-level key.
export function coraChannelTopic(
  channel: SetupDeviceChannelV2 | undefined,
): string | undefined {
  return typeof channel?.cora_topic === "string"
    ? channel.cora_topic
    : undefined;
}

/// Role marker carried in channel `role`: "episode" (button) or "metadata"
/// (recording metadata). Absent for plain sample sensors.
export function coraChannelRole(
  channel: SetupDeviceChannelV2 | undefined,
): string | undefined {
  return typeof channel?.role === "string" ? channel.role : undefined;
}

/// Short human label for what a cora channel produces, for the Cora tab.
export function coraChannelRoleLabel(
  channel: SetupDeviceChannelV2 | undefined,
): string {
  switch (coraChannelRole(channel)) {
    case "episode":
      return "Episode trigger";
    case "metadata":
      return "Recording metadata";
    default: {
      const kinds = channel?.publish_sensors ?? [];
      return kinds.length > 0 ? kinds.join(", ") : "Sensor samples";
    }
  }
}

export function deviceIdentityKey(device: SetupBinaryDeviceConfig): string {
  const ch = primaryChannel(device);
  const kind = ch?.kind ?? "camera";
  const channelType = ch?.channel_type ?? "-";
  return [kind, device.driver, device.id, channelType, "-"].join("|");
}

export function primaryChannel(
  device: SetupBinaryDeviceConfig,
): SetupDeviceChannelV2 | undefined {
  return device.channels[0];
}

export function enabledChannelIdentityKeys(
  devices: SetupBinaryDeviceConfig[],
): string[] {
  return devices.flatMap((device) =>
    device.channels
      .filter((channel) => channel.enabled !== false)
      .map((channel) =>
        [
          channel.kind ?? "camera",
          device.driver,
          device.id,
          channel.channel_type,
          "-",
        ].join("|"),
      ),
  );
}

export function enabledCameraNames(
  devices: SetupBinaryDeviceConfig[],
): string[] {
  return devices.flatMap((device) =>
    device.channels
      .filter(
        (channel) => channel.enabled !== false && channel.kind === "camera",
      )
      .map((channel) => `${device.name}/${channel.channel_type}`),
  );
}

export function configuredChannelSummary(
  device: SetupBinaryDeviceConfig,
): string {
  const channels = device.channels
    .filter((channel) => channel.enabled !== false)
    .map((channel) => channel.channel_type);
  return channels.length > 0 ? channels.join(",") : "(none)";
}

export function deviceRowChannelName(device: SetupAvailableDevice): string {
  const channel = device.current.channels[0];
  return channel?.name?.trim() || channel?.channel_type || device.current.name;
}

export function deviceRowLabel(device: SetupAvailableDevice): string {
  const channel = device.current.channels[0];
  return channel?.channel_label?.trim() || device.display_name;
}

export function cameraProfileFormatLabel(
  profile:
    | { pixel_format?: string | null; native_pixel_format?: string | null }
    | null
    | undefined,
): string {
  const outputFormat = profile?.pixel_format ?? "unknown";
  const nativeFormat = profile?.native_pixel_format ?? null;
  return nativeFormat &&
    nativeFormat.toLowerCase() !== outputFormat.toLowerCase()
    ? `${nativeFormat}->${outputFormat}`
    : outputFormat;
}

export function deviceConfigurationSummary(
  device: SetupAvailableDevice,
): string {
  const ch = primaryChannel(device.current);
  if (device.device_type === "camera") {
    const p = ch?.profile;
    return `${p?.width ?? "?"}x${p?.height ?? "?"} ${p?.fps ?? "?"}fps ${cameraProfileFormatLabel(
      p,
    )}`;
  }
  if (device.device_type === "sensor") {
    return ch?.channel_type ?? "sensor";
  }
  const controlRate =
    ch?.control_frequency_hz != null
      ? `${ch.control_frequency_hz}Hz`
      : "driver default";
  return `${ch?.mode ?? "free-drive"} @ ${controlRate}`;
}

export function buildStateRows(
  setupState: SetupStateMessage | null,
): StateRow[] {
  if (!setupState) {
    return [];
  }
  const selectedKeys = new Set(
    setupState.config.devices.flatMap((device) =>
      device.channels
        .filter(
          (channel) => channel.enabled !== false && channel.kind === "robot",
        )
        .map((channel) => `${device.name}|${channel.channel_type}`),
    ),
  );
  const rows: StateRow[] = [];
  for (const available of setupState.available_devices) {
    if (available.device_type !== "robot") continue;
    const channel = primaryChannel(available.current);
    if (!channel) continue;
    const channelKey = `${available.current.name}|${channel.channel_type}`;
    if (!selectedKeys.has(channelKey)) continue;
    const channelLabel = `${available.current.name}/${channel.channel_type}`;
    const publishedSet = new Set(channel.publish_states ?? []);
    const recordedSet = new Set(channel.recorded_states ?? []);
    const advertised = available.supported_states ?? [];
    const candidates: string[] = [];
    const seen = new Set<string>();
    const pushUnique = (kind: string) => {
      if (seen.has(kind)) return;
      seen.add(kind);
      candidates.push(kind);
    };
    advertised.forEach(pushUnique);
    publishedSet.forEach(pushUnique);
    recordedSet.forEach(pushUnique);
    if (candidates.length === 0) continue;
    for (const stateKind of candidates) {
      rows.push({
        deviceName: available.name,
        channelLabel,
        stateKind,
        isPublished: publishedSet.has(stateKind),
        isRecorded: recordedSet.has(stateKind),
      });
    }
  }
  return rows;
}

function collectChannelSnapshots(
  setupState: SetupStateMessage | null,
): ChannelSnapshot[] {
  if (!setupState) return [];
  const lookupByKey = new Map<string, SetupAvailableDevice>();
  for (const available of setupState.available_devices) {
    if (available.device_type !== "robot") continue;
    const ch = available.current.channels[0];
    if (!ch) continue;
    lookupByKey.set(
      `${available.driver}|${available.id}|${ch.channel_type}`,
      available,
    );
  }
  const out: ChannelSnapshot[] = [];
  for (const device of setupState.config.devices) {
    for (const channel of device.channels) {
      if (channel.kind !== "robot" || channel.enabled === false) continue;
      const available = lookupByKey.get(
        `${device.driver}|${device.id}|${channel.channel_type}`,
      );
      const displayName =
        channel.channel_label?.trim() ||
        available?.current.channels[0]?.channel_label?.trim() ||
        available?.display_name?.trim() ||
        channel.channel_type;
      const label =
        displayName === channel.channel_type
          ? `${device.name} / ${channel.channel_type}`
          : `${device.name} / ${displayName} (${channel.channel_type})`;
      out.push({
        device,
        channel,
        modes: available?.supported_modes ?? [],
        supportedCommands: available?.supported_commands ?? [],
        whitelist: {
          canLead: available?.direct_joint_compatibility?.can_lead ?? [],
          canFollow: available?.direct_joint_compatibility?.can_follow ?? [],
        },
        option: {
          deviceName: device.name,
          channelType: channel.channel_type,
          displayName,
          label,
        },
      });
    }
  }
  return out;
}

function isLeaderModeCapable(
  modes: SetupAvailableDevice["supported_modes"],
): boolean {
  return modes.includes("free-drive") || modes.includes("command-following");
}

function isFollowerModeCapable(
  modes: SetupAvailableDevice["supported_modes"],
): boolean {
  return modes.includes("command-following");
}

function leaderPolicyPredicate(
  policy: PairPolicy,
  channel: SetupDeviceChannelV2,
): boolean {
  switch (policy) {
    case "direct-joint":
      return (
        (channel.publish_states ?? []).includes("joint_position") &&
        (channel.dof ?? 0) > 0
      );
    case "cartesian":
      return (channel.publish_states ?? []).includes("end_effector_pose");
    case "parallel":
      return (
        channel.dof === 1 &&
        (channel.publish_states ?? []).includes("parallel_position")
      );
  }
}

function followerPolicyPredicate(
  policy: PairPolicy,
  channel: SetupDeviceChannelV2,
  supportedCommands: string[],
): boolean {
  switch (policy) {
    case "direct-joint":
      return (
        supportedCommands.includes("joint_position") && (channel.dof ?? 0) > 0
      );
    case "cartesian":
      return supportedCommands.includes("end_pose");
    case "parallel":
      return (
        channel.dof === 1 &&
        (supportedCommands.includes("parallel_position") ||
          supportedCommands.includes("parallel_mit"))
      );
  }
}

function policyPairCompatible(
  policy: PairPolicy,
  leader: ChannelSnapshot,
  follower: ChannelSnapshot,
): boolean {
  if (policy !== "direct-joint") return true;
  if (
    leader.channel.dof == null ||
    leader.channel.dof !== follower.channel.dof
  ) {
    return false;
  }
  const leaderEndorses = leader.whitelist.canLead.some(
    (peer) =>
      peer.driver === follower.device.driver &&
      peer.channel_type === follower.channel.channel_type,
  );
  const followerEndorses = follower.whitelist.canFollow.some(
    (peer) =>
      peer.driver === leader.device.driver &&
      peer.channel_type === leader.channel.channel_type,
  );
  return leaderEndorses && followerEndorses;
}

export function eligibleLeaderOptions(
  setupState: SetupStateMessage | null,
  policy: PairPolicy,
  exceptPairIndex?: number,
): PairChannelOption[] {
  const snapshots = collectChannelSnapshots(setupState);
  const targetedPair =
    exceptPairIndex !== undefined
      ? setupState?.config.pairings[exceptPairIndex]
      : undefined;
  return snapshots
    .filter(
      (snapshot) =>
        isLeaderModeCapable(snapshot.modes) &&
        leaderPolicyPredicate(policy, snapshot.channel),
    )
    .filter((snapshot) => {
      if (
        targetedPair &&
        snapshot.option.deviceName === targetedPair.follower_device &&
        snapshot.option.channelType === targetedPair.follower_channel_type
      ) {
        return false;
      }
      return true;
    })
    .map((snapshot) => snapshot.option);
}

export function eligibleFollowerOptions(
  setupState: SetupStateMessage | null,
  policy: PairPolicy,
  leader?: PairChannelOption,
  exceptPairIndex?: number,
): PairChannelOption[] {
  if (!setupState) return [];
  const snapshots = collectChannelSnapshots(setupState);
  const leaderSnapshot = leader
    ? snapshots.find(
        (s) =>
          s.option.deviceName === leader.deviceName &&
          s.option.channelType === leader.channelType,
      )
    : undefined;
  const claimedFollowers = new Set<string>();
  setupState.config.pairings.forEach((pair, idx) => {
    if (idx === exceptPairIndex) return;
    claimedFollowers.add(
      `${pair.follower_device}|${pair.follower_channel_type}`,
    );
  });
  const targetedPair =
    exceptPairIndex !== undefined
      ? setupState.config.pairings[exceptPairIndex]
      : undefined;
  return snapshots
    .filter(
      (snapshot) =>
        isFollowerModeCapable(snapshot.modes) &&
        followerPolicyPredicate(
          policy,
          snapshot.channel,
          snapshot.supportedCommands,
        ),
    )
    .filter((snapshot) => {
      if (
        leaderSnapshot &&
        !policyPairCompatible(policy, leaderSnapshot, snapshot)
      ) {
        return false;
      }
      const key = `${snapshot.option.deviceName}|${snapshot.option.channelType}`;
      if (claimedFollowers.has(key)) return false;
      if (
        targetedPair &&
        snapshot.option.deviceName === targetedPair.leader_device &&
        snapshot.option.channelType === targetedPair.leader_channel_type
      ) {
        return false;
      }
      return true;
    })
    .map((snapshot) => snapshot.option);
}

export function formatPairEndpointLabel(option: PairChannelOption): string {
  return option.label;
}

export function buildSubpanelFields(
  device: SetupAvailableDevice | null,
): SetupField[] {
  if (!device) return [];
  const ch = primaryChannel(device.current);
  if (!ch) return [];
  const fields: SetupField[] = [];
  const isCamera = ch.kind === "camera";
  const isRobot = ch.kind === "robot";
  const isSensor = ch.kind === "sensor";

  fields.push({
    id: "channel_name",
    groupSubtitle: "Channel",
    label: "Name",
    value: ch.name ?? device.current.name,
    kind: "text",
    action: "setup_set_device_name",
  });
  fields[fields.length - 1]!.help = "unique non-empty string";

  fields.push({
    id: "channel_label",
    label: "Display label",
    value: ch.channel_label ?? device.display_name,
    kind: "readonly",
    help: "from driver query",
  });
  fields.push({
    id: "channel_kind",
    label: "Kind",
    value: ch.kind,
    kind: "readonly",
    help: "camera|robot|sensor",
  });
  fields.push({
    id: "preview_enabled",
    label: "Preview enabled",
    value: ch.preview_enabled === false ? "off" : "on",
    kind: "toggle",
    action: "setup_subpanel_toggle_preview_enabled",
    checked: ch.preview_enabled !== false,
  });
  fields.push({
    id: "record_enabled",
    label: "Record enabled",
    value: ch.record_enabled === false ? "off" : "on",
    kind: "toggle",
    action: "setup_subpanel_toggle_record_enabled",
    checked: ch.record_enabled !== false,
  });

  if (isCamera) {
    const profile = ch.profile;
    fields.push({
      id: "profile_resolution",
      groupSubtitle: "Profile",
      label: "Resolution",
      value: profile
        ? `${profile.width}x${profile.height} @ ${profile.fps}fps ${profile.pixel_format}`
        : "(none)",
      kind: "cycle",
      action: "setup_subpanel_cycle_primary",
      help: "driver-advertised profiles",
    });
    fields.push({
      id: "profile_native_pixel_format",
      label: "Native pixel format",
      value: profile?.native_pixel_format ?? "(driver picks)",
      kind: "readonly",
      help: "v4l2 fourcc",
    });

    const record = ch.record;
    fields.push({
      id: "rec_video_codec",
      groupSubtitle: "Record encoder",
      label: "Video codec",
      value: record?.video_codec ?? "h264",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "video_codec",
      help: "h264|h265|av1|mjpg",
    });
    fields.push({
      id: "rec_depth_codec",
      label: "Depth codec",
      value: record?.depth_codec ?? "rvl",
      kind: "readonly",
      help: "rvl only",
    });
    fields.push({
      id: "rec_video_backend",
      label: "Video backend",
      value: record?.video_backend ?? record?.backend ?? "auto",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "video_backend",
      help: "auto|cpu|nvidia|vaapi|passthrough|horizon-x5",
    });
    fields.push({
      id: "rec_depth_backend",
      label: "Depth backend",
      value: record?.depth_backend ?? record?.backend ?? "auto",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "depth_backend",
      help: "auto|cpu|nvidia|vaapi|passthrough|horizon-x5",
    });
    fields.push({
      id: "rec_crf",
      label: "CRF",
      value: record?.crf != null ? String(record.crf) : "",
      kind: "text",
      action: "setup_subpanel_set_record_field",
      fieldKey: "crf",
      help: "0..=51",
    });
    fields.push({
      id: "rec_preset",
      label: "Preset",
      value: record?.preset ?? "(default)",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "preset",
      help: "ultrafast|...|veryslow",
    });
    fields.push({
      id: "rec_tune",
      label: "Tune",
      value: record?.tune ?? "",
      kind: "text",
      action: "setup_subpanel_set_record_field",
      fieldKey: "tune",
      help: "x264/x265 tune string",
    });
    fields.push({
      id: "rec_bit_depth",
      label: "Bit depth",
      value: record?.bit_depth != null ? String(record.bit_depth) : "8",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "bit_depth",
      help: "8|10",
    });
    fields.push({
      id: "rec_chroma",
      label: "Chroma subsampling",
      value: record?.chroma_subsampling ?? "422",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "chroma_subsampling",
      help: "422|420",
    });
    fields.push({
      id: "rec_color_space",
      label: "Color space",
      value: record?.color_space ?? "auto",
      kind: "cycle",
      action: "setup_subpanel_cycle_record_field",
      fieldKey: "color_space",
      help: "auto|bt709-limited|bt601-limited",
    });
    fields.push({
      id: "rec_queue_size",
      label: "Queue size",
      value: record?.queue_size != null ? String(record.queue_size) : "32",
      kind: "text",
      action: "setup_subpanel_set_record_field",
      fieldKey: "queue_size",
      help: ">0",
    });

    const preview = ch.preview_config;
    fields.push({
      id: "prv_output_mode",
      groupSubtitle: "Preview encoder",
      label: "Output mode",
      value: preview?.output_mode ?? "encoded",
      kind: "cycle",
      action: "setup_subpanel_cycle_preview_field",
      fieldKey: "output_mode",
      help: "jpeg|encoded",
    });
    fields.push({
      id: "prv_color_codec",
      label: "Color codec",
      value: preview?.color_codec ?? "h264",
      kind: "cycle",
      action: "setup_subpanel_cycle_preview_field",
      fieldKey: "color_codec",
      help: "h264|h265|av1|mjpg",
    });
    fields.push({
      id: "prv_depth_codec",
      label: "Depth codec",
      value: preview?.depth_codec ?? "rvl",
      kind: "readonly",
      help: "rvl only",
    });
    fields.push({
      id: "prv_backend",
      label: "Backend",
      value: preview?.backend ?? "auto",
      kind: "cycle",
      action: "setup_subpanel_cycle_preview_field",
      fieldKey: "backend",
      help: "auto|cpu|nvidia|vaapi|passthrough|horizon-x5",
    });
    fields.push({
      id: "prv_width",
      label: "Width",
      value: preview?.width != null ? String(preview.width) : "320",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "width",
      help: ">0",
    });
    fields.push({
      id: "prv_height",
      label: "Height",
      value: preview?.height != null ? String(preview.height) : "240",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "height",
      help: ">0",
    });
    fields.push({
      id: "prv_fps",
      label: "FPS",
      value: preview?.fps != null ? String(preview.fps) : "15",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "fps",
      help: "1..=1000",
    });
    fields.push({
      id: "prv_gop",
      label: "GOP seconds",
      value: preview?.gop_seconds != null ? String(preview.gop_seconds) : "1",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "gop_seconds",
      help: ">0",
    });
    fields.push({
      id: "prv_crf",
      label: "CRF",
      value: preview?.crf != null ? String(preview.crf) : "26",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "crf",
      help: "0..=51",
    });
    fields.push({
      id: "prv_jpeg_quality",
      label: "JPEG quality",
      value:
        preview?.jpeg_quality != null ? String(preview.jpeg_quality) : "50",
      kind: "text",
      action: "setup_subpanel_set_preview_field",
      fieldKey: "jpeg_quality",
      help: "1..=100",
    });
  }

  if (isRobot) {
    fields.push({
      id: "robot_mode",
      groupSubtitle: "Robot",
      label: "Mode",
      value: ch.mode ?? "free-drive",
      kind: "cycle",
      action: "setup_subpanel_cycle_primary",
      help: "free-drive|command-following",
    });
    fields.push({
      id: "robot_dof",
      label: "DoF",
      value: ch.dof != null ? String(ch.dof) : "?",
      kind: "readonly",
      help: "1..=15",
    });
    fields.push({
      id: "robot_control_freq",
      label: "Control frequency (Hz)",
      value:
        ch.control_frequency_hz != null
          ? String(ch.control_frequency_hz)
          : "60.0",
      kind: "text",
      action: "setup_subpanel_set_control_frequency_hz",
      help: ">0",
    });
    fields.push({
      id: "robot_publish_states",
      groupSubtitle: "States",
      label: "publish_states",
      value: (ch.publish_states ?? []).join(", ") || "(none)",
      kind: "readonly",
      help: "edit via States step",
    });
    fields.push({
      id: "robot_recorded_states",
      label: "recorded_states",
      value: (ch.recorded_states ?? []).join(", ") || "(none)",
      kind: "readonly",
      help: "edit via States step",
    });
  }

  if (isSensor) {
    fields.push({
      id: "sensor_type",
      groupSubtitle: "Sensor",
      label: "Type",
      value: ch.channel_type,
      kind: "readonly",
      help: "driver-defined sensor channel",
    });
  }

  return fields;
}

export function buildSettingsFields(
  setupState: SetupStateMessage | null,
): SetupField[] {
  if (!setupState) {
    return [];
  }

  const storageTarget =
    setupState.config.storage.backend === "local"
      ? (setupState.config.storage.output_path ?? "")
      : (setupState.config.storage.endpoint ?? "");

  return [
    {
      id: "project_name",
      groupSubtitle: "Project and setup output",
      label: "Project name",
      value: setupState.config.project_name,
      kind: "text",
      action: "setup_set_project_name",
    },
    {
      id: "config_output_path",
      label: "Config output path",
      value: setupState.output_path,
      kind: "text",
      action: "setup_set_output_path",
      help: "setup session only; not written into the config",
    },
    {
      id: "collection_mode",
      label: "Collection mode",
      value: setupState.config.mode,
      kind: "cycle",
      action: "setup_cycle_collection_mode",
      help: "teleop only today",
    },
    {
      id: "advanced_pipeline_logs",
      label: "Advanced pipeline logs",
      value: setupState.config.runtime?.advanced_pipeline_logs ? "on" : "off",
      kind: "toggle",
      action: "setup_toggle_advanced_pipeline_logs",
      checked: setupState.config.runtime?.advanced_pipeline_logs ?? false,
    },
    {
      id: "cora_episode_state",
      groupSubtitle: "Cora bridge",
      label: "Publish episode state",
      value:
        setupState.config.cora_bridge?.["publish-episode-state"] !== false
          ? "on"
          : "off",
      kind: "toggle",
      action: "setup_toggle_cora_episode_state",
      checked:
        setupState.config.cora_bridge?.["publish-episode-state"] ?? true,
      help: "rt/web_recorder/states",
    },
    {
      id: "episode_format",
      groupSubtitle: "Episode timing & dataset format",
      label: "Episode format",
      value: setupState.config.episode.format,
      kind: "cycle",
      action: "setup_cycle_episode_format",
    },
    {
      id: "episode_fps",
      label: "Episode fps",
      value: String(setupState.config.episode.fps),
      kind: "text",
      action: "setup_set_episode_fps",
    },
    {
      id: "episode_chunk_size",
      label: "Episode chunk size",
      value: String(setupState.config.episode.chunk_size ?? 1000),
      kind: "text",
      action: "setup_set_episode_chunk_size",
    },
    {
      id: "controller_shutdown_timeout_ms",
      groupSubtitle: "Controller",
      label: "Shutdown timeout (ms)",
      value: String(setupState.config.controller?.shutdown_timeout_ms ?? 30000),
      kind: "text",
      action: "setup_set_controller_shutdown_timeout_ms",
    },
    {
      id: "controller_child_poll_interval_ms",
      label: "Child poll interval (ms)",
      value: String(
        setupState.config.controller?.child_poll_interval_ms ?? 100,
      ),
      kind: "text",
      action: "setup_set_controller_child_poll_interval_ms",
    },
    {
      id: "visualizer_port",
      groupSubtitle: "Visualizer",
      label: "WebSocket port",
      value: String(setupState.config.visualizer?.port ?? 19090),
      kind: "text",
      action: "setup_set_visualizer_port",
    },
    {
      id: "storage_backend",
      groupSubtitle: "Storage",
      label: "Storage backend",
      value: setupState.config.storage.backend,
      kind: "cycle",
      action: "setup_cycle_storage_backend",
    },
    {
      id:
        setupState.config.storage.backend === "local"
          ? "storage_output_path"
          : "storage_endpoint",
      label:
        setupState.config.storage.backend === "local"
          ? "Output path"
          : "Endpoint",
      value: storageTarget,
      kind: "text",
      action:
        setupState.config.storage.backend === "local"
          ? "setup_set_storage_output_path"
          : "setup_set_storage_endpoint",
    },
    ...(setupState.config.storage.backend === "dataloop"
      ? [
          {
            id: "storage_dataloop_project_id",
            label: "Project ID",
            value: setupState.config.storage.dataloop_project_id ?? "",
            kind: "text" as const,
            action: "setup_set_dataloop_project_id" as const,
          },
          {
            id: "storage_dataloop_token",
            label: "Token",
            value: setupState.config.storage.dataloop_token ?? "",
            kind: "text" as const,
            action: "setup_set_dataloop_token" as const,
            secret: true,
          },
        ]
      : []),
    {
      id: "storage_queue_size",
      label: "Queue size",
      value: String(setupState.config.storage.queue_size ?? 32),
      kind: "text",
      action: "setup_set_storage_queue_size",
    },
    {
      id: "assembler_staging_dir",
      groupSubtitle: "Assembler",
      label: "Staging dir",
      value: setupState.config.assembler?.staging_dir ?? "",
      kind: "text",
      action: "setup_set_assembler_staging_dir",
    },
    {
      id: "assembler_staging_slots",
      label: "Staging slots",
      value: String(setupState.config.assembler?.staging_slots ?? 4),
      kind: "text",
      action: "setup_set_assembler_staging_slots",
    },
    {
      id: "assembler_missing_eos_timeout_ms",
      label: "Missing EOS timeout (ms)",
      value: String(
        setupState.config.assembler?.missing_eos_timeout_ms ?? 30000,
      ),
      kind: "text",
      action: "setup_set_assembler_missing_eos_timeout_ms",
    },
    {
      id: "monitor_metrics_frequency_hz",
      groupSubtitle: "Monitor",
      label: "Metrics frequency (Hz)",
      value: String(setupState.config.monitor?.metrics_frequency_hz ?? 1.0),
      kind: "text",
      action: "setup_set_monitor_metrics_frequency_hz",
    },
    {
      id: "ui_http_host",
      groupSubtitle: "Browser UI",
      label: "UI host",
      value: setupState.config.ui?.http_host ?? "",
      kind: "text",
      action: "setup_set_ui_http_host",
    },
    {
      id: "ui_http_port",
      label: "UI port",
      value: String(setupState.config.ui?.http_port ?? 3000),
      kind: "text",
      action: "setup_set_ui_http_port",
    },
    {
      id: "ui_trigger_key",
      label: "Trigger key",
      value: setupState.config.ui?.trigger_key ?? "s",
      kind: "text",
      action: "setup_set_ui_trigger_key",
    },
    {
      id: "ui_abort_key",
      label: "Abort key",
      value: setupState.config.ui?.abort_key ?? "x",
      kind: "text",
      action: "setup_set_ui_abort_key",
    },
  ];
}

export function storageSummary(setupState: SetupStateMessage): string {
  return setupState.config.storage.backend === "local"
    ? (setupState.config.storage.output_path ?? "(unset)")
    : (setupState.config.storage.endpoint ?? "(unset)");
}
