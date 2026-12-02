import { act, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import { SetupApp } from "./SetupApp";
import { createFakeWebSocketFactory } from "./test/fake-websocket";

function runtimeConfigStub() {
  return {
    appMode: "setup" as const,
    controlWebsocketUrl: "ws://127.0.0.1:9091",
    previewWebsocketUrl: "ws://127.0.0.1:19090",
    episodeKeyBindings: {
      triggerKey: "s",
      abortKey: "x",
    },
  };
}

function cameraDevice() {
  return {
    name: "available_camera",
    display_name: "Pseudo Camera",
    device_type: "camera",
    driver: "pseudo-camera",
    id: "pseudo_camera_0",
    camera_profiles: [
      {
        width: 640,
        height: 480,
        fps: 30,
        pixel_format: "rgb24",
        native_pixel_format: null,
        stream: null,
        channel: null,
      },
    ],
    supported_modes: ["disabled"],
    supported_states: [],
    supported_commands: [],
    current: {
      name: "pseudo_camera_0",
      executable: null,
      driver: "pseudo-camera",
      id: "pseudo_camera_0",
      bus_root: "pseudo_camera_0",
      channels: [
        {
          channel_type: "color",
          kind: "camera",
          enabled: true,
          name: "camera_color",
          channel_label: "Pseudo Camera",
          profile: {
            width: 640,
            height: 480,
            fps: 30,
            pixel_format: "rgb24",
            native_pixel_format: null,
          },
        },
      ],
      extra: {},
    },
  };
}

function airbotRow(
  id: string,
  physicalName: string,
  channelType: "arm" | "e2",
  channelLabel: string,
  mode: "free-drive" | "command-following",
) {
  return {
    name: `robot|airbot-play|${id}|${channelType}|-`,
    display_name: channelLabel,
    device_type: "robot",
    driver: "airbot-play",
    id,
    camera_profiles: [],
    supported_modes: ["free-drive", "command-following", "disabled"],
    supported_states:
      channelType === "arm" ? ["joint_position"] : ["parallel_position"],
    supported_commands:
      channelType === "arm" ? ["joint_position"] : ["parallel_position"],
    direct_joint_compatibility: {
      can_lead: [{ driver: "airbot-play", channel_type: "arm" }],
      can_follow: [{ driver: "airbot-play", channel_type: "arm" }],
    },
    current: {
      name: physicalName,
      executable: "rollio-device-airbot-play",
      driver: "airbot-play",
      id,
      bus_root: physicalName,
      channels: [
        {
          channel_type: channelType,
          kind: "robot",
          enabled: true,
          name: null,
          channel_label: channelLabel,
          mode,
          dof: channelType === "arm" ? 6 : 1,
          publish_states:
            channelType === "arm"
              ? ["joint_position"]
              : ["parallel_position"],
          supported_commands:
            channelType === "arm"
              ? ["joint_position"]
              : ["parallel_position"],
        },
      ],
      extra: {},
    },
  };
}

function airbotConfig(
  id: string,
  physicalName: string,
  mode: "free-drive" | "command-following",
  includeEef = false,
) {
  const rows = [airbotRow(id, physicalName, "arm", "AIRBOT Play", mode)];
  if (includeEef) {
    rows.push(airbotRow(id, physicalName, "e2", "AIRBOT E2", mode));
  }
  return {
    ...rows[0]!.current,
    channels: rows.map((row) => row.current.channels[0]),
  };
}

function coraImuDevice() {
  return {
    name: "available_imu_head",
    display_name: "Cora IMU head",
    device_type: "sensor",
    driver: "imu-cora",
    id: "/robot/imu/head/data",
    camera_profiles: [],
    supported_modes: ["disabled"],
    supported_states: [],
    supported_commands: [],
    current: {
      name: "imu_head",
      executable: null,
      driver: "imu-cora",
      id: "/robot/imu/head/data",
      bus_root: "imu_head",
      channels: [
        {
          channel_type: "imu",
          kind: "sensor",
          enabled: true,
          name: "imu_head",
          channel_label: "Cora IMU",
          publish_sensors: ["imu_accel_gyro"],
          cora_topic: "/robot/imu/head/data",
        },
      ],
      extra: {},
    },
  };
}

function coraButtonDevice() {
  return {
    name: "available_button_left",
    display_name: "Cora button left",
    device_type: "sensor",
    driver: "button-cora",
    id: "/robot/button/left_gripper",
    camera_profiles: [],
    supported_modes: ["disabled"],
    supported_states: [],
    supported_commands: [],
    current: {
      name: "button_left",
      executable: null,
      driver: "button-cora",
      id: "/robot/button/left_gripper",
      bus_root: "button_left",
      channels: [
        {
          channel_type: "button",
          kind: "sensor",
          enabled: true,
          name: "button_left",
          channel_label: "Cora button (episode trigger)",
          cora_topic: "/robot/button/left_gripper",
          role: "episode",
        },
      ],
      extra: {},
    },
  };
}

// One camera-cora AvailableDevice per channel (the controller flattens each
// mount's 4 channels into 4 single-channel rows that share an `id`/mount name).
function coraCameraChannel(
  channelType: string,
  channelLabel: string,
  kind: "raw_image" | "h264",
  recordEnabled: boolean,
) {
  return {
    name: `camera|camera-cora|cora-head|${channelType}|-`,
    display_name: `Cora head ${channelLabel}`,
    device_type: "camera",
    driver: "camera-cora",
    id: "cora-head",
    camera_profiles: [],
    supported_modes: ["disabled"],
    supported_states: [],
    supported_commands: [],
    current: {
      name: "coracam_head",
      executable: null,
      driver: "camera-cora",
      id: "cora-head",
      bus_root: "coracam_head",
      channels: [
        {
          channel_type: channelType,
          kind: "camera",
          enabled: true,
          name: channelType,
          channel_label: channelLabel,
          record_enabled: recordEnabled,
          cora_topic: `/robot/camera/head/${channelType}`,
          record_default: kind === "h264",
        },
      ],
      extra: {},
    },
  };
}

function setupState(overrides: Record<string, unknown> = {}) {
  const availableCamera = cameraDevice();
  return {
    type: "setup_state",
    step: "devices",
    step_index: 1,
    step_name: "Devices",
    total_steps: 5,
    output_path: "/tmp/rollio.toml",
    resume_mode: false,
    status: "editing",
    warnings: [],
    config: {
      project_name: "demo",
      mode: "teleop",
      episode: {
        format: "mcap",
        fps: 30,
        chunk_size: 1000,
      },
      devices: [],
      pairings: [],
      controller: {
        shutdown_timeout_ms: 30000,
        child_poll_interval_ms: 100,
      },
      visualizer: {
        port: 19090,
      },
      assembler: {
        missing_eos_timeout_ms: 30000,
        staging_dir: ".rollio/staging",
        staging_slots: 4,
      },
      storage: {
        backend: "local",
        output_path: "./output",
        queue_size: 32,
      },
      monitor: {
        metrics_frequency_hz: 1,
      },
      ui: {
        http_host: "0.0.0.0",
        http_port: 3000,
        trigger_key: "s",
        abort_key: "x",
      },
      runtime: {
        advanced_pipeline_logs: false,
      },
      cora_bridge: {
        "publish-episode-state": true,
      },
    },
    available_devices: [availableCamera],
    ...overrides,
  };
}

describe("SetupApp", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("renders setup devices and sends device commands", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(JSON.stringify(setupState()));
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(control.sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "setup_get_state" }),
    );
    expect(screen.getByText("Pseudo Camera")).toBeTruthy();

    fireEvent.click(screen.getByLabelText("Use Pseudo Camera"));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_toggle_device",
      name: "available_camera",
    });

    fireEvent.click(screen.getByRole("button", { name: "Add camera" }));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_add_pseudo_camera",
    });

    fireEvent.click(screen.getByRole("button", { name: "Next" }));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_next_step",
    });
  });

  it("toggles Cora episode state forwarding in settings", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "storage",
            step_index: 4,
            step_name: "Settings",
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    const toggle = screen.getByRole("checkbox", {
      name: "Publish episode state",
    }) as HTMLInputElement;
    expect(toggle.checked).toBe(true);

    fireEvent.click(toggle);
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_toggle_cora_episode_state",
    });
  });

  it("renames physical devices and shows the new identity in pairing", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();
    const leaderRows = [
      airbotRow("SN_A", "airbot_play", "arm", "AIRBOT Play", "free-drive"),
      airbotRow("SN_A", "airbot_play", "e2", "AIRBOT E2", "free-drive"),
    ];
    const followerRow = airbotRow(
      "SN_B",
      "airbot_play_2",
      "arm",
      "AIRBOT Play",
      "command-following",
    );

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            available_devices: [...leaderRows, followerRow],
            config: {
              ...setupState().config,
              devices: [
                airbotConfig("SN_A", "airbot_play", "free-drive", true),
                airbotConfig(
                  "SN_B",
                  "airbot_play_2",
                  "command-following",
                ),
              ],
            },
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    const identityInput = screen.getByLabelText(
      "Device name for AIRBOT Play (SN_A)",
    ) as HTMLInputElement;
    fireEvent.change(identityInput, { target: { value: "my_arm" } });
    const applyButton = identityInput
      .closest(".setup-editable")
      ?.querySelector("button");
    expect(applyButton).toBeTruthy();
    fireEvent.click(applyButton!);
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_set_device_identity",
      name: "robot|airbot-play|SN_A|arm|-",
      value: "my_arm",
    });

    const renamedRows = leaderRows.map((row) => ({
      ...row,
      current: { ...row.current, name: "my_arm", bus_root: "my_arm" },
    }));
    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "pairing",
            step_index: 3,
            step_name: "Pairing",
            available_devices: [...renamedRows, followerRow],
            config: {
              ...setupState().config,
              devices: [
                airbotConfig("SN_A", "my_arm", "free-drive", true),
                airbotConfig(
                  "SN_B",
                  "airbot_play_2",
                  "command-following",
                ),
              ],
              pairings: [
                {
                  leader_device: "my_arm",
                  leader_channel_type: "arm",
                  follower_device: "airbot_play_2",
                  follower_channel_type: "arm",
                  mapping: "direct-joint",
                  joint_index_map: [0, 1, 2, 3, 4, 5],
                  joint_scales: [1],
                },
              ],
            },
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(
      screen.getAllByRole("option", {
        name: "my_arm / AIRBOT Play (arm)",
      }).length,
    ).toBeGreaterThan(0);
  });

  it("creates and edits grouped Cartesian base transforms and XYZ scales", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();
    const leaderRow = airbotRow(
      "SN_A",
      "leader_arm",
      "arm",
      "Leader Arm",
      "free-drive",
    );
    leaderRow.supported_states = ["joint_position", "end_effector_pose"];
    leaderRow.current.channels[0]!.publish_states = [
      "joint_position",
      "end_effector_pose",
    ];
    const followerRow = airbotRow(
      "SN_B",
      "follower_arm",
      "arm",
      "Follower Arm",
      "command-following",
    );
    followerRow.supported_commands = ["joint_position", "end_pose"];
    followerRow.current.channels[0]!.supported_commands = [
      "joint_position",
      "end_pose",
    ];

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "pairing",
            step_index: 3,
            step_name: "Pairing",
            available_devices: [leaderRow, followerRow],
            config: {
              ...setupState().config,
              devices: [leaderRow.current, followerRow.current],
              pairings: [],
            },
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    fireEvent.change(screen.getByLabelText("New pairing policy"), {
      target: { value: "cartesian" },
    });
    const newPairSmoothing = screen.getByLabelText(
      "New pairing Ruckig smoothing",
    ) as HTMLInputElement;
    expect(newPairSmoothing.checked).toBe(true);
    fireEvent.click(newPairSmoothing);
    expect(
      screen.getByRole("group", { name: "New Cartesian base transform" }),
    ).toBeTruthy();
    fireEvent.change(
      screen.getByLabelText("New Cartesian base translation X"),
      { target: { value: "1" } },
    );
    fireEvent.change(
      screen.getByLabelText("New Cartesian base translation Z"),
      { target: { value: "-1" } },
    );
    fireEvent.change(screen.getByLabelText("New Cartesian base quaternion Z"), {
      target: { value: "2" },
    });
    fireEvent.change(screen.getByLabelText("New Cartesian base quaternion W"), {
      target: { value: "2" },
    });
    fireEvent.change(screen.getByLabelText("New Cartesian X scale"), {
      target: { value: "0.5" },
    });
    fireEvent.change(screen.getByLabelText("New Cartesian Y scale"), {
      target: { value: "1.5" },
    });
    fireEvent.change(screen.getByLabelText("New Cartesian Z scale"), {
      target: { value: "2" },
    });
    fireEvent.click(screen.getByRole("button", { name: "Create" }));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_create_pairing",
      value:
        "cartesian;leader_arm|arm;follower_arm|arm;cartesian_base_transform=1,0,-1,0,0,2,2;cartesian_position_scales=0.5,1.5,2;ruckig_smoothing_enabled=false",
    });

    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "pairing",
            step_index: 3,
            step_name: "Pairing",
            available_devices: [leaderRow, followerRow],
            config: {
              ...setupState().config,
              devices: [leaderRow.current, followerRow.current],
              pairings: [
                {
                  leader_device: "leader_arm",
                  leader_channel_type: "arm",
                  follower_device: "follower_arm",
                  follower_channel_type: "arm",
                  mapping: "cartesian",
                  leader_state: "end_effector_pose",
                  follower_command: "end_pose",
                  joint_index_map: [],
                  joint_scales: [],
                  cartesian_base_transform: [1, 0, -1, 0, 0, 2, 2],
                  cartesian_position_scales: [0.5, 1.5, 2],
                  ruckig_smoothing_enabled: false,
                },
              ],
            },
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    const xScale = screen.getByLabelText(
      "Cartesian X scale for pairing 1",
    );
    const existingPairSmoothing = screen.getByLabelText(
      "Ruckig smoothing for pairing 1",
    ) as HTMLInputElement;
    expect(existingPairSmoothing.checked).toBe(false);
    fireEvent.click(existingPairSmoothing);
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_set_pairing_ruckig_smoothing",
      index: 0,
      value: "true",
    });
    fireEvent.change(xScale, { target: { value: "0.75" } });
    fireEvent.keyDown(xScale, { key: "Enter" });
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_set_cartesian_position_scales",
      index: 0,
      value: "0.75,1.5,2",
    });

    expect(
      screen.getByRole("group", {
        name: "Cartesian base transform for pairing 1",
      }),
    ).toBeTruthy();
    const translationY = screen.getByLabelText(
      "Cartesian base translation Y for pairing 1",
    );
    fireEvent.change(translationY, { target: { value: "0.25" } });
    fireEvent.keyDown(translationY, { key: "Enter" });
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_set_cartesian_base_transform",
      index: 0,
      value: "1,0.25,-1,0,0,2,2",
    });
  });

  it("shows relay-cora topics on the Cora step, not the Devices step", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    const available_devices = [
      cameraDevice(),
      coraImuDevice(),
      coraButtonDevice(),
    ];

    // Devices step: cora relay devices are filtered out, camera stays.
    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(setupState({ available_devices })),
      );
      await vi.advanceTimersByTimeAsync(16);
    });
    expect(screen.getByText("Pseudo Camera")).toBeTruthy();
    expect(screen.queryByText("/robot/imu/head/data")).toBeNull();

    // Cora step: only the relay-cora topics show, with role labels; camera gone.
    await act(async () => {
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "cora",
            step_index: 2,
            step_name: "Cora",
            available_devices,
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });
    expect(screen.getByText("/robot/imu/head/data")).toBeTruthy();
    expect(screen.getByText("imu_accel_gyro")).toBeTruthy();
    expect(screen.getByText("Episode trigger")).toBeTruthy();
    expect(screen.queryByText("Pseudo Camera")).toBeNull();

    fireEvent.click(screen.getByLabelText("Use /robot/imu/head/data"));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_toggle_device",
      name: "available_imu_head",
    });
  });

  it("groups camera-cora channels on the Cora step with h264 recorded by default", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    const available_devices = [
      coraImuDevice(),
      coraCameraChannel("left_raw", "Left Eye Raw", "raw_image", false),
      coraCameraChannel("left_h264", "Left Eye H264", "h264", true),
    ];

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "cora",
            step_index: 2,
            step_name: "Cora",
            available_devices,
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    // The mount renders as a grouped camera card (header + per-channel rows).
    expect(screen.getByText("coracam_head")).toBeTruthy();
    expect(screen.getByText("Left Eye H264")).toBeTruthy();
    expect(screen.getByText("Left Eye Raw")).toBeTruthy();

    // C9 defaults: h264 row recorded, raw row not recorded.
    const h264 = screen.getByLabelText(
      "Record Left Eye H264",
    ) as HTMLInputElement;
    const raw = screen.getByLabelText(
      "Record Left Eye Raw",
    ) as HTMLInputElement;
    expect(h264.checked).toBe(true);
    expect(raw.checked).toBe(false);

    // Toggling a camera channel flips its record_enabled by channel name.
    fireEvent.click(raw);
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_subpanel_toggle_record_enabled",
      name: "camera|camera-cora|cora-head|left_raw|-",
    });
  });

  it("edits config output path without changing storage output", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "storage",
            step_index: 4,
            step_name: "Settings",
            output_path: "/etc/rollio/config.toml",
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    const input = screen.getByLabelText(
      "Config output path",
    ) as HTMLInputElement;
    expect(input.value).toBe("/etc/rollio/config.toml");
    expect(screen.getByLabelText("Output path")).toBeTruthy();

    fireEvent.change(input, {
      target: { value: "/home/operator/rollio.toml" },
    });
    const applyButton = input.closest(".setup-editable")?.querySelector("button");
    expect(applyButton).toBeTruthy();
    fireEvent.click(applyButton!);

    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_set_output_path",
      value: "/home/operator/rollio.toml",
    });
  });

  it("starts preview mode on overview and saves", async () => {
    vi.useFakeTimers();
    const control = createFakeWebSocketFactory();
    const preview = createFakeWebSocketFactory();
    const selectedCamera = cameraDevice().current;

    render(
      <SetupApp
        runtimeConfig={runtimeConfigStub()}
        controlSocketOptions={{ websocketFactory: control.factory }}
        previewSocketOptions={{
          websocketFactory: preview.factory,
          objectUrlFactory: () => "blob:mock",
          revokeObjectUrl: vi.fn(),
        }}
      />,
    );

    await act(async () => {
      control.sockets[0].open();
      control.sockets[0].emitMessage(
        JSON.stringify(
          setupState({
            step: "preview",
            step_index: 5,
            step_name: "Overview",
            config: {
              ...setupState().config,
              devices: [selectedCamera],
            },
          }),
        ),
      );
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(preview.sockets).toHaveLength(1);

    fireEvent.click(screen.getByRole("button", { name: "Save config" }));
    expect(
      control.sockets[0].sent.map((message) => JSON.parse(message)),
    ).toContainEqual({
      type: "command",
      action: "setup_save",
    });
  });
});
