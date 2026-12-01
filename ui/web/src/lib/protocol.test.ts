import { describe, expect, it } from "vitest";
import {
  encodeDataloopConfigCheck,
  encodeDataloopConfigGet,
  encodeDataloopConfigReplace,
  encodeEpisodeExtraParamsGet,
  encodeEpisodeExtraParamsReplace,
  encodeEpisodeCommand,
  encodeSetupCommand,
  encodeSetPreviewSize,
  parseBinaryMessage,
  parseJsonMessage,
} from "./protocol";

describe("protocol", () => {
  it("encodes preview resize commands", () => {
    expect(JSON.parse(encodeSetPreviewSize(320, 180))).toEqual({
      type: "command",
      action: "set_preview_size",
      width: 320,
      height: 180,
    });
  });

  it("parses binary JPEG preview frames", () => {
    const name = "camera_0";
    const nameBytes = new TextEncoder().encode(name);
    const jpegPayload = new Uint8Array([1, 2, 3, 4]);
    const buffer = new ArrayBuffer(1 + 2 + nameBytes.length + 8 + 8 + 4 + 4 + jpegPayload.length);
    const view = new DataView(buffer);
    let offset = 0;

    view.setUint8(offset, 0x01);
    offset += 1;
    view.setUint16(offset, nameBytes.length, true);
    offset += 2;
    new Uint8Array(buffer, offset, nameBytes.length).set(nameBytes);
    offset += nameBytes.length;
    view.setBigUint64(offset, 123n, true);
    offset += 8;
    view.setBigUint64(offset, 456n, true);
    offset += 8;
    view.setUint32(offset, 160, true);
    offset += 4;
    view.setUint32(offset, 90, true);
    offset += 4;
    new Uint8Array(buffer, offset, jpegPayload.length).set(jpegPayload);

    expect(parseBinaryMessage(buffer)).toEqual({
      type: "camera_frame",
      name,
      timestampNs: 123,
      frameIndex: 456,
      previewWidth: 160,
      previewHeight: 90,
      jpegData: jpegPayload,
    });
  });

  it("encodes episode commands", () => {
    expect(JSON.parse(encodeEpisodeCommand("episode_trigger"))).toEqual({
      type: "command",
      action: "episode_trigger",
    });
    expect(JSON.parse(encodeEpisodeCommand("episode_abort"))).toEqual({
      type: "command",
      action: "episode_abort",
    });
  });

  it("encodes episode extra params commands", () => {
    expect(JSON.parse(encodeEpisodeExtraParamsGet())).toEqual({
      type: "command",
      action: "episode_extra_params_get",
    });
    expect(
      JSON.parse(
        encodeEpisodeExtraParamsReplace(3, {
          person_id: 1,
          scene: "bin",
          accepted: true,
          note: null,
        }),
      ),
    ).toEqual({
      type: "command",
      action: "episode_extra_params_replace",
      base_revision: 3,
      params: {
        person_id: 1,
        scene: "bin",
        accepted: true,
        note: null,
      },
    });
  });

  it("encodes dataloop config commands without leaking an unchanged key", () => {
    expect(JSON.parse(encodeDataloopConfigGet())).toEqual({
      type: "command",
      action: "dataloop_config_get",
    });
    expect(JSON.parse(encodeDataloopConfigCheck())).toEqual({
      type: "command",
      action: "dataloop_config_check",
    });
    expect(
      JSON.parse(
        encodeDataloopConfigCheck({
          host: "https://draft.example",
          projectId: "draft-project",
          accessKey: "draft-secret",
        }),
      ),
    ).toEqual({
      type: "command",
      action: "dataloop_config_check",
      host: "https://draft.example",
      project_id: "draft-project",
      access_key: "draft-secret",
    });
    expect(
      JSON.parse(
        encodeDataloopConfigReplace({
          baseRevision: 2,
          host: "https://dl.example",
          projectId: "p1",
        }),
      ),
    ).toEqual({
      type: "command",
      action: "dataloop_config_replace",
      base_revision: 2,
      host: "https://dl.example",
      project_id: "p1",
    });
    expect(
      JSON.parse(
        encodeDataloopConfigReplace({
          baseRevision: 2,
          host: "https://dl.example",
          projectId: "p1",
          accessKey: "secret",
          clearAccessKey: true,
        }),
      ),
    ).toEqual({
      type: "command",
      action: "dataloop_config_replace",
      base_revision: 2,
      host: "https://dl.example",
      project_id: "p1",
      clear_access_key: true,
    });
  });

  it("encodes setup commands", () => {
    expect(
      JSON.parse(
        encodeSetupCommand("setup_subpanel_set_record_field", {
          name: "camera_0",
          field: "crf",
          value: "23",
        }),
      ),
    ).toEqual({
      type: "command",
      action: "setup_subpanel_set_record_field",
      name: "camera_0",
      field: "crf",
      value: "23",
    });
  });

  it("parses robot_state JSON in the visualizer wire format", () => {
    expect(
      parseJsonMessage(
        JSON.stringify({
          type: "robot_state",
          name: "airbot_play_arm",
          timestamp_us: 999_000,
          num_joints: 6,
          values: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
          state_kind: "joint_position",
        }),
      ),
    ).toMatchObject({
      type: "robot_state",
      name: "airbot_play_arm",
      timestamp_us: 999_000,
      num_joints: 6,
      values: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
      state_kind: "joint_position",
    });
  });

  it("parses episode status JSON", () => {
    expect(
      parseJsonMessage(
        JSON.stringify({
          type: "episode_status",
          state: "recording",
          episode_count: 3,
          elapsed_ms: 5250,
        }),
      ),
    ).toEqual({
      type: "episode_status",
      state: "recording",
      episode_count: 3,
      elapsed_ms: 5250,
    });
  });

  it("parses episode lifecycle JSON", () => {
    expect(
      parseJsonMessage(
        JSON.stringify({
          type: "episode_ready",
          episode_index: 4,
        }),
      ),
    ).toEqual({
      type: "episode_ready",
      episode_index: 4,
    });

    expect(
      parseJsonMessage(
        JSON.stringify({
          type: "episode_stored",
          episode_index: 4,
          output_path: "/data/output/episode_000004",
        }),
      ),
    ).toEqual({
      type: "episode_stored",
      episode_index: 4,
      output_path: "/data/output/episode_000004",
    });
  });

  it("parses episode extra params state JSON", () => {
    expect(
      parseJsonMessage(
        JSON.stringify({
          ok: true,
          type: "episode_extra_params_state",
          revision: 2,
          params: { person_id: 1 },
          persisted: true,
        }),
      ),
    ).toEqual({
      ok: true,
      type: "episode_extra_params_state",
      revision: 2,
      params: { person_id: 1 },
      persisted: true,
    });
  });

  it("parses dataloop config state JSON", () => {
    expect(
      parseJsonMessage(
        JSON.stringify({
          type: "dataloop_config_state",
          enabled: true,
          revision: 2,
          host: "https://dl.example",
          project_id: "p1",
          access_key_present: true,
          access_key_hint: "****1234",
          network_status: "ok",
          auth_status: "ok",
          persisted: true,
        }),
      ),
    ).toEqual({
      type: "dataloop_config_state",
      enabled: true,
      revision: 2,
      host: "https://dl.example",
      project_id: "p1",
      access_key_present: true,
      access_key_hint: "****1234",
      network_status: "ok",
      auth_status: "ok",
      persisted: true,
    });
  });

  it("parses setup_state JSON", () => {
    const message = {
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
        storage: {
          backend: "local",
          output_path: "./output",
          queue_size: 32,
        },
      },
      available_devices: [],
    };

    expect(parseJsonMessage(JSON.stringify(message))).toEqual(message);
  });
});
