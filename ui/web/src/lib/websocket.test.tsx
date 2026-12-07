import { renderHook, act } from "@testing-library/react";
import { afterEach, describe, expect, it, vi } from "vitest";
import {
  createFakeWebSocketFactory,
  FakeDecoderRegistry,
} from "../test/fake-websocket";
import {
  applySensorStateSample,
  reconnectDelayMs,
  sharedTactileScaleMax,
  type AggregatedSensorChannel,
  useControlSocket,
  usePreviewSocket,
} from "./websocket";
import type { SensorTactileMessage } from "./protocol";

function buildEncodedPacketBuffer(options: {
  name: string;
  codecId?: number;
  isKeyframe?: boolean;
  ptsUs?: number;
  sequence: number;
  sourceTimestampUs?: number;
  width?: number;
  height?: number;
  payload?: Uint8Array;
}): ArrayBuffer {
  const {
    name,
    codecId = 0,
    isKeyframe = false,
    ptsUs = 0,
    sequence,
    sourceTimestampUs = Date.now() * 1000,
    width = 320,
    height = 180,
    payload = new Uint8Array([0x00, 0x00, 0x00, 0x01, 0x67]),
  } = options;
  const nameBytes = new TextEncoder().encode(name);
  const buffer = new ArrayBuffer(
    1 + 2 + nameBytes.length + 1 + 1 + 8 + 8 + 8 + 4 + 4 + 4 + payload.length,
  );
  const view = new DataView(buffer);
  let offset = 0;
  view.setUint8(offset, 0x03);
  offset += 1;
  view.setUint16(offset, nameBytes.length, true);
  offset += 2;
  new Uint8Array(buffer, offset, nameBytes.length).set(nameBytes);
  offset += nameBytes.length;
  view.setUint8(offset, codecId);
  offset += 1;
  view.setUint8(offset, isKeyframe ? 0x01 : 0x00);
  offset += 1;
  view.setBigUint64(offset, BigInt(ptsUs), true);
  offset += 8;
  view.setBigUint64(offset, BigInt(sequence), true);
  offset += 8;
  view.setBigUint64(offset, BigInt(sourceTimestampUs), true);
  offset += 8;
  view.setUint32(offset, width, true);
  offset += 4;
  view.setUint32(offset, height, true);
  offset += 4;
  view.setUint32(offset, payload.length, true);
  offset += 4;
  new Uint8Array(buffer, offset, payload.length).set(payload);
  return buffer;
}

describe("useControlSocket", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("reconnects after the control socket closes", () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", { websocketFactory: factory }),
    );

    expect(sockets).toHaveLength(1);

    act(() => {
      sockets[0].open();
    });
    expect(result.current.connected).toBe(true);
    expect(sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "episode_extra_params_get" }),
    );
    expect(sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "dataloop_config_get" }),
    );

    act(() => {
      sockets[0].close();
    });
    expect(result.current.connected).toBe(false);

    act(() => {
      vi.advanceTimersByTime(reconnectDelayMs(0));
    });
    expect(sockets).toHaveLength(2);

    act(() => {
      sockets[1].open();
    });
    expect(result.current.connected).toBe(true);
    expect(sockets[1].sent).toContain(
      JSON.stringify({ type: "command", action: "episode_extra_params_get" }),
    );
    expect(sockets[1].sent).toContain(
      JSON.stringify({ type: "command", action: "dataloop_config_get" }),
    );
  });

  it("tracks episode extra params state messages", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", { websocketFactory: factory }),
    );

    act(() => {
      sockets[0].open();
      sockets[0].emitMessage(
        JSON.stringify({
          ok: true,
          type: "episode_extra_params_state",
          revision: 4,
          params: { person_id: 1 },
          persisted: true,
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.episodeExtraParams).toEqual({
      ok: true,
      type: "episode_extra_params_state",
      revision: 4,
      params: { person_id: 1 },
      persisted: true,
    });
    expect(result.current.episodeExtraParamsError).toBeNull();
  });

  it("receives group telemetry without sending commands and clears it on disconnect", () => {
    vi.useFakeTimers();
    const {sockets, factory}=createFakeWebSocketFactory();
    const {result}=renderHook(()=>useControlSocket("ws://localhost/control", {websocketFactory:factory,mode:"observe"}));
    const group={type:"teleop_status",group_id:"dual",timestamp_us:Date.now()*1000,phase:"stable",target_mode:"disabled",members:[{id:"piper_left/arm",mode:"disabled"}],following_permitted:false,can_toggle:true,toggle_disabled_following:true,blockers:["not_command_following"]};
    act(()=>{sockets[0].open();sockets[0].emitMessage(JSON.stringify(group));vi.advanceTimersByTime(20);});
    expect(result.current.teleopStatus).toEqual([group]);
    expect(sockets[0].sent).toEqual([]);
    act(()=>sockets[0].close());
    expect(result.current.teleopStatus).toEqual([]);
  });

  it("tracks episode lifecycle event messages", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", { websocketFactory: factory }),
    );

    act(() => {
      sockets[0].open();
      sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_ready",
          episode_index: 9,
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.latestEpisodeLifecycle).toEqual({
      type: "episode_ready",
      episode_index: 9,
    });

    act(() => {
      sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_stored",
          episode_index: 9,
          output_path: "/data/output/episode_000009",
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.latestEpisodeLifecycle).toEqual({
      type: "episode_stored",
      episode_index: 9,
      output_path: "/data/output/episode_000009",
    });
  });

  it("invalidates stale stored receipt when episode_count drops after an undo", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", { websocketFactory: factory }),
    );

    act(() => {
      sockets[0].open();
      sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_status",
          state: "idle",
          episode_count: 6,
          elapsed_ms: 0,
        }),
      );
      sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_stored",
          episode_index: 9,
          dataset_episode_index: 5,
          output_path: "/data/output",
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });
    expect(result.current.latestEpisodeLifecycle).toEqual({
      type: "episode_stored",
      episode_index: 9,
      dataset_episode_index: 5,
      output_path: "/data/output",
    });

    act(() => {
      sockets[0].emitMessage(
        JSON.stringify({
          type: "episode_status",
          state: "idle",
          episode_count: 5,
          elapsed_ms: 0,
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.latestEpisodeLifecycle).toEqual({
      type: "episode_undone",
      dataset_episode_index: 5,
    });
  });

  it("tracks dataloop config state messages", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", { websocketFactory: factory }),
    );

    act(() => {
      sockets[0].open();
      sockets[0].emitMessage(
        JSON.stringify({
          type: "dataloop_config_state",
          enabled: true,
          revision: 4,
          host: "https://dl.example",
          project_id: "p1",
          access_key_present: true,
          access_key_hint: "****1234",
          network_status: "ok",
          auth_status: "ok",
          persisted: true,
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.dataloopConfig).toEqual({
      type: "dataloop_config_state",
      enabled: true,
      revision: 4,
      host: "https://dl.example",
      project_id: "p1",
      access_key_present: true,
      access_key_hint: "****1234",
      network_status: "ok",
      auth_status: "ok",
      persisted: true,
    });
    expect(result.current.dataloopConfigError).toBeNull();
  });

  it("tracks setup state without collect bootstraps in setup mode", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const { result } = renderHook(() =>
      useControlSocket("ws://127.0.0.1:9091", {
        websocketFactory: factory,
        mode: "setup",
      }),
    );

    act(() => {
      sockets[0].open();
    });

    expect(sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "setup_get_state" }),
    );
    expect(sockets[0].sent).not.toContain(
      JSON.stringify({ type: "command", action: "episode_extra_params_get" }),
    );
    expect(sockets[0].sent).not.toContain(
      JSON.stringify({ type: "command", action: "dataloop_config_get" }),
    );

    act(() => {
      sockets[0].emitMessage(
        JSON.stringify({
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
        }),
      );
    });
    await act(async () => {
      await vi.advanceTimersByTimeAsync(16);
    });

    expect(result.current.setupState?.step).toBe("devices");
    expect(result.current.setupState?.config.project_name).toBe("demo");
  });
});

describe("usePreviewSocket", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("reconnects and requests stream info on every open", () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const options = {
      websocketFactory: factory,
      objectUrlFactory: () => "blob:mock",
      revokeObjectUrl: vi.fn(),
    };

    const { result } = renderHook(() =>
      usePreviewSocket("ws://127.0.0.1:19090", options),
    );

    expect(sockets).toHaveLength(1);
    act(() => {
      sockets[0].open();
    });
    expect(result.current.connected).toBe(true);
    expect(sockets[0].sent).toContain(
      JSON.stringify({ type: "command", action: "get_stream_info" }),
    );

    act(() => {
      sockets[0].close();
    });
    expect(result.current.connected).toBe(false);

    act(() => {
      vi.advanceTimersByTime(reconnectDelayMs(0));
    });
    expect(sockets).toHaveLength(2);

    act(() => {
      sockets[1].open();
    });
    expect(result.current.connected).toBe(true);
    expect(sockets[1].sent).toContain(
      JSON.stringify({ type: "command", action: "get_stream_info" }),
    );
  });

  it("reconfigures the decoder after a sequence gap and the next keyframe", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const decoder = new FakeDecoderRegistry();
    const options = {
      websocketFactory: factory,
      objectUrlFactory: () => "blob:mock",
      revokeObjectUrl: vi.fn(),
      decoderRegistryFactory: () => decoder,
    };

    renderHook(() => usePreviewSocket("ws://127.0.0.1:19090", options));

    act(() => {
      sockets[0].open();
    });
    await act(async () => {
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 1,
          isKeyframe: true,
        }),
      );
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 2,
          isKeyframe: false,
        }),
      );
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 5,
          isKeyframe: false,
        }),
      );
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 6,
          isKeyframe: false,
        }),
      );
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 7,
          isKeyframe: true,
        }),
      );
      await Promise.resolve();
    });

    expect(decoder.configureCalls).toHaveLength(2);
    expect(decoder.configureCalls[0].name).toBe("cam/color");
    expect(decoder.configureCalls[1].name).toBe("cam/color");
    expect(decoder.decodeCalls.map((call) => call.isKeyframe)).toEqual([
      true,
      false,
      true,
    ]);
    expect(decoder.closedNames).toContain("cam/color");
  });

  it("reconfigures the decoder after a VideoDecoder error and the next keyframe", async () => {
    vi.useFakeTimers();
    const { sockets, factory } = createFakeWebSocketFactory();
    const decoder = new FakeDecoderRegistry();
    const options = {
      websocketFactory: factory,
      objectUrlFactory: () => "blob:mock",
      revokeObjectUrl: vi.fn(),
      decoderRegistryFactory: () => decoder,
    };

    renderHook(() => usePreviewSocket("ws://127.0.0.1:19090", options));

    act(() => {
      sockets[0].open();
    });
    await act(async () => {
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 1,
          isKeyframe: true,
        }),
      );
      await Promise.resolve();
    });
    decoder.simulateDecoderError("cam/color");
    await act(async () => {
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 2,
          isKeyframe: false,
        }),
      );
      sockets[0].emitMessage(
        buildEncodedPacketBuffer({
          name: "cam/color",
          sequence: 3,
          isKeyframe: true,
        }),
      );
      await Promise.resolve();
    });

    expect(decoder.configureCalls).toHaveLength(2);
    expect(decoder.decodeCalls.map((call) => call.isKeyframe)).toEqual([
      true,
      true,
    ]);
  });

  it("does not connect while inactive", () => {
    const { sockets, factory } = createFakeWebSocketFactory();

    renderHook(() =>
      usePreviewSocket("ws://127.0.0.1:19090", {
        websocketFactory: factory,
        active: false,
        objectUrlFactory: () => "blob:mock",
        revokeObjectUrl: vi.fn(),
      }),
    );

    expect(sockets).toHaveLength(0);
  });
});

describe("tactile physical layout", () => {
  it("retains PaXini S1610 acquisition order together with recorded XYZ", () => {
    const x = [
      -4.47, -4.47, -4.47, -4.47, -4.47,
      -2.54, -2.54, -2.5, -2.5, -2.5,
      0, 0, 0, 0, 0,
      2.5, 2.5, 2.5, 2.54, 2.54,
      4.47, 4.47, 4.47, 4.47, 4.47,
    ];
    const y = [
      0.76, 4.28, 7.8, 11.32, 14.84,
      1.41, 14.19, 4.28, 11.32, 7.8,
      14.0, 11.32, 7.8, 4.28, 1.6,
      7.8, 11.32, 4.28, 14.19, 1.41,
      14.84, 11.32, 7.8, 4.28, 0.76,
    ];
    const points = x.flatMap((xValue, index) => [
      xValue,
      y[index],
      0,
      0,
      0,
      index + 1,
    ]);
    const message: SensorTactileMessage = {
      type: "sensor_state",
      kind: "tactile",
      name: "paxini/tactile_left",
      timestamp_us: 123,
      sample_index: 4,
      rows: 5,
      cols: 5,
      points,
    };
    const channels = new Map<string, AggregatedSensorChannel>();

    applySensorStateSample(channels, message);

    const channel = channels.get(message.name);
    expect(channel?.kind).toBe("tactile");
    if (!channel || channel.kind !== "tactile") return;
    expect(channel.points.map((point) => point.magnitude)).toEqual(
      Array.from({ length: 25 }, (_, index) => index + 1),
    );
    expect(channel.points.map((point) => point.sourceIndex)).toEqual(
      Array.from({ length: 25 }, (_, index) => index),
    );
    expect(channel.points.map((point) => point.position[0])).toEqual(x);
    expect(channel.points.map((point) => point.position[1])).toEqual(y);
    expect(sharedTactileScaleMax(channels.values())).toBe(25);
  });

  it("keeps acquisition order when XYZ cannot form the declared grid", () => {
    const message: SensorTactileMessage = {
      type: "sensor_state",
      kind: "tactile",
      name: "unstructured/tactile",
      timestamp_us: 124,
      sample_index: 5,
      rows: 2,
      cols: 2,
      points: [
        0, 0, 0, 0, 0, 1,
        0, 1, 0, 0, 0, 2,
        0, 2, 0, 0, 0, 3,
        0, 3, 0, 0, 0, 4,
      ],
    };
    const channels = new Map<string, AggregatedSensorChannel>();

    applySensorStateSample(channels, message);

    const channel = channels.get(message.name);
    expect(channel?.kind).toBe("tactile");
    if (!channel || channel.kind !== "tactile") return;
    expect(channel.points.map((point) => point.magnitude)).toEqual([1, 2, 3, 4]);
    expect(channel.points.map((point) => point.sourceIndex)).toEqual([0, 1, 2, 3]);
  });
});
