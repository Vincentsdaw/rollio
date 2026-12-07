import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  encodeDataloopConfigCheck,
  encodeDataloopConfigGet,
  encodeEpisodeExtraParamsGet,
  encodeCommand,
  encodeSetupCommand,
  parseBinaryMessage,
  parseJsonMessage,
  type DataloopConfigErrorMessage,
  type DataloopConfigStateMessage,
  type EpisodeExtraParamsErrorMessage,
  type EpisodeExtraParamsStateMessage,
  type EpisodeLifecycleMessage,
  type EpisodeStatusMessage,
  type TeleopStatusMessage,
  type RobotStateKind,
  type RobotStateMessage,
  type SensorImuMessage,
  type SensorTactileMessage,
  type StreamInfoMessage,
  type SetupStateMessage,
} from "./protocol";
import {
  incrementGauge,
  nowMs,
  recordTiming,
  setGauge,
} from "./debug-metrics";
import {
  PreviewDecoderRegistry,
  type DecodedFrame,
  type DecoderRegistry,
} from "./preview-decoder";

/**
 * Tagged union emitted from `usePreviewSocket`. Two payload kinds:
 *
 * * `"jpeg"` — JPEG output mode. The legacy `<img src={objectUrl}>`
 *   render path consumes this verbatim.
 * * `"video"` — encoded output mode (H.264 today). The `videoFrame`
 *   is the WebCodecs decoder's output and must be drawn into a
 *   `<canvas>` synchronously before the next replacement frame
 *   arrives — this socket layer takes ownership of `videoFrame.close()`
 *   when it replaces or evicts the entry.
 */
export interface JpegCameraFrame {
  kind: "jpeg";
  objectUrl: string;
  previewWidth: number;
  previewHeight: number;
  timestampNs: number;
  frameIndex: number;
  receivedAtWallTimeMs: number;
  sequence: number;
  jpegBytes: number;
}

export interface VideoCameraFrame {
  kind: "video";
  videoFrame: VideoFrame;
  width: number;
  height: number;
  /** Codec PTS in µs (relative to recording start). Not safe to
   *  compare against wall-clock — use `sourceTimestampUs` for that. */
  timestampUs: number;
  /** Camera capture wall-clock µs since UNIX epoch. Compare with
   *  `Date.now() * 1000` for a meaningful end-to-end latency. */
  sourceTimestampUs: number;
  receivedAtWallTimeMs: number;
  sequence: number;
  payloadBytes: number;
  codecId: number;
}

export type CameraFrame = JpegCameraFrame | VideoCameraFrame;

/** A single state-kind sample retained for an aggregated robot channel. */
export interface RobotChannelSample {
  values: number[];
  valueMin: number[];
  valueMax: number[];
  timestampMs: number;
  numJoints: number;
}

/**
 * Per-channel snapshot built from the per-state-kind `robot_state` messages.
 * The UI renders one panel per `AggregatedRobotChannel` instead of one panel
 * per (channel, state_kind) pair so joint position / velocity / effort rows
 * for the same arm collapse into a single visual block.
 */
export interface AggregatedRobotChannel {
  name: string;
  states: Partial<Record<RobotStateKind, RobotChannelSample>>;
  /** Latest non-zero timestamp across all kinds; useful for sorting. */
  lastTimestampMs: number;
  endEffectorStatus?: RobotStateMessage["end_effector_status"];
  endEffectorFeedbackValid?: boolean;
}

/** Fixed-length ring buffer of recent IMU axes for the sparkline view. */
export const IMU_HISTORY_LENGTH = 120;

/** Aggregated IMU channel state. `axes` carries one ring buffer per axis
 *  (`[ax, ay, az, gx, gy, gz]`) so the panel can draw 6 independent
 *  sparklines without re-allocating per sample. */
export interface AggregatedImuChannel {
  kind: "imu";
  name: string;
  /** Most recent value per axis. */
  latest: number[];
  /** Per-axis ring buffer of the most recent `IMU_HISTORY_LENGTH` samples. */
  axes: number[][];
  lastTimestampUs: number;
  sampleCount: number;
}

/** One tactile taxel in vendor acquisition order. The UI uses the recorded
 * sensor-local XYZ coordinates for placement instead of reshaping this order. */
export interface AggregatedTactilePoint {
  sourceIndex: number;
  position: [number, number, number];
  magnitude: number;
}

/** Aggregated tactile channel state. `points` remains in vendor acquisition
 * order; each point's recorded X/Y determines its physical display position. */
export interface AggregatedTactileChannel {
  kind: "tactile";
  name: string;
  rows: number;
  cols: number;
  points: AggregatedTactilePoint[];
  maxMagnitude: number;
  historyMax: number;
  lastTimestampUs: number;
  sampleCount: number;
}

export type AggregatedSensorChannel =
  | AggregatedImuChannel
  | AggregatedTactileChannel;

/** One live scale shared by every tactile panel. This is the online analogue
 * of the offline review script's shared left/right episode-wide scale. */
export function sharedTactileScaleMax(
  channels: Iterable<AggregatedSensorChannel>,
): number {
  let maximum = 0;
  for (const channel of channels) {
    if (channel.kind === "tactile") {
      maximum = Math.max(maximum, channel.historyMax);
    }
  }
  return Math.max(maximum, 1e-6);
}

export interface ControlSocketState {
  teleopStatus: TeleopStatusMessage[];
  episodeStatus: EpisodeStatusMessage | null;
  latestEpisodeLifecycle: EpisodeLifecycleMessage | null;
  episodeExtraParams: EpisodeExtraParamsStateMessage | null;
  episodeExtraParamsError: EpisodeExtraParamsErrorMessage | null;
  dataloopConfig: DataloopConfigStateMessage | null;
  dataloopConfigError: DataloopConfigErrorMessage | null;
  setupState: SetupStateMessage | null;
  connected: boolean;
  send: (msg: string) => void;
}

export interface PreviewSocketState {
  frames: Map<string, CameraFrame>;
  robotChannels: Map<string, AggregatedRobotChannel>;
  sensorChannels: Map<string, AggregatedSensorChannel>;
  streamInfo: StreamInfoMessage | null;
  connected: boolean;
  send: (msg: string) => void;
}

export interface WebSocketLike extends EventTarget {
  binaryType: BinaryType;
  readyState: number;
  send(data: string): void;
  close(): void;
}

export type WebSocketFactory = (url: string) => WebSocketLike;

export interface UseControlSocketOptions {
  websocketFactory?: WebSocketFactory;
  mode?: "collect" | "setup" | "observe";
  active?: boolean;
}

export interface UsePreviewSocketOptions {
  websocketFactory?: WebSocketFactory;
  active?: boolean;
  objectUrlFactory?: (jpegData: Uint8Array) => string;
  revokeObjectUrl?: (url: string) => void;
  /** Factory for the WebCodecs decoder seam. Defaults to a fresh
   *  `PreviewDecoderRegistry`. Tests substitute a fake here to avoid
   *  needing the WebCodecs API in jsdom. */
  decoderRegistryFactory?: () => DecoderRegistry;
}

const WS_OPEN = 1;
const BATCH_INTERVAL_MS = 16;
const RECONNECT_DELAYS = [1000, 2000, 4000, 10000] as const;

export function reconnectDelayMs(attempt: number): number {
  return RECONNECT_DELAYS[Math.min(attempt, RECONNECT_DELAYS.length - 1)];
}

function defaultObjectUrlFactory(jpegData: Uint8Array): string {
  const buffer = new Uint8Array(jpegData).buffer;
  return URL.createObjectURL(new Blob([buffer], { type: "image/jpeg" }));
}

function defaultWebSocketFactory(url: string): WebSocketLike {
  return new WebSocket(url);
}

function defaultRevokeObjectUrl(url: string): void {
  URL.revokeObjectURL(url);
}

async function toArrayBuffer(data: unknown): Promise<ArrayBuffer | null> {
  if (data instanceof ArrayBuffer) {
    return data;
  }
  if (ArrayBuffer.isView(data)) {
    const view = data;
    const bytes = new Uint8Array(view.byteLength);
    bytes.set(new Uint8Array(view.buffer, view.byteOffset, view.byteLength));
    return bytes.buffer;
  }
  if (data instanceof Blob) {
    return await data.arrayBuffer();
  }
  return null;
}

function releaseFrame(
  frame: CameraFrame,
  revokeObjectUrl: (url: string) => void,
): void {
  if (frame.kind === "jpeg") {
    revokeObjectUrl(frame.objectUrl);
  } else {
    try {
      frame.videoFrame.close();
    } catch {
      /* a closed VideoFrame throws on second close; safe */
    }
  }
}

function revokeFrameUrls(
  frames: Map<string, CameraFrame>,
  revokeObjectUrl: (url: string) => void,
): void {
  for (const frame of frames.values()) {
    releaseFrame(frame, revokeObjectUrl);
  }
}

interface SocketHandlers {
  onOpen?: (ws: WebSocketLike) => void;
  onText?: (text: string) => void;
  onArrayBuffer?: (buffer: ArrayBuffer) => void;
  onConnectedChange?: (connected: boolean) => void;
}

interface UseReconnectOptions {
  websocketFactory: WebSocketFactory;
  binaryType: BinaryType;
  enabled: boolean;
  handlers: SocketHandlers;
}

function useReconnectingSocket(url: string, options: UseReconnectOptions) {
  const wsRef = useRef<WebSocketLike | null>(null);
  const reconnectAttemptRef = useRef(0);
  const reconnectTimerRef = useRef<number | null>(null);
  const mountedRef = useRef(true);

  const send = useCallback((msg: string) => {
    if (wsRef.current?.readyState === WS_OPEN) {
      wsRef.current.send(msg);
    }
  }, []);

  useEffect(() => {
    mountedRef.current = true;
    if (!options.enabled) {
      if (reconnectTimerRef.current != null) {
        window.clearTimeout(reconnectTimerRef.current);
        reconnectTimerRef.current = null;
      }
      mountedRef.current = false;
      if (wsRef.current) {
        wsRef.current.close();
        wsRef.current = null;
      }
      options.handlers.onConnectedChange?.(false);
      return () => {
        mountedRef.current = false;
      };
    }

    const factory = options.websocketFactory;
    const binaryType = options.binaryType;

    const scheduleReconnect = () => {
      if (!mountedRef.current) {
        return;
      }
      const attempt = reconnectAttemptRef.current;
      const delay = reconnectDelayMs(attempt);
      reconnectAttemptRef.current = attempt + 1;
      reconnectTimerRef.current = window.setTimeout(connect, delay);
    };

    const connect = () => {
      if (!mountedRef.current) {
        return;
      }

      const ws = factory(url);
      wsRef.current = ws;
      ws.binaryType = binaryType;

      const onOpen = () => {
        if (!mountedRef.current) return;
        reconnectAttemptRef.current = 0;
        options.handlers.onConnectedChange?.(true);
        options.handlers.onOpen?.(ws);
      };

      const onMessage = (event: Event) => {
        if (!mountedRef.current) return;
        const messageEvent = event as MessageEvent<unknown>;
        if (typeof messageEvent.data === "string") {
          options.handlers.onText?.(messageEvent.data);
          return;
        }
        void (async () => {
          const buffer = await toArrayBuffer(messageEvent.data);
          if (!buffer || !mountedRef.current) return;
          options.handlers.onArrayBuffer?.(buffer);
        })();
      };

      const onClose = () => {
        if (!mountedRef.current) return;
        options.handlers.onConnectedChange?.(false);
        wsRef.current = null;
        scheduleReconnect();
      };

      const onError = () => {
        // close handler drives reconnect behavior
      };

      ws.addEventListener("open", onOpen);
      ws.addEventListener("message", onMessage);
      ws.addEventListener("close", onClose);
      ws.addEventListener("error", onError);
    };

    connect();

    return () => {
      mountedRef.current = false;
      if (reconnectTimerRef.current != null) {
        window.clearTimeout(reconnectTimerRef.current);
      }
      if (wsRef.current) {
        wsRef.current.close();
        wsRef.current = null;
      }
    };
  }, [
    options.binaryType,
    options.enabled,
    options.handlers,
    options.websocketFactory,
    url,
  ]);

  return { send };
}

// ---------------------------------------------------------------------------
// Control socket — episode status + episode commands.
// ---------------------------------------------------------------------------

export function useControlSocket(
  url: string,
  options: UseControlSocketOptions = {},
): ControlSocketState {
  const websocketFactory = options.websocketFactory ?? defaultWebSocketFactory;
  const mode = options.mode ?? "collect";

  const [connected, setConnected] = useState(false);
  const [teleopStatus, setTeleopStatus] = useState<TeleopStatusMessage[]>([]);
  const teleopStatusRef = useRef(new Map<string, TeleopStatusMessage>());
  const [episodeStatus, setEpisodeStatus] = useState<EpisodeStatusMessage | null>(
    null,
  );
  const [latestEpisodeLifecycle, setLatestEpisodeLifecycle] =
    useState<EpisodeLifecycleMessage | null>(null);
  const [episodeExtraParams, setEpisodeExtraParams] =
    useState<EpisodeExtraParamsStateMessage | null>(null);
  const [episodeExtraParamsError, setEpisodeExtraParamsError] =
    useState<EpisodeExtraParamsErrorMessage | null>(null);
  const [dataloopConfig, setDataloopConfig] =
    useState<DataloopConfigStateMessage | null>(null);
  const [dataloopConfigError, setDataloopConfigError] =
    useState<DataloopConfigErrorMessage | null>(null);
  const [setupState, setSetupState] = useState<SetupStateMessage | null>(null);

  const episodeStatusRef = useRef<EpisodeStatusMessage | null>(null);
  const previousEpisodeCountRef = useRef<number | null>(null);
  const latestEpisodeLifecycleRef =
    useRef<EpisodeLifecycleMessage | null>(null);
  const episodeExtraParamsRef = useRef<EpisodeExtraParamsStateMessage | null>(null);
  const episodeExtraParamsErrorRef =
    useRef<EpisodeExtraParamsErrorMessage | null>(null);
  const dataloopConfigRef = useRef<DataloopConfigStateMessage | null>(null);
  const dataloopConfigErrorRef = useRef<DataloopConfigErrorMessage | null>(null);
  const setupStateRef = useRef<SetupStateMessage | null>(null);
  const dirtyRef = useRef(false);

  const handlers = useMemo<SocketHandlers>(() => ({
    onOpen: (ws) => {
      if (mode === "observe") return;
      if (mode === "setup") {
        ws.send(encodeSetupCommand("setup_get_state"));
      } else {
        ws.send(encodeEpisodeExtraParamsGet());
        ws.send(encodeDataloopConfigGet());
        ws.send(encodeDataloopConfigCheck());
      }
    },
    onConnectedChange: (value) => {
      if (value) {
        setGauge("ws.control.connected", "Connected");
      } else {
        setGauge("ws.control.connected", "Disconnected");
        // Reconnection must wait for fresh broadcasts, not revive an old recording/save state.
        teleopStatusRef.current.clear();
        setTeleopStatus([]);
        episodeStatusRef.current = null;
        previousEpisodeCountRef.current = null;
        latestEpisodeLifecycleRef.current = null;
        setEpisodeStatus(null);
        setLatestEpisodeLifecycle(null);

        setGauge("ws.episode_status", "Unavailable");
        setGauge("ws.episode_extra_params", "Unavailable");
        setGauge("ws.dataloop_config", "Unavailable");
        setGauge("ws.setup_state", "Unavailable");
      }
      setConnected(value);
    },
    onText: (text) => {
      const parseStartMs = nowMs();
      const msg = parseJsonMessage(text);
      recordTiming("ws.control.parse", nowMs() - parseStartMs);
      if (msg?.type === "teleop_status") {
        teleopStatusRef.current.set(msg.group_id, msg);
        dirtyRef.current = true;
      } else if (msg?.type === "episode_status") {
        const previousCount = previousEpisodeCountRef.current;
        const latestLifecycle = latestEpisodeLifecycleRef.current;
        const undoneFromCount =
          previousCount !== null && msg.episode_count < previousCount;
        const undoneFromStored =
          latestLifecycle?.type === "episode_stored" &&
          latestLifecycle.dataset_episode_index !== undefined &&
          msg.episode_count <= latestLifecycle.dataset_episode_index;
        if (undoneFromCount || undoneFromStored) {
          latestEpisodeLifecycleRef.current = {
            type: "episode_undone",
            dataset_episode_index: msg.episode_count,
          };
          setGauge("ws.episode_lifecycle", "undone");
          setGauge("ws.episode_lifecycle_index", msg.episode_count);
        }
        previousEpisodeCountRef.current = msg.episode_count;
        episodeStatusRef.current = msg;
        dirtyRef.current = true;
        setGauge("ws.episode_status", msg.state);
        setGauge("ws.episode_count", msg.episode_count);
        setGauge("ws.episode_elapsed_ms", msg.elapsed_ms);
      } else if (msg?.type === "episode_ready") {
        latestEpisodeLifecycleRef.current = msg;
        dirtyRef.current = true;
        setGauge("ws.episode_lifecycle", "ready");
        setGauge("ws.episode_lifecycle_index", msg.episode_index);
      } else if (msg?.type === "episode_stored") {
        latestEpisodeLifecycleRef.current = msg;
        dirtyRef.current = true;
        setGauge("ws.episode_lifecycle", "stored");
        setGauge(
          "ws.episode_lifecycle_index",
          msg.dataset_episode_index ?? msg.episode_index,
        );
        setGauge("ws.episode_output_path", msg.output_path);
      } else if (msg?.type === "episode_kept" || msg?.type === "episode_discarded") {
        latestEpisodeLifecycleRef.current = msg;
        dirtyRef.current = true;
        setGauge("ws.episode_lifecycle", msg.type === "episode_kept" ? "saving" : "discarded");
        setGauge("ws.episode_lifecycle_index", msg.episode_index);
      } else if (msg?.type === "episode_extra_params_state") {
        episodeExtraParamsRef.current = msg;
        episodeExtraParamsErrorRef.current = null;
        dirtyRef.current = true;
        setGauge("ws.episode_extra_params", `rev ${msg.revision}`);
        setGauge("ws.episode_extra_params_keys", Object.keys(msg.params).length);
      } else if (msg?.type === "episode_extra_params_error") {
        episodeExtraParamsErrorRef.current = msg;
        if (typeof msg.revision === "number" && msg.params != null) {
          episodeExtraParamsRef.current = {
            ok: true,
            type: "episode_extra_params_state",
            revision: msg.revision,
            params: msg.params,
            persisted: true,
          };
        }
        dirtyRef.current = true;
        setGauge("ws.episode_extra_params", "Error");
      } else if (msg?.type === "dataloop_config_state") {
        dataloopConfigRef.current = msg;
        dataloopConfigErrorRef.current = null;
        dirtyRef.current = true;
        setGauge(
          "ws.dataloop_config",
          msg.enabled ? `rev ${msg.revision}` : "Disabled",
        );
        setGauge("ws.dataloop_auth", msg.auth_status);
      } else if (msg?.type === "dataloop_config_error") {
        dataloopConfigErrorRef.current = msg;
        if (typeof msg.revision === "number") {
          dataloopConfigRef.current = {
            type: "dataloop_config_state",
            enabled: msg.enabled,
            revision: msg.revision,
            host: msg.host ?? "",
            project_id: msg.project_id ?? "",
            access_key_present: msg.access_key_present ?? false,
            access_key_hint: msg.access_key_hint ?? null,
            network_status: msg.network_status ?? "unknown",
            network_message: msg.network_message,
            auth_status: msg.auth_status ?? "unknown",
            auth_message: msg.auth_message,
            persisted: msg.persisted ?? false,
          };
        }
        dirtyRef.current = true;
        setGauge("ws.dataloop_config", "Error");
      } else if (msg?.type === "setup_state") {
        setupStateRef.current = msg;
        dirtyRef.current = true;
        setGauge("ws.setup_state", msg.status);
        setGauge("ws.setup_step", msg.step);
        setGauge("ws.setup_step_index", msg.step_index);
      }
    },
  }), [mode]);

  const { send } = useReconnectingSocket(url, {
    websocketFactory,
    binaryType: "arraybuffer",
    enabled: options.active ?? true,
    handlers,
  });

  useEffect(() => {
    setGauge("ws.control.connected", "Disconnected");
    const flushInterval = window.setInterval(() => {
      if (!dirtyRef.current) return;
      dirtyRef.current = false;
      setTeleopStatus([...teleopStatusRef.current.values()]);
      setEpisodeStatus(episodeStatusRef.current);
      setLatestEpisodeLifecycle(latestEpisodeLifecycleRef.current);
      setEpisodeExtraParams(episodeExtraParamsRef.current);
      setEpisodeExtraParamsError(episodeExtraParamsErrorRef.current);
      setDataloopConfig(dataloopConfigRef.current);
      setDataloopConfigError(dataloopConfigErrorRef.current);
      setSetupState(setupStateRef.current);
    }, BATCH_INTERVAL_MS);
    return () => window.clearInterval(flushInterval);
  }, []);

  useEffect(() => {
    if (!connected || mode !== "setup") {
      return;
    }
    const interval = window.setInterval(() => {
      send(encodeSetupCommand("setup_get_state"));
    }, 1000);
    return () => {
      window.clearInterval(interval);
    };
  }, [connected, mode, send]);

  return {
    teleopStatus,
    episodeStatus,
    latestEpisodeLifecycle,
    episodeExtraParams,
    episodeExtraParamsError,
    dataloopConfig,
    dataloopConfigError,
    setupState,
    connected,
    send,
  };
}

// ---------------------------------------------------------------------------
// Preview socket — camera frames + robot state + set_preview_size.
// ---------------------------------------------------------------------------

export function usePreviewSocket(
  url: string,
  options: UsePreviewSocketOptions = {},
): PreviewSocketState {
  const websocketFactory = options.websocketFactory ?? defaultWebSocketFactory;
  const active = options.active ?? true;
  const objectUrlFactory = options.objectUrlFactory ?? defaultObjectUrlFactory;
  const revokeObjectUrl = options.revokeObjectUrl ?? defaultRevokeObjectUrl;
  const decoderRegistryFactory =
    options.decoderRegistryFactory ?? (() => new PreviewDecoderRegistry());

  const [connected, setConnected] = useState(false);
  const [frames, setFrames] = useState<Map<string, CameraFrame>>(() => new Map());
  const [robotChannels, setRobotChannels] = useState<
    Map<string, AggregatedRobotChannel>
  >(() => new Map());
  const [sensorChannels, setSensorChannels] = useState<
    Map<string, AggregatedSensorChannel>
  >(() => new Map());
  const [streamInfo, setStreamInfo] = useState<StreamInfoMessage | null>(null);

  const framesRef = useRef<Map<string, CameraFrame>>(new Map());
  const robotChannelsRef = useRef<Map<string, AggregatedRobotChannel>>(new Map());
  const sensorChannelsRef = useRef<Map<string, AggregatedSensorChannel>>(new Map());
  const streamInfoRef = useRef<StreamInfoMessage | null>(null);
  const dirtyRef = useRef(false);
  const frameSequenceRef = useRef(0);
  const wsRef = useRef<WebSocketLike | null>(null);
  const inactivePreviewClearedRef = useRef(false);
  // Per-camera codec id for the currently-configured encoded preview
  // session. Used in the meta line and in tests; populated on the
  // first keyframe per camera, cleared on socket flap.
  const encodedCodecRef = useRef<Map<string, number>>(new Map());

  // Per-camera "configuration key" `codecId@WxH`. The frontend's
  // WebCodecs decoder is auto-configured from the first keyframe (the
  // payload's inline SPS/PPS supplies the codec string); we re-call
  // `configure()` when the key changes (e.g. `set_preview_size`
  // restarts the session at new dims) or when the stream needs to
  // resync after a packet drop / decoder error. Tracked here, not in
  // the decoder registry, so the registry's interface stays narrow.
  const decoderConfigKeyRef = useRef<Map<string, string>>(new Map());
  // Monotonic per-camera packet sequence from the visualizer. Gaps
  // mean the lossy preview path dropped one or more packets — often a
  // keyframe — and the WebCodecs decoder must be rebuilt from the
  // next keyframe rather than fed orphan delta AUs.
  const lastPacketSequenceRef = useRef<Map<string, number>>(new Map());
  const decoderAwaitingKeyframeRef = useRef<Map<string, boolean>>(new Map());

  // The decoder registry is re-created on each mount (the factory
  // closure also lets tests substitute a fake). Stored in a ref so
  // the long-lived `handlers` closure can reach it without a
  // re-render on registry replacement.
  const decoderRegistryRef = useRef<DecoderRegistry | null>(null);
  if (decoderRegistryRef.current === null) {
    decoderRegistryRef.current = decoderRegistryFactory();
  }

  const onDecodedFrame = useCallback(
    (decoded: DecodedFrame) => {
      const codecId = encodedCodecRef.current.get(decoded.name) ?? 0;
      const previous = framesRef.current.get(decoded.name);
      if (previous) {
        releaseFrame(previous, revokeObjectUrl);
      }
      const receivedAtWallTimeMs = decoded.receivedAtWallTimeMs;
      const sequence = ++frameSequenceRef.current;
      framesRef.current.set(decoded.name, {
        kind: "video",
        videoFrame: decoded.videoFrame,
        width: decoded.width,
        height: decoded.height,
        timestampUs: decoded.timestampUs,
        sourceTimestampUs: decoded.sourceTimestampUs,
        receivedAtWallTimeMs,
        sequence,
        // Bytes-per-decoded-frame metric is best-effort and lives at
        // packet receive time (see `onArrayBuffer`); the canvas tile
        // shows the most recent payload size, not the per-frame size
        // (which is meaningless after decode).
        payloadBytes:
          (previous?.kind === "video" ? previous.payloadBytes : 0) ?? 0,
        codecId,
      });
      dirtyRef.current = true;
      incrementGauge("ui.frames_presented_total");
      incrementGauge(`ui.frames_presented_total.${decoded.name}`);
      setGauge(
        `ui.preview_resolution.${decoded.name}`,
        `${decoded.width}x${decoded.height}`,
      );
      // True end-to-end latency from camera capture to decoded frame.
      // `sourceTimestampUs` is unix-epoch µs from the encoder header
      // (propagated through `EncodedPacketHeader.source_timestamp_us`),
      // so this stays in the same time base as `Date.now()`.
      const decodeLatencyMs = Math.max(
        0,
        receivedAtWallTimeMs - decoded.sourceTimestampUs / 1_000,
      );
      setGauge(`ui.video_decode_latency_ms.${decoded.name}`, decodeLatencyMs);
    },
    [revokeObjectUrl],
  );

  const handlers = useMemo<SocketHandlers>(() => ({
    onOpen: (ws) => {
      wsRef.current = ws;
      ws.send(encodeCommand("get_stream_info"));
    },
    onConnectedChange: (value) => {
      if (value) {
        setGauge("ws.preview.connected", "Connected");
      } else {
        setGauge("ws.preview.connected", "Disconnected");
        setGauge("ws.stream_info_status", "Unavailable");
        // Drop any cached preview-plane state when the socket flaps so the
        // UI doesn't show stale frames or robot positions. Also tear
        // down every decoder so a reconnect rebuilds them from the
        // first keyframe of the new session.
        revokeFrameUrls(framesRef.current, revokeObjectUrl);
        framesRef.current.clear();
        robotChannelsRef.current.clear();
        sensorChannelsRef.current.clear();
        streamInfoRef.current = null;
        encodedCodecRef.current.clear();
        decoderConfigKeyRef.current.clear();
        lastPacketSequenceRef.current.clear();
        decoderAwaitingKeyframeRef.current.clear();
        decoderRegistryRef.current?.closeAll();
        frameSequenceRef.current = 0;
        dirtyRef.current = true;
        wsRef.current = null;
      }
      setConnected(value);
    },
    onText: (text) => {
      const parseStartMs = nowMs();
      const msg = parseJsonMessage(text);
      recordTiming("ws.parse.json", nowMs() - parseStartMs);
      if (msg?.type === "robot_state") {
        applyRobotStateSample(robotChannelsRef.current, msg);
        dirtyRef.current = true;
        incrementGauge("ws.robot_messages_total");
        setGauge("ws.robot_state_count", robotChannelsRef.current.size);
      } else if (msg?.type === "sensor_state") {
        applySensorStateSample(sensorChannelsRef.current, msg);
        dirtyRef.current = true;
        incrementGauge("ws.sensor_messages_total");
        setGauge("ws.sensor_state_count", sensorChannelsRef.current.size);
      } else if (msg?.type === "stream_info") {
        streamInfoRef.current = msg;
        seedChannelsFromStreamInfo(
          robotChannelsRef.current,
          sensorChannelsRef.current,
          msg,
        );
        dirtyRef.current = true;
        setGauge("ws.stream_info_status", "Ready");
        setGauge("ws.preview_output_mode", msg.preview_output_mode);
        setGauge(
          "ws.active_preview_size",
          `${msg.active_preview_width}x${msg.active_preview_height}`,
        );
        setGauge("ws.robot_state_count", robotChannelsRef.current.size);
        setGauge("ws.sensor_state_count", sensorChannelsRef.current.size);
      }
    },
    onArrayBuffer: (buffer) => {
      const parseStartMs = nowMs();
      const msg = parseBinaryMessage(buffer);
      recordTiming("ws.parse.binary", nowMs() - parseStartMs);
      if (!msg) return;

      if (msg.type === "encoded_packet") {
        incrementGauge(`ws.encoded_packets_total.${msg.name}`);
        // Mirror the JPEG-path bump so InfoPanel's `Frames: rx=` shows
        // a non-zero counter in encoded mode too. Without this, the
        // panel reads rx=0 forever even when packets are flowing,
        // which makes "no preview" debugging extremely misleading.
        incrementGauge("ws.frames_received_total");
        incrementGauge(`ws.frames_received_total.${msg.name}`);
        if (msg.isKeyframe) {
          incrementGauge(`ws.encoded_keyframes_total.${msg.name}`);
        }
        const lastSequence = lastPacketSequenceRef.current.get(msg.name);
        if (lastSequence !== undefined && msg.sequence !== lastSequence + 1) {
          // Preview is lossy under backpressure; a gap usually means a
          // dropped keyframe. Delta AUs after that cannot be decoded
          // until we rebuild the VideoDecoder from the next keyframe.
          decoderAwaitingKeyframeRef.current.set(msg.name, true);
          decoderRegistryRef.current?.close(msg.name);
          incrementGauge(`ws.encoded_sequence_gaps_total.${msg.name}`);
        }
        lastPacketSequenceRef.current.set(msg.name, msg.sequence);
        const awaitingKeyframe =
          decoderAwaitingKeyframeRef.current.get(msg.name) ?? false;

        // Stash the most-recent payload size in the live frame entry
        // for the canvas tile's meta line; the registry's onFrame
        // callback fires asynchronously after `decode`, so we update
        // here so the value is visible by the time a decoded frame
        // lands.
        const existing = framesRef.current.get(msg.name);
        if (existing && existing.kind === "video") {
          framesRef.current.set(msg.name, {
            ...existing,
            payloadBytes: msg.payload.byteLength,
          });
          dirtyRef.current = true;
        }
        setGauge(`ws.encoded_payload_bytes.${msg.name}`, msg.payload.byteLength);

        const markDecoderAwaitingKeyframe = () => {
          decoderAwaitingKeyframeRef.current.set(msg.name, true);
        };

        // Auto-configure the decoder on the first keyframe per camera
        // (or whenever the (codec, width, height) key changes — e.g.
        // a `set_preview_size` restarts the session at new dims — or
        // after a sequence gap / decoder error resync).
        // Keyframes carry inline SPS/PPS in their Annex B payload, so
        // we hand the payload itself as the "description" to
        // `configure`; `codecStringFor` parses SPS bytes to derive
        // `avc1.PPCCLL`.
        if (msg.isKeyframe) {
          const configKey = `${msg.codecId}@${msg.width}x${msg.height}`;
          const previousKey = decoderConfigKeyRef.current.get(msg.name);
          if (awaitingKeyframe || previousKey !== configKey) {
            decoderConfigKeyRef.current.set(msg.name, configKey);
            encodedCodecRef.current.set(msg.name, msg.codecId);
            setGauge(`ws.encoded_codec.${msg.name}`, msg.codecId);
            setGauge(`ws.encoded_codec_dims.${msg.name}`, `${msg.width}x${msg.height}`);
            incrementGauge(`ws.encoded_config_total.${msg.name}`);
            decoderRegistryRef.current?.configure(
              msg.name,
              msg.codecId,
              msg.payload,
              msg.width,
              msg.height,
              onDecodedFrame,
              markDecoderAwaitingKeyframe,
            );
            decoderAwaitingKeyframeRef.current.set(msg.name, false);
          }
        } else if (awaitingKeyframe) {
          incrementGauge(`ws.encoded_drops_awaiting_keyframe.${msg.name}`);
          return;
        }

        decoderRegistryRef.current?.decode(
          msg.name,
          msg.payload,
          msg.ptsUs,
          msg.sourceTimestampUs,
          msg.isKeyframe,
        );
        return;
      }

      const previous = framesRef.current.get(msg.name);
      if (previous) {
        releaseFrame(previous, revokeObjectUrl);
      }

      const receivedAtWallTimeMs = Date.now();
      const receiveLatencyMs = Math.max(
        0,
        receivedAtWallTimeMs - msg.timestampNs / 1_000_000,
      );
      const sequence = ++frameSequenceRef.current;
      const objectUrl = objectUrlFactory(msg.jpegData);

      framesRef.current.set(msg.name, {
        kind: "jpeg",
        objectUrl,
        previewWidth: msg.previewWidth,
        previewHeight: msg.previewHeight,
        timestampNs: msg.timestampNs,
        frameIndex: msg.frameIndex,
        receivedAtWallTimeMs,
        sequence,
        jpegBytes: msg.jpegData.byteLength,
      });
      dirtyRef.current = true;
      incrementGauge("ws.frames_received_total");
      incrementGauge(`ws.frames_received_total.${msg.name}`);
      setGauge("ws.frame_count", framesRef.current.size);
      setGauge(`ws.frame_latency_ms.${msg.name}`, receiveLatencyMs);
      setGauge(`ws.frame_index.${msg.name}`, msg.frameIndex);
      setGauge(`ws.jpeg_bytes.${msg.name}`, msg.jpegData.byteLength);
      recordTiming("ws.frame_latency.receive", receiveLatencyMs);
    },
  }), [objectUrlFactory, onDecodedFrame, revokeObjectUrl]);

  const { send } = useReconnectingSocket(url, {
    websocketFactory,
    binaryType: "arraybuffer",
    enabled: active,
    handlers,
  });

  useEffect(() => {
    if (active) {
      inactivePreviewClearedRef.current = false;
      return;
    }
    if (inactivePreviewClearedRef.current) {
      return;
    }
    inactivePreviewClearedRef.current = true;
    revokeFrameUrls(framesRef.current, revokeObjectUrl);
    framesRef.current.clear();
    robotChannelsRef.current.clear();
    sensorChannelsRef.current.clear();
    streamInfoRef.current = null;
    encodedCodecRef.current.clear();
    decoderConfigKeyRef.current.clear();
    lastPacketSequenceRef.current.clear();
    decoderAwaitingKeyframeRef.current.clear();
    decoderRegistryRef.current?.closeAll();
    frameSequenceRef.current = 0;
    setFrames(new Map());
    setRobotChannels(new Map());
    setSensorChannels(new Map());
    setStreamInfo(null);
    setConnected(false);
    setGauge("ws.preview.connected", "Disconnected");
    setGauge("ws.stream_info_status", "Unavailable");
    setGauge("ws.frames_received_total", 0);
    setGauge("ws.robot_messages_total", 0);
    setGauge("ws.sensor_messages_total", 0);
    setGauge("ws.frame_count", 0);
    setGauge("ws.robot_state_count", 0);
    setGauge("ws.sensor_state_count", 0);
  }, [active, revokeObjectUrl]);

  useEffect(() => {
    const frameCache = framesRef.current;
    const robotChannelCache = robotChannelsRef.current;
    const sensorChannelCache = sensorChannelsRef.current;
    const encodedCodecCache = encodedCodecRef.current;
    const decoderConfigKeyCache = decoderConfigKeyRef.current;
    const lastPacketSequenceCache = lastPacketSequenceRef.current;
    const decoderAwaitingKeyframeCache = decoderAwaitingKeyframeRef.current;

    setGauge("ws.preview.connected", "Disconnected");
    setGauge("ws.frames_received_total", 0);
    setGauge("ws.robot_messages_total", 0);
    setGauge("ws.sensor_messages_total", 0);
    setGauge("ws.frame_count", 0);
    setGauge("ws.robot_state_count", 0);
    setGauge("ws.sensor_state_count", 0);
    setGauge("ws.stream_info_status", "Unavailable");

    const flushInterval = window.setInterval(() => {
      if (!dirtyRef.current) return;
      const flushStartMs = nowMs();
      dirtyRef.current = false;
      setFrames(new Map(frameCache));
      setRobotChannels(new Map(robotChannelCache));
      setSensorChannels(new Map(sensorChannelCache));
      setStreamInfo(streamInfoRef.current);
      recordTiming("ws.flush", nowMs() - flushStartMs);
      setGauge("ws.frame_count", frameCache.size);
      setGauge("ws.robot_state_count", robotChannelCache.size);
      setGauge("ws.sensor_state_count", sensorChannelCache.size);
    }, BATCH_INTERVAL_MS);

    const streamInfoInterval = window.setInterval(() => {
      const ws = wsRef.current;
      if (ws?.readyState === WS_OPEN) {
        ws.send(encodeCommand("get_stream_info"));
      }
    }, 1000);

    return () => {
      window.clearInterval(flushInterval);
      window.clearInterval(streamInfoInterval);
      revokeFrameUrls(frameCache, revokeObjectUrl);
      frameCache.clear();
      robotChannelCache.clear();
      sensorChannelCache.clear();
      streamInfoRef.current = null;
      encodedCodecCache.clear();
      decoderConfigKeyCache.clear();
      lastPacketSequenceCache.clear();
      decoderAwaitingKeyframeCache.clear();
      decoderRegistryRef.current?.closeAll();
    };
  }, [revokeObjectUrl]);

  return { frames, robotChannels, sensorChannels, streamInfo, connected, send };
}

/**
 * Mutate `channels` in-place to merge a new per-state-kind sample.
 *
 * The visualizer emits one message per (channel, state_kind) pair, so we
 * accumulate all kinds belonging to the same channel id under a single
 * `AggregatedRobotChannel` entry. Old kinds for that channel are preserved
 * across updates (joint_position arriving doesn't drop the last
 * joint_velocity sample).
 */
export function applyRobotStateSample(
  channels: Map<string, AggregatedRobotChannel>,
  msg: RobotStateMessage,
): void {
  const existing = channels.get(msg.name);
  const sample: RobotChannelSample = {
    values: Array.isArray(msg.values) ? msg.values : [],
    valueMin: Array.isArray(msg.value_min) ? msg.value_min : [],
    valueMax: Array.isArray(msg.value_max) ? msg.value_max : [],
    timestampMs:
      typeof msg.timestamp_us === "number" ? Math.floor(msg.timestamp_us / 1_000) : 0,
    numJoints: typeof msg.num_joints === "number" ? msg.num_joints : 0,
  };
  const states: AggregatedRobotChannel["states"] = existing
    ? { ...existing.states }
    : {};
  states[msg.state_kind] = sample;
  channels.set(msg.name, {
    name: msg.name,
    states,
    lastTimestampMs: Math.max(existing?.lastTimestampMs ?? 0, sample.timestampMs),
    endEffectorStatus: msg.end_effector_status ?? existing?.endEffectorStatus,
    endEffectorFeedbackValid:
      msg.end_effector_feedback_valid ?? existing?.endEffectorFeedbackValid,
  });
}

/**
 * Pre-populate robot/sensor channel maps from `stream_info` so panels render
 * with empty placeholders before any data arrives. Without this, the UI looks
 * dead whenever the upstream Cora/DDS bus is silent — visually
 * indistinguishable from a broken visualizer.
 *
 * Existing entries (already populated by an earlier message) are left intact.
 */
export function seedChannelsFromStreamInfo(
  robotChannels: Map<string, AggregatedRobotChannel>,
  sensorChannels: Map<string, AggregatedSensorChannel>,
  info: StreamInfoMessage,
): void {
  for (const name of info.robots ?? []) {
    if (!robotChannels.has(name)) {
      robotChannels.set(name, {
        name,
        states: {},
        lastTimestampMs: 0,
      });
    }
  }
  for (const sensor of info.sensors ?? []) {
    if (sensorChannels.has(sensor.name)) continue;
    if (sensor.kind === "tactile") {
      const rows =
        typeof sensor.tactile_rows === "number" && sensor.tactile_rows > 0
          ? sensor.tactile_rows
          : 1;
      const cols =
        typeof sensor.tactile_cols === "number" && sensor.tactile_cols > 0
          ? sensor.tactile_cols
          : 1;
      sensorChannels.set(sensor.name, {
        kind: "tactile",
        name: sensor.name,
        rows,
        cols,
        points: [],
        maxMagnitude: 0,
        historyMax: 0,
        lastTimestampUs: 0,
        sampleCount: 0,
      });
    } else if (sensor.kind === "imu") {
      sensorChannels.set(sensor.name, {
        kind: "imu",
        name: sensor.name,
        latest: [0, 0, 0, 0, 0, 0],
        axes: [[], [], [], [], [], []],
        lastTimestampUs: 0,
        sampleCount: 0,
      });
    }
  }
}

/** A live stream has no complete episode from which to calculate the offline
 * renderer's 99.5th percentile. This decaying peak keeps the shared scale
 * stable while allowing it to recover after a strong contact. */
const TACTILE_HISTORY_DECAY = 0.97;

/**
 * Merge a new `sensor_state` sample into the per-channel aggregate map.
 *
 * IMU samples slot into a 6-axis ring buffer for the sparkline view;
 * tactile samples retain their vendor order and recorded XYZ coordinates.
 */
export function applySensorStateSample(
  channels: Map<string, AggregatedSensorChannel>,
  msg: SensorImuMessage | SensorTactileMessage,
): void {
  if (msg.kind === "imu_accel" || msg.kind === "imu_gyro") {
    const existing = channels.get(msg.name);
    const existingImu =
      existing && existing.kind === "imu" ? existing : null;
    const axes: number[][] = existingImu
      ? existingImu.axes.map((axis) => axis.slice())
      : Array.from({ length: 6 }, () => []);
    const latest = existingImu ? existingImu.latest.slice(0, 6) : [0, 0, 0, 0, 0, 0];
    while (latest.length < 6) latest.push(0);
    const values = Array.isArray(msg.values) ? msg.values : [];
    const offset = msg.kind === "imu_accel" ? 0 : 3;
    for (let i = 0; i < 3; i++) {
      const raw = Number(values[i] ?? 0);
      const value = Number.isFinite(raw) ? raw : 0;
      const axisIndex = offset + i;
      const axis = axes[axisIndex] ?? [];
      axis.push(value);
      if (axis.length > IMU_HISTORY_LENGTH) {
        axis.splice(0, axis.length - IMU_HISTORY_LENGTH);
      }
      axes[axisIndex] = axis;
      latest[axisIndex] = value;
    }
    channels.set(msg.name, {
      kind: "imu",
      name: msg.name,
      latest,
      axes,
      lastTimestampUs: typeof msg.timestamp_us === "number" ? msg.timestamp_us : 0,
      sampleCount: (existingImu?.sampleCount ?? 0) + 1,
    });
    return;
  }
  // tactile
  if (msg.kind !== "tactile") return;
  const existing = channels.get(msg.name);
  const existingTactile =
    existing && existing.kind === "tactile" ? existing : null;
  const cellCount = (msg.rows ?? 0) * (msg.cols ?? 0);
  const values = Array.isArray(msg.points)
    ? msg.points.map((v) => (Number.isFinite(v) ? Number(v) : 0))
    : [];
  const points: AggregatedTactilePoint[] = [];
  let frameMax = 0;
  for (let i = 0; i < cellCount; i++) {
    const base = i * 6;
    if (base + 5 >= values.length) break;
    const fx = values[base + 3];
    const fy = values[base + 4];
    const fz = values[base + 5];
    const mag = Math.sqrt(fx * fx + fy * fy + fz * fz);
    points.push({
      sourceIndex: i,
      position: [values[base], values[base + 1], values[base + 2]],
      magnitude: mag,
    });
    if (mag > frameMax) frameMax = mag;
  }
  const decayed = (existingTactile?.historyMax ?? 0) * TACTILE_HISTORY_DECAY;
  channels.set(msg.name, {
    kind: "tactile",
    name: msg.name,
    rows: msg.rows,
    cols: msg.cols,
    points,
    maxMagnitude: frameMax,
    historyMax: Math.max(decayed, frameMax),
    lastTimestampUs: typeof msg.timestamp_us === "number" ? msg.timestamp_us : 0,
    sampleCount: (existingTactile?.sampleCount ?? 0) + 1,
  });
}
