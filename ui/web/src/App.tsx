import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import { CameraGrid } from "./components/CameraGrid";
import { DebugPanel } from "./components/DebugPanel";
import { InfoPanel } from "./components/InfoPanel";
import { RobotStatePanel } from "./components/RobotStatePanel";
import { SensorImuPanel } from "./components/SensorImuPanel";
import { CollectHud } from "./components/CollectHud";
import { TactileHeatmapPanel } from "./components/TactileHeatmapPanel";
import { TeleopStatusPanel } from "./components/TeleopStatusPanel";
import { cameraLabel, resolveCameraNames, isPiperCameraSet, PIPER_PREVIEW_SIZE } from "./lib/camera-layout";
import { actionForInput } from "./lib/controls";
import {
  nowMs,
  recordTiming,
  setGauge,
  snapshotDebugMetrics,
  type DebugSnapshot,
} from "./lib/debug-metrics";
import { videoDecoderAvailability } from "./lib/browser-codecs";
import {
  buildPreviewNegotiationKey,
  isWideLayout,
  negotiatePreviewDimensions,
  type PreviewDimensions,
} from "./lib/layout";
import {
  encodeDataloopConfigCheck,
  encodeDataloopConfigReplace,
  encodeEpisodeCommand,
  encodeEpisodeExtraParamsReplace,
  encodeSetPreviewSize,
  type EpisodeExtraParams,
  type JsonScalar,
  type StreamInfoSensor,
} from "./lib/protocol";
import type { UiRuntimeConfig } from "./lib/runtime-config";
import {
  sharedTactileScaleMax,
  useControlSocket,
  usePreviewSocket,
  type UseControlSocketOptions,
  type UsePreviewSocketOptions,
} from "./lib/websocket";

type AppProps = {
  runtimeConfig: UiRuntimeConfig;
  controlSocketOptions?: UseControlSocketOptions;
  previewSocketOptions?: UsePreviewSocketOptions;
};

type ViewportSize = {
  width: number;
  height: number;
};

const RESERVED_EPISODE_METADATA_KEYS = new Set([
  "episode_index",
  "controller_start_us",
  "controller_stop_us",
  "length",
  "tasks",
  "start_time_us",
  "stop_time_us",
  "config_toml",
]);

function useViewportSize(): ViewportSize {
  const [size, setSize] = useState<ViewportSize>(() => ({
    width: window.innerWidth,
    height: window.innerHeight,
  }));

  useEffect(() => {
    const onResize = () => {
      setSize({
        width: window.innerWidth,
        height: window.innerHeight,
      });
    };

    window.addEventListener("resize", onResize);
    return () => {
      window.removeEventListener("resize", onResize);
    };
  }, []);

  return size;
}

function shouldIgnoreKeydown(event: KeyboardEvent): boolean {
  if (event.ctrlKey || event.metaKey || event.altKey || event.repeat) {
    return true;
  }

  const target = event.target;
  if (!(target instanceof HTMLElement)) {
    return false;
  }

  const tagName = target.tagName.toLowerCase();
  return (
    tagName === "input" ||
    tagName === "textarea" ||
    tagName === "select" ||
    target.isContentEditable
  );
}

function fallbackPreviewTileSize(
  viewport: ViewportSize,
  cameraCount: number,
  wideLayout: boolean,
): PreviewDimensions {
  const safeCameraCount = Math.max(1, cameraCount);
  const horizontalPadding = wideLayout ? 420 : 64;
  const verticalBudget = wideLayout ? viewport.height * 0.28 : viewport.height * 0.22;
  return {
    width: Math.max(160, Math.floor((viewport.width - horizontalPadding) / safeCameraCount)),
    height: Math.max(120, Math.floor(verticalBudget)),
  };
}

function formatEpisodeExtraParams(params: EpisodeExtraParams): string {
  const sorted = Object.fromEntries(
    Object.entries(params).sort(([left], [right]) => left.localeCompare(right)),
  );
  return `${JSON.stringify(sorted, null, 2)}\n`;
}

function parseEpisodeExtraParamsDraft(text: string): {
  params: EpisodeExtraParams | null;
  error: string | null;
} {
  if (text.length > 4096) {
    return { params: null, error: "JSON exceeds 4096 bytes" };
  }

  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch (error) {
    return {
      params: null,
      error: error instanceof Error ? error.message : "Invalid JSON",
    };
  }

  if (parsed === null || typeof parsed !== "object" || Array.isArray(parsed)) {
    return { params: null, error: "Expected a JSON object" };
  }

  const params: EpisodeExtraParams = {};
  const entries = Object.entries(parsed);
  if (entries.length > 32) {
    return { params: null, error: "Maximum 32 keys" };
  }
  for (const [key, value] of entries) {
    if (key.length === 0 || key.length > 64 || !/^[A-Za-z0-9_.-]+$/.test(key)) {
      return { params: null, error: `${key || "(empty)"} has an invalid key` };
    }
    if (RESERVED_EPISODE_METADATA_KEYS.has(key)) {
      return { params: null, error: `${key} is reserved` };
    }
    if (
      value === null ||
      typeof value === "boolean" ||
      typeof value === "number"
    ) {
      params[key] = value as JsonScalar;
    } else if (typeof value === "string") {
      if (value.length > 256) {
        return { params: null, error: `${key} exceeds 256 characters` };
      }
      params[key] = value;
    } else {
      return { params: null, error: `${key} must be a scalar value` };
    }
  }

  return { params, error: null };
}

export default function App({
  runtimeConfig,
  controlSocketOptions,
  previewSocketOptions,
}: AppProps) {
  const renderStartMs = nowMs();
  const viewport = useViewportSize();
  const wideLayout = isWideLayout(viewport.width);
  const {
    teleopStatus,
    episodeStatus,
    latestEpisodeLifecycle,
    episodeExtraParams,
    episodeExtraParamsError,
    dataloopConfig,
    dataloopConfigError,
    connected: controlConnected,
    send: sendControl,
  } = useControlSocket(runtimeConfig.controlWebsocketUrl, controlSocketOptions);
  const {
    frames,
    robotChannels,
    sensorChannels,
    streamInfo,
    connected: previewConnected,
    send: sendPreview,
  } = usePreviewSocket(runtimeConfig.previewWebsocketUrl, previewSocketOptions);
  // Episode status drives the visible "connected" indicator since that's the
  // socket the user actually depends on for control. Preview-only outages
  // surface as missing frames.
  const connected = controlConnected;
  const [showDebug, setShowDebug] = useState(false);
  const [previewTileSize, setPreviewTileSize] = useState<PreviewDimensions | null>(null);
  const lastPreviewNegotiationKeyRef = useRef<string | null>(null);
  const [debugSnapshot, setDebugSnapshot] = useState<DebugSnapshot>(() =>
    snapshotDebugMetrics(),
  );
  const videoDecoderSupport = useMemo(() => videoDecoderAvailability(), []);
  const [extraParamsDraftOverride, setExtraParamsDraftOverride] = useState<
    string | null
  >(null);
  const [extraParamsPendingBaseRevision, setExtraParamsPendingBaseRevision] =
    useState<number | null>(null);
  const [dataloopDraftOverride, setDataloopDraftOverride] = useState<{
    host: string;
    projectId: string;
    accessKey: string;
    clearAccessKey: boolean;
  } | null>(null);
  const [dataloopPendingBaseRevision, setDataloopPendingBaseRevision] =
    useState<number | null>(null);
  const dataloopAutoCheckBaseRevisionRef = useRef<number | null>(null);

  const cameraNames = Array.from(frames.keys());
  const configuredCameraNames = useMemo(
    () => streamInfo?.cameras?.map((camera) => camera.name) ?? [],
    [streamInfo],
  );
  const resolvedCameraNames = useMemo(
    () => resolveCameraNames(configuredCameraNames, cameraNames),
    [cameraNames, configuredCameraNames],
  );
  const cameraData = useMemo(() => {
    const lockedByName = new Map<string, boolean>();
    for (const camera of streamInfo?.cameras ?? []) {
      lockedByName.set(camera.name, camera.scaling_locked === true);
    }
    const encodedPreviewIssue =
      streamInfo?.preview_output_mode === "encoded" && !videoDecoderSupport.available
        ? videoDecoderSupport
        : null;
    return resolvedCameraNames.map((name) => ({
      name,
      frame: frames.get(name),
      scalingLocked: lockedByName.get(name) ?? false,
      previewIssue: frames.has(name) ? undefined : encodedPreviewIssue?.summary,
      previewIssueTitle: frames.has(name) ? undefined : encodedPreviewIssue?.detail,
    }));
  }, [frames, resolvedCameraNames, streamInfo, videoDecoderSupport]);
  const robotEntries = Array.from(robotChannels.values()).sort((a, b) =>
    a.name.localeCompare(b.name),
  );
  const sensorEntries = Array.from(sensorChannels.values()).sort((a, b) =>
    a.name.localeCompare(b.name),
  );
  const tactileScaleMaxN = sharedTactileScaleMax(sensorEntries);
  const sensorInfoByName = useMemo(() => {
    const map = new Map<string, StreamInfoSensor>();
    for (const sensor of streamInfo?.sensors ?? []) {
      map.set(sensor.name, sensor);
    }
    return map;
  }, [streamInfo]);
  const effectiveEpisodeStatus = episodeStatus ?? {
    type: "episode_status" as const,
    state: "idle" as const,
    episode_count: 0,
    elapsed_ms: 0,
  };
  const [selectedCamera, setSelectedCamera] = useState("third_person/color");
  const mainCamera = resolvedCameraNames.includes(selectedCamera) ? selectedCamera : resolvedCameraNames[0];
  const threeViews = cameraData.length === 3;
  const displayedCameras = threeViews
    ? [...cameraData.filter(camera => camera.name === mainCamera), ...cameraData.filter(camera => camera.name !== mainCamera)]
    : cameraData;
  const requestedPreviewTileSize =
    previewTileSize ??
    fallbackPreviewTileSize(viewport, resolvedCameraNames.length, wideLayout);
  const committedExtraParamsText = useMemo(
    () => formatEpisodeExtraParams(episodeExtraParams?.params ?? {}),
    [episodeExtraParams],
  );
  const extraParamsSaveSucceeded =
    extraParamsPendingBaseRevision != null &&
    episodeExtraParams != null &&
    episodeExtraParams.revision > extraParamsPendingBaseRevision &&
    episodeExtraParamsError == null;
  const effectiveExtraParamsDraftOverride = extraParamsSaveSucceeded
    ? null
    : extraParamsDraftOverride;
  const extraParamsDraft =
    effectiveExtraParamsDraftOverride ?? committedExtraParamsText;
  const extraParamsTouched = effectiveExtraParamsDraftOverride != null;
  const extraParamsPending =
    extraParamsPendingBaseRevision != null &&
    !extraParamsSaveSucceeded &&
    episodeExtraParamsError == null;
  const parsedExtraParamsDraft = useMemo(
    () => parseEpisodeExtraParamsDraft(extraParamsDraft),
    [extraParamsDraft],
  );
  const extraParamsModified =
    extraParamsTouched && extraParamsDraft.trim() !== committedExtraParamsText.trim();
  const extraParamsStartBlocked = extraParamsModified || extraParamsPending;
  const extraParamsWarning =
    episodeExtraParams != null &&
    parsedExtraParamsDraft.params != null &&
    Object.keys(parsedExtraParamsDraft.params).length === 0
      ? "No additional episode metadata configured; collection can start without it."
      : null;
  const dataloopEnabled = dataloopConfig?.enabled === true;
  const committedDataloopDraft = useMemo(
    () => ({
      host: dataloopConfig?.host ?? "",
      projectId: dataloopConfig?.project_id ?? "",
      accessKey: "",
      clearAccessKey: false,
    }),
    [dataloopConfig],
  );
  const dataloopSaveSucceeded =
    dataloopPendingBaseRevision != null &&
    dataloopConfig != null &&
    dataloopConfig.revision > dataloopPendingBaseRevision &&
    dataloopConfigError == null;
  const effectiveDataloopDraftOverride = dataloopSaveSucceeded
    ? null
    : dataloopDraftOverride;
  const dataloopDraft = effectiveDataloopDraftOverride ?? committedDataloopDraft;
  const dataloopTouched = effectiveDataloopDraftOverride != null;
  const dataloopModified =
    dataloopTouched &&
    (dataloopDraft.host !== committedDataloopDraft.host ||
      dataloopDraft.projectId !== committedDataloopDraft.projectId ||
      dataloopDraft.accessKey.trim() !== "" ||
      dataloopDraft.clearAccessKey);
  const dataloopPending =
    dataloopPendingBaseRevision != null &&
    !dataloopSaveSucceeded &&
    dataloopConfigError == null;
  const dataloopKeepBlocked =
    dataloopEnabled &&
    (dataloopModified || dataloopPending || dataloopConfig?.auth_status !== "ok");

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      if (shouldIgnoreKeydown(event) || event.key.length !== 1) {
        return;
      }

      const action = actionForInput(event.key, runtimeConfig.episodeKeyBindings);
      if (action == null) {
        return;
      }

      event.preventDefault();
      if (action === "toggle_debug") {
        setShowDebug((previous) => !previous);
        return;
      }

      // Trigger semantics depend on the FSM's current state. Block the
      // semantic *effect* rather than the keystroke so all input
      // sources (kbd, button, future hardware clapper) hit the same
      // guardrails.
      const episodeState = effectiveEpisodeStatus.state;
      if (
        action === "episode_trigger" &&
        episodeState === "idle" &&
        extraParamsStartBlocked
      ) {
        setGauge("ui.last_episode_command", "episode_start_blocked_extra_params");
        return;
      }
      if (
        action === "episode_trigger" &&
        episodeState === "pending" &&
        dataloopKeepBlocked
      ) {
        setGauge("ui.last_episode_command", "episode_keep_blocked_dataloop");
        return;
      }

      sendControl(encodeEpisodeCommand(action));
      setGauge("ui.last_episode_command", action);
    };

    window.addEventListener("keydown", onKeyDown);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
    };
  }, [
    dataloopKeepBlocked,
    effectiveEpisodeStatus.state,
    extraParamsStartBlocked,
    runtimeConfig.episodeKeyBindings,
    sendControl,
  ]);

  const handleExtraParamsChange = useCallback((value: string) => {
    setExtraParamsPendingBaseRevision(null);
    setExtraParamsDraftOverride(value);
  }, []);

  const handleExtraParamsRevert = useCallback(() => {
    setExtraParamsDraftOverride(null);
    setExtraParamsPendingBaseRevision(null);
  }, []);

  const handleExtraParamsApply = useCallback(() => {
    if (
      episodeExtraParams == null ||
      parsedExtraParamsDraft.params == null ||
      !extraParamsModified ||
      extraParamsPending
    ) {
      return;
    }
    sendControl(
      encodeEpisodeExtraParamsReplace(
        episodeExtraParams.revision,
        parsedExtraParamsDraft.params,
      ),
    );
    setExtraParamsPendingBaseRevision(episodeExtraParams.revision);
    setGauge("ui.episode_extra_params_update", `rev ${episodeExtraParams.revision}`);
  }, [
    episodeExtraParams,
    extraParamsModified,
    extraParamsPending,
    parsedExtraParamsDraft.params,
    sendControl,
  ]);

  const handleDataloopDraftChange = useCallback(
    (
      patch: Partial<{
        host: string;
        projectId: string;
        accessKey: string;
        clearAccessKey: boolean;
      }>,
    ) => {
      setDataloopPendingBaseRevision(null);
      dataloopAutoCheckBaseRevisionRef.current = null;
      setDataloopDraftOverride((previous) => ({
        ...(previous ?? committedDataloopDraft),
        ...patch,
      }));
    },
    [committedDataloopDraft],
  );

  const handleDataloopRevert = useCallback(() => {
    setDataloopDraftOverride(null);
    setDataloopPendingBaseRevision(null);
    dataloopAutoCheckBaseRevisionRef.current = null;
  }, []);

  const handleDataloopApply = useCallback(() => {
    if (
      dataloopConfig == null ||
      !dataloopConfig.enabled ||
      !dataloopModified ||
      dataloopPending
    ) {
      return;
    }
    sendControl(
      encodeDataloopConfigReplace({
        baseRevision: dataloopConfig.revision,
        host: dataloopDraft.host,
        projectId: dataloopDraft.projectId,
        ...(dataloopDraft.accessKey.trim()
          ? { accessKey: dataloopDraft.accessKey.trim() }
          : {}),
        ...(dataloopDraft.clearAccessKey ? { clearAccessKey: true } : {}),
      }),
    );
    dataloopAutoCheckBaseRevisionRef.current = dataloopConfig.revision;
    setDataloopPendingBaseRevision(dataloopConfig.revision);
    setGauge("ui.dataloop_config_update", `rev ${dataloopConfig.revision}`);
  }, [
    dataloopConfig,
    dataloopDraft,
    dataloopModified,
    dataloopPending,
    sendControl,
  ]);

  useEffect(() => {
    if (
      !dataloopSaveSucceeded ||
      dataloopPendingBaseRevision == null ||
      dataloopAutoCheckBaseRevisionRef.current !== dataloopPendingBaseRevision
    ) {
      return;
    }
    dataloopAutoCheckBaseRevisionRef.current = null;
    sendControl(encodeDataloopConfigCheck());
    setGauge("ui.dataloop_config_check", "after_apply");
  }, [dataloopPendingBaseRevision, dataloopSaveSucceeded, sendControl]);

  const handleDataloopCheck = useCallback(() => {
    if (!dataloopEnabled || dataloopPending) {
      return;
    }
    sendControl(
      encodeDataloopConfigCheck(
        dataloopModified
          ? {
              host: dataloopDraft.host,
              projectId: dataloopDraft.projectId,
              ...(dataloopDraft.accessKey.trim()
                ? { accessKey: dataloopDraft.accessKey.trim() }
                : {}),
              ...(dataloopDraft.clearAccessKey ? { clearAccessKey: true } : {}),
            }
          : undefined,
      ),
    );
    setGauge("ui.dataloop_config_check", "requested");
  }, [
    dataloopDraft,
    dataloopEnabled,
    dataloopModified,
    dataloopPending,
    sendControl,
  ]);

  const handlePreviewSizeChange = useCallback((size: PreviewDimensions) => {
    setPreviewTileSize(size);
  }, []);

  // When ANY active camera reports `scaling_locked` on stream_info,
  // the preview encoder cannot accept resize requests for that stream
  // (passthrough mode pins output dims to source dims). Avoid sending
  // `set_preview_size` against any stream — the visualizer would log
  // a noisy rejection. The UI still tracks the latest negotiated tile
  // size locally so layout/rendering proceed normally.
  const hasCameraInfo = Boolean(streamInfo?.cameras.length);
  const piperPreview = isPiperCameraSet(streamInfo?.cameras ?? []);
  const scalingLocked =
    streamInfo?.cameras?.some((camera) => camera.scaling_locked === true || camera.preview_resizable === false) ?? false;

  useEffect(() => {
    if (!previewConnected || !hasCameraInfo) {
      lastPreviewNegotiationKeyRef.current = null;
      return;
    }
    if (scalingLocked) {
      lastPreviewNegotiationKeyRef.current = null;
      setGauge("ui.preview_request", "locked");
      setGauge("ui.preview_target", "locked");
      return;
    }

    const negotiatedSize = piperPreview ? PIPER_PREVIEW_SIZE : negotiatePreviewDimensions(
      requestedPreviewTileSize,
      window.devicePixelRatio || 1,
    );
    const negotiationKey = piperPreview ? "piper-640x480" : buildPreviewNegotiationKey(
      viewport.width,
      viewport.height,
      negotiatedSize,
    );
    if (lastPreviewNegotiationKeyRef.current === negotiationKey) {
      return;
    }

    const sendResize = () => {
      sendPreview(encodeSetPreviewSize(negotiatedSize.width, negotiatedSize.height));
      lastPreviewNegotiationKeyRef.current = negotiationKey;
      setGauge("ui.preview_request", `${negotiatedSize.width}x${negotiatedSize.height}`);
      setGauge("ui.preview_target", `${negotiatedSize.width}x${negotiatedSize.height}`);
    };

    const delayMs = lastPreviewNegotiationKeyRef.current === null ? 0 : 75;
    if (delayMs === 0) {
      sendResize();
      return;
    }

    const timer = window.setTimeout(sendResize, delayMs);

    return () => {
      window.clearTimeout(timer);
    };
  }, [
    previewConnected,
    hasCameraInfo,
    piperPreview,
    requestedPreviewTileSize,
    scalingLocked,
    sendPreview,
    viewport.height,
    viewport.width,
  ]);

  useEffect(() => {
    setGauge(
      "ui.layout",
      `${viewport.width}x${viewport.height} ${wideLayout ? "wide" : "narrow"}`,
    );
    setGauge("ui.robot_count", robotChannels.size);
    setGauge("ui.debug_enabled", showDebug ? "On" : "Off");
    setGauge(
      "ui.video_decoder",
      videoDecoderSupport.available ? "Ready" : videoDecoderSupport.summary,
    );
    setGauge("ui.episode_state", effectiveEpisodeStatus.state);
    setGauge("ui.episode_count", effectiveEpisodeStatus.episode_count);
    setGauge("ui.episode_elapsed_ms", effectiveEpisodeStatus.elapsed_ms);
    setGauge(
      "ui.episode_extra_params",
      episodeExtraParams ? `rev ${episodeExtraParams.revision}` : "Waiting",
    );
    setGauge("ui.episode_extra_params_dirty", extraParamsModified ? "Yes" : "No");
    setGauge(
      "ui.dataloop_config",
      dataloopConfig
        ? dataloopConfig.enabled
          ? `rev ${dataloopConfig.revision}`
          : "Disabled"
        : "Waiting",
    );
    setGauge("ui.dataloop_auth", dataloopConfig?.auth_status ?? "unknown");
    setGauge("ui.stream_info_available", streamInfo ? "Ready" : "Waiting");
    setGauge(
      "ui.preview_active",
      streamInfo
        ? `${streamInfo.active_preview_width}x${streamInfo.active_preview_height}`
        : "Waiting",
    );
  }, [
    effectiveEpisodeStatus.elapsed_ms,
    effectiveEpisodeStatus.episode_count,
    effectiveEpisodeStatus.state,
    dataloopConfig,
    episodeExtraParams,
    extraParamsModified,
    robotChannels.size,
    showDebug,
    streamInfo,
    videoDecoderSupport,
    viewport.height,
    viewport.width,
    wideLayout,
  ]);

  useEffect(() => {
    if (!showDebug) {
      return;
    }
    const interval = window.setInterval(() => {
      setDebugSnapshot(snapshotDebugMetrics());
    }, 250);
    return () => {
      window.clearInterval(interval);
    };
  }, [showDebug]);

  const renderDurationMs = nowMs() - renderStartMs;
  useEffect(() => {
    recordTiming("app.render", renderDurationMs);
  });

  return (
    <div className="app-shell collect-workspace">
      <header className="collect-heading">
        <div className="collect-brand">
          <span className="collect-brand__mark" aria-hidden="true">r</span>
          <h1>采集工作台</h1>
        </div>
        {threeViews && (
          <div className="view-switch" role="group" aria-label="选择主画面">
            {cameraData.map((camera) => (
              <button
                key={camera.name}
                type="button"
                aria-pressed={camera.name === mainCamera}
                onClick={() => setSelectedCamera(camera.name)}
              >
                {cameraLabel(camera.name)}
              </button>
            ))}
          </div>
        )}
        <div className="collect-connections" aria-label="通道连接状态">
          <span data-connected={controlConnected}>{controlConnected ? "采集已连接" : "等待采集连接"}</span>
          <span data-connected={previewConnected}>{previewConnected ? "预览已连接" : "等待预览连接"}</span>
        </div>
      </header>
      <CollectHud
        connected={controlConnected}
        episode={episodeStatus}
        lifecycle={latestEpisodeLifecycle}
        teleopStatus={teleopStatus}
        keyBindings={runtimeConfig.episodeKeyBindings}
      />

      <main className="app-main">
        <section className={`camera-layout camera-layout--${wideLayout ? "wide" : "narrow"}`} aria-label="相机画面">
          <CameraGrid
            cameras={displayedCameras}
            studio
            recording={controlConnected && episodeStatus?.state === "recording"}
            onSelect={setSelectedCamera}
            onPreviewSizeChange={handlePreviewSizeChange}
          />
        </section>

        <details className="collect-details">
          <summary>
            <span className="collect-details__title">
              设备明细与采集设置
              {extraParamsStartBlocked || dataloopKeepBlocked ? <span className="collect-details__warn"> · 有待处理设置</span> : null}
            </span>
            <span className="collect-details__hint">关节 · 传感器 · 详细状态 · 元数据</span>
          </summary>
          <div className="collect-details__body">
            <section className="panel collect-ref-panel">
              <header className="panel__header">详细控制状态与操作参考</header>
              <div className="collect-ref-panel__body">
                <TeleopStatusPanel groups={teleopStatus} connected={controlConnected} />
                <p className="collect-ref-panel__keys">
                  手柄按控制组配置操作；电脑键盘：{runtimeConfig.episodeKeyBindings.triggerKey.toUpperCase()} 开始／结束／确认，{runtimeConfig.episodeKeyBindings.abortKey.toUpperCase()} 丢弃，D 调试信息。
                </p>
                {latestEpisodeLifecycle?.type === "episode_stored" ? (
                  <p className="collect-ref-panel__path">
                    最近保存路径：<code>{latestEpisodeLifecycle.output_path}</code>
                  </p>
                ) : null}
              </div>
            </section>
            <section className="robot-panels">
              {robotEntries.length > 0 ? (
                robotEntries.map((channel) => (
                  <RobotStatePanel key={channel.name} channel={channel} />
                ))
              ) : (
                <RobotStatePanel
                  channel={{
                    name: "robot_0",
                    states: {},
                    lastTimestampMs: 0,
                  }}
                />
              )}
            </section>

            {sensorEntries.length > 0 ? (
              <section className="sensor-panels">
                {sensorEntries.map((channel) =>
                  channel.kind === "tactile" ? (
                    <TactileHeatmapPanel
                      key={channel.name}
                      channel={channel}
                      scaleMaxN={tactileScaleMaxN}
                    />
                  ) : (
                    <SensorImuPanel
                      key={channel.name}
                      channel={channel}
                      sampleRateHz={sensorInfoByName.get(channel.name)?.sample_rate_hz}
                    />
                  ),
                )}
              </section>
            ) : null}

            <InfoPanel
              connected={connected}
              frames={frames}
              orientation="horizontal"
              robotChannels={robotChannels}
              streamInfo={streamInfo}
            />
            <EpisodeExtraParamsPanel
              connected={connected}
              dirty={extraParamsModified}
              errorMessage={episodeExtraParamsError?.message ?? null}
              onApply={handleExtraParamsApply}
              onChange={handleExtraParamsChange}
              onRevert={handleExtraParamsRevert}
              pending={extraParamsPending}
              persisted={episodeExtraParams?.persisted ?? false}
              revision={episodeExtraParams?.revision ?? null}
              value={extraParamsDraft}
              validationError={extraParamsTouched ? parsedExtraParamsDraft.error : null}
              warningMessage={extraParamsWarning}
            />
            {dataloopEnabled ? (
              <DataloopConfigPanel
                accessKeyHint={dataloopConfig?.access_key_hint ?? null}
                accessKeyPresent={dataloopConfig?.access_key_present ?? false}
                authMessage={dataloopConfig?.auth_message ?? null}
                authStatus={dataloopConfig?.auth_status ?? "unknown"}
                connected={connected}
                dirty={dataloopModified}
                errorMessage={dataloopConfigError?.message ?? null}
                keepBlocked={dataloopKeepBlocked}
                networkMessage={dataloopConfig?.network_message ?? null}
                networkStatus={dataloopConfig?.network_status ?? "unknown"}
                onApply={handleDataloopApply}
                onChange={handleDataloopDraftChange}
                onCheck={handleDataloopCheck}
                onRevert={handleDataloopRevert}
                pending={dataloopPending}
                persisted={dataloopConfig?.persisted ?? false}
                revision={dataloopConfig?.revision ?? null}
                value={dataloopDraft}
              />
            ) : null}
          </div>
        </details>

        {showDebug ? (
          <DebugPanel snapshot={debugSnapshot} streamInfo={streamInfo} />
        ) : null}
      </main>
    </div>
  );
}

type EpisodeExtraParamsPanelProps = {
  connected: boolean;
  dirty: boolean;
  errorMessage: string | null;
  onApply: () => void;
  onChange: (value: string) => void;
  onRevert: () => void;
  pending: boolean;
  persisted: boolean;
  revision: number | null;
  validationError: string | null;
  value: string;
  warningMessage: string | null;
};

function EpisodeExtraParamsPanel({
  connected,
  dirty,
  errorMessage,
  onApply,
  onChange,
  onRevert,
  pending,
  persisted,
  revision,
  validationError,
  value,
  warningMessage,
}: EpisodeExtraParamsPanelProps) {
  const status = pending
    ? "Saving"
    : revision == null
      ? connected
        ? "Loading"
        : "Offline"
      : `rev ${revision}${persisted ? "" : " volatile"}`;
  const issue = validationError ?? errorMessage ?? warningMessage;
  const canApply = connected && dirty && !pending && revision != null && validationError == null;

  return (
    <section className="panel episode-extra">
      <header className="panel__header">
        <span>Episode Metadata</span>
        <span className="episode-extra__status">{status}</span>
      </header>
      <form
        className="episode-extra__form"
        onSubmit={(event) => {
          event.preventDefault();
          onApply();
        }}
      >
        <textarea
          aria-label="Episode metadata JSON"
          className="episode-extra__textarea"
          onChange={(event) => onChange(event.currentTarget.value)}
          spellCheck={false}
          value={value}
        />
        {issue ? <div className="episode-extra__message">{issue}</div> : null}
        <div className="episode-extra__actions">
          <button disabled={!canApply} type="submit">
            Apply
          </button>
          <button disabled={!dirty || pending} onClick={onRevert} type="button">
            Revert
          </button>
        </div>
      </form>
    </section>
  );
}

type DataloopDraft = {
  host: string;
  projectId: string;
  accessKey: string;
  clearAccessKey: boolean;
};

type DataloopConfigPanelProps = {
  accessKeyHint: string | null;
  accessKeyPresent: boolean;
  authMessage: string | null;
  authStatus: string;
  connected: boolean;
  dirty: boolean;
  errorMessage: string | null;
  keepBlocked: boolean;
  networkMessage: string | null;
  networkStatus: string;
  onApply: () => void;
  onChange: (patch: Partial<DataloopDraft>) => void;
  onCheck: () => void;
  onRevert: () => void;
  pending: boolean;
  persisted: boolean;
  revision: number | null;
  value: DataloopDraft;
};

function DataloopConfigPanel({
  accessKeyHint,
  accessKeyPresent,
  authMessage,
  authStatus,
  connected,
  dirty,
  errorMessage,
  keepBlocked,
  networkMessage,
  networkStatus,
  onApply,
  onChange,
  onCheck,
  onRevert,
  pending,
  persisted,
  revision,
  value,
}: DataloopConfigPanelProps) {
  const status = pending
    ? "Saving"
    : revision == null
      ? connected
        ? "Loading"
        : "Offline"
      : `rev ${revision}${persisted ? "" : " volatile"}`;
  const canApply = connected && dirty && !pending && revision != null;
  const canCheck = connected && !pending && revision != null;
  const keyPlaceholder = accessKeyPresent
    ? (accessKeyHint ?? "Saved key")
    : "No saved key";
  const issue =
    errorMessage ??
    (keepBlocked
      ? "Dataloop auth must be OK before keeping an episode"
      : null);

  return (
    <section className="panel dataloop-config">
      <header className="panel__header">
        <span>Dataloop</span>
        <span className="dataloop-config__status">{status}</span>
      </header>
      <form
        className="dataloop-config__form"
        onSubmit={(event) => {
          event.preventDefault();
          onApply();
        }}
      >
        <label className="dataloop-config__field">
          <span>Host</span>
          <input
            aria-label="Dataloop host"
            onChange={(event) => onChange({ host: event.currentTarget.value })}
            value={value.host}
          />
        </label>
        <label className="dataloop-config__field">
          <span>Project ID</span>
          <input
            aria-label="Dataloop project ID"
            onChange={(event) =>
              onChange({ projectId: event.currentTarget.value })
            }
            value={value.projectId}
          />
        </label>
        <label className="dataloop-config__field">
          <span>Access Key</span>
          <input
            aria-label="Dataloop access key"
            disabled={value.clearAccessKey}
            onChange={(event) =>
              onChange({ accessKey: event.currentTarget.value })
            }
            placeholder={keyPlaceholder}
            type="password"
            value={value.accessKey}
          />
        </label>
        <label className="dataloop-config__check">
          <input
            aria-label="Clear saved Dataloop access key"
            checked={value.clearAccessKey}
            onChange={(event) =>
              onChange({
                clearAccessKey: event.currentTarget.checked,
                accessKey: event.currentTarget.checked ? "" : value.accessKey,
              })
            }
            type="checkbox"
          />
          <span>Clear key</span>
        </label>
        <div className="dataloop-config__health">
          <span title={networkMessage ?? undefined}>Network {networkStatus}</span>
          <span title={authMessage ?? undefined}>Auth {authStatus}</span>
        </div>
        {issue ? <div className="dataloop-config__message">{issue}</div> : null}
        <div className="dataloop-config__actions">
          <button disabled={!canApply} type="submit">
            Apply
          </button>
          <button disabled={!dirty || pending} onClick={onRevert} type="button">
            Revert
          </button>
          <button disabled={!canCheck} onClick={onCheck} type="button">
            Check
          </button>
        </div>
      </form>
    </section>
  );
}
