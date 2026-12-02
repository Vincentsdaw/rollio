import { useEffect, useRef, useState } from "react";
import { PreviewDecoderRegistry } from "./lib/preview-decoder";
import { videoDecoderAvailability } from "./lib/browser-codecs";
import { CameraGrid } from "./components/CameraGrid";
import type { UiRuntimeConfig } from "./lib/runtime-config";
import { useControlSocket, usePreviewSocket, type UseControlSocketOptions, type UsePreviewSocketOptions } from "./lib/websocket";

const ROLES = ["wrist_left/color", "wrist_right/color", "third_person/color"];
const LABELS: Record<string, string> = {
  "wrist_left/color": "左腕相机", "wrist_right/color": "右腕相机", "third_person/color": "第三视角",
};
const STALE_MS = 2000;
const createMonitorDecoder = () => new PreviewDecoderRegistry(4);

export function MonitorApp({ runtimeConfig, standalone = false, controlSocketOptions = {}, previewSocketOptions = {} }: {
  runtimeConfig: UiRuntimeConfig;
  standalone?: boolean;
  controlSocketOptions?: UseControlSocketOptions;
  previewSocketOptions?: UsePreviewSocketOptions;
}) {
  const [paused, setPaused] = useState(false);
  const [visible, setVisible] = useState(document.visibilityState !== "hidden");
  const [now, setNow] = useState(() => Date.now());
  const active = !paused && visible;
  const preview = usePreviewSocket(runtimeConfig.previewWebsocketUrl, { ...previewSocketOptions, decoderRegistryFactory: previewSocketOptions.decoderRegistryFactory ?? createMonitorDecoder, active });
  // Observe server broadcasts only. No episode commands, config checks or key bindings.
  const control = useControlSocket(runtimeConfig.controlWebsocketUrl, { ...controlSocketOptions, mode: "observe", active: !standalone && visible });
  const counter = useRef(new Map<string, {sequence: number; count: number}>());
  const [rates, setRates] = useState<Record<string, number>>({});
  useEffect(() => {
    for (const [name, frame] of preview.frames) {
      const previous = counter.current.get(name);
      if (previous?.sequence !== frame.sequence) {
        counter.current.set(name, {sequence: frame.sequence, count: (previous?.count ?? 0) + 1});
      }
    }
  }, [preview.frames]);
  useEffect(() => {
    const visibility = () => setVisible(document.visibilityState !== "hidden");
    document.addEventListener("visibilitychange", visibility);
    let previousTick = Date.now();
    const timer = window.setInterval(() => {
      const timestamp = Date.now();
      const elapsed = Math.max(1, timestamp - previousTick);
      previousTick = timestamp;
      const next: Record<string, number> = {};
      for (const [name, sample] of counter.current) {
        next[name] = sample.count * 1000 / elapsed;
        sample.count = 0;
      }
      setRates(next);
      setNow(timestamp);
    }, 1000);
    return () => { window.clearInterval(timer); document.removeEventListener("visibilitychange", visibility); };
  }, []);

  const names = [...new Set([...ROLES, ...(preview.streamInfo?.cameras.map(camera => camera.name) ?? []), ...preview.frames.keys()])];
  const decodingUnavailable = preview.streamInfo?.preview_output_mode === "encoded" && !videoDecoderAvailability().available;
  const episode = control.connected ? control.episodeStatus : null;
  const episodeText = standalone ? "仅预览 · 不录制" : !episode ? "等待录制状态" : ({idle: "待机", recording: "正在录制", pending: "待确认保存"}[episode.state]);
  const stored = control.connected && control.latestEpisodeLifecycle?.type === "episode_stored" ? control.latestEpisodeLifecycle : null;
  const rootRef = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const element = rootRef.current;
    if (!element || window.parent === window) return;
    const report = () => window.parent.postMessage({type: "rollio-preview-height", height: Math.ceil(element.getBoundingClientRect().height)}, window.location.origin);
    const observer = new ResizeObserver(report);
    observer.observe(element);
    report();
    return () => observer.disconnect();
  }, []);
  return <div className="monitor-root" ref={rootRef}>
    <div className="monitor-toolbar">
      <div><span className={`monitor-status ${episode?.state === "recording" ? "recording" : ""}`}>{episodeText}</span>
        <span className="monitor-connection">{active ? preview.connected ? "预览通道已连接" : "正在连接预览…" : paused ? "画面已暂停" : "页面不可见，预览已暂停"}</span></div>
      <button onClick={() => setPaused(value => !value)}>{paused ? "恢复画面" : "暂停画面"}</button>
    </div>
    {!standalone && <div className="monitor-episode" aria-live="polite">
      <span>本段时长 <strong>{episode ? (episode.elapsed_ms / 1000).toFixed(1) + " s" : "—"}</strong></span>
      <span>会话集数 <strong>{episode?.episode_count ?? "—"}</strong></span>
      <span title={stored?.output_path}>{stored ? `最近保存：第 ${stored.episode_index} 集 · ${stored.output_path}` : "尚未收到保存完成通知"}</span>
    </div>}
    <div className="monitor-cameras">
      {names.map(name => {
        const frame = preview.frames.get(name);
        const age = frame ? Math.max(0, now - frame.receivedAtWallTimeMs) : null;
        const fresh = active && preview.connected && age !== null && age < STALE_MS;
        const info = preview.streamInfo?.cameras.find(camera => camera.name === name);
        const issue = !active ? "预览已暂停" : !preview.connected ? "等待预览服务" : decodingUnavailable ? "当前浏览器缺少视频解码能力" : frame && !fresh ? "画面已中断 · 等待新帧" : "等待相机画面";
        return <section className="monitor-camera" key={name} aria-label={LABELS[name] ?? name}>
          <CameraGrid cameras={[{name: LABELS[name] ?? name, frame: fresh ? frame : undefined, previewIssue: issue}]} />
          <div className="monitor-camera-stats">
            <span className={fresh ? "fresh" : "stale"}>{fresh ? "实时" : frame && active ? "画面中断" : "等待画面"}</span>
            <span>预览 {fresh ? (rates[name] ?? 0).toFixed(1) : "0.0"} fps</span>
            <span>源尺寸 {info?.source_width && info.source_height ? `${info.source_width} × ${info.source_height}` : "—"}</span>
          </div>
          <p className="monitor-age">{age !== null && active ? `最近画面：${(age / 1000).toFixed(1)} 秒前` : "等待接收预览数据"}</p>
        </section>;
      })}
    </div>
    <p className="monitor-note">只读预览 · 不修改相机、录制分辨率或录制帧率。这里的 fps 是页面预览更新率，不代表数据集采集帧率。</p>
  </div>;
}
