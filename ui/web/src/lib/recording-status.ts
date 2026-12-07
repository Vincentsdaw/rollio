import type { EpisodeLifecycleMessage, EpisodeStatusMessage } from "./protocol";

export function recordingSummary(connected: boolean, status: EpisodeStatusMessage | null, lifecycle: EpisodeLifecycleMessage | null) {
  const episode = connected ? status : null;
  const event = connected ? lifecycle : null;
  const title = !episode ? "等待录制状态" : ({idle: "待机 · 尚未开始录制", recording: "正在录制", pending: "待确认保存"}[episode.state]);
  const hint = !episode ? "未收到实时状态，无法确认是否正在录制。请检查采集服务和状态连接，不要连续按键猜测。"
    : episode.state === "recording" ? "正在采样。再次按录制键结束录制；按丢弃键放弃本条。松开 Grip 不会停止录制。"
    : episode.state === "pending" ? "采样已停止，尚未确认保存。按录制键确认保留，或按丢弃键放弃本条。"
    : "当前未录制。健康跟随时按录制键开始；按键后必须看到“正在录制”。若仍待机，请检查跟随状态和采集日志。";
  const receipt = !connected ? "状态连接已断开，无法确认是否已保存"
    : event?.type === "episode_kept" ? "已请求保存，等待存储完成"
    : event?.type === "episode_ready" ? "数据已整理，等待存储完成"
    : event?.type === "episode_discarded" ? "已丢弃本条录制"
    : event?.type === "episode_undone" ? `已撤销第 ${event.dataset_episode_index} 集，下一条将沿用该编号`
    : event?.type === "episode_stored" ? savedReceipt(event.dataset_episode_index, event.output_path)
    : "尚未收到本次连接的保存或丢弃回执";
  return {state: episode?.state ?? "unknown", title, hint, receipt,
    elapsed: episode ? `${(episode.elapsed_ms / 1000).toFixed(1)} s` : "—"};
}

function savedReceipt(index: number | undefined, path: string): string {
  return index === undefined ? `最近保存：${path}` : `最近保存：第 ${index} 集 · ${path}`;
}

/** `mm:ss.s` — easier to read at a glance than raw seconds. */
export function formatElapsed(ms: number): string {
  const safe = Math.max(0, ms);
  const minutes = Math.floor(safe / 60_000);
  const seconds = (safe % 60_000) / 1000;
  return `${String(minutes).padStart(2, "0")}:${seconds.toFixed(1).padStart(4, "0")}`;
}

/** Matches the dataset's on-disk episode naming (`episode_000006`). */
export function episodeName(index: number): string {
  return `episode_${String(index).padStart(6, "0")}`;
}

